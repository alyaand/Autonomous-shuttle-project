#!/usr/bin/env python3
"""
File: lidar_node.py
Author: Kane Weng
Date: April 10, 2026

Description:
  The primary LiDAR perception node for the NiFT shuttle.
  It ingests raw 3D point clouds and outputs 2D obstacle footprints.

  - PIPELINE:
    1. Ground Segmentation: Uses Open3D RANSAC to remove the road surface.
    2. ROI Cropping: Filters the remaining points to a specific 3D box in front of the vehicle.
    3. Clustering: Uses Scikit-Learn DBSCAN to group the cropped points into distinct obstacles.
    4. Bounding: Uses SciPy to wrap each cluster in a 2D Convex Hull.
    5. Publishing: Broadcasts the hulls as PolygonStamped messages for the planner.

  - VISUALIZATION & DIAGNOSTICS:
    Publishes debug point clouds (ground, non-ground, front ROI) and a 3D wireframe 
    marker of the ROI to RViz. Integrates with the standard ROS diagnostic updater 
    to report perception health and data staleness.

Usage:
  ros2 run nift_perception lidar_node
"""

import open3d as o3d
from sklearn.cluster import DBSCAN
from scipy.spatial import ConvexHull
import numpy as np
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Point32, PolygonStamped, Point
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from visualization_msgs.msg import Marker

import diagnostic_updater
import diagnostic_msgs.msg

# ----------------------------
# Utility functions
# ----------------------------

def point_in_roi(p, min_x, max_x, min_y, max_y, min_z, max_z):
    """
    Checks if a single 3D point falls strictly within the defined bounding box.
    """
    return (min_x <= p[0] <= max_x and min_y <= p[1] <= max_y and min_z <= p[2] <= max_z)

def make_cloud_msg(header, xyz):
    """
    Converts a standard numpy array of (X, Y, Z) coordinates back into 
    a ROS 2 PointCloud2 message for debugging and visualization.
    """
    pts = [(float(p[0]), float(p[1]), float(p[2])) for p in xyz]
    return point_cloud2.create_cloud_xyz32(header, pts)

def ransac_ground_segmentation_o3d(points, distance_threshold=0.15, max_iterations=120):
    """
    Applies the RANSAC algorithm via Open3D to identify the largest plane in the cloud (the ground).
    Returns two numpy arrays: the ground points (inliers) and the obstacle points (outliers).
    """
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    _, inliers = pcd.segment_plane(distance_threshold=distance_threshold, ransac_n=3, num_iterations=max_iterations)
    
    inlier_cloud = pcd.select_by_index(inliers)
    outlier_cloud = pcd.select_by_index(inliers, invert=True)
    return np.asarray(inlier_cloud.points), np.asarray(outlier_cloud.points)

def dbscan_2d_sklearn(points_xy, eps=0.45, min_points=8):
    """
    Projects points to 2D and clusters them based on density using Scikit-Learn's DBSCAN.
    Returns a list of arrays, where each array contains the indices of the points in a specific cluster.
    """
    if len(points_xy) == 0: return []
    clustering = DBSCAN(eps=eps, min_samples=min_points).fit(points_xy)
    labels = clustering.labels_

    return [np.where(labels == cid)[0] for cid in range(labels.max() + 1) if len(np.where(labels == cid)[0]) > 0]

def convex_hull_2d_scipy(points_xy):
    """
    Wraps a 2D cluster of points in a tight bounding polygon using SciPy's ConvexHull.
    Returns the ordered points that make up the perimeter of the shape.
    """
    if len(points_xy) < 3: return points_xy
    try:
        return points_xy[ConvexHull(points_xy).vertices]
    except Exception:
        # Fallback to returning raw points if the hull calculation fails (e.g., collinear points)
        return points_xy

# ----------------------------
# Node
# ----------------------------

class LidarObstacleNode(Node):
    def __init__(self):
        super().__init__('LidarObstacleNode')

        self.declare_parameter('input_topic', '/scan')
        self.declare_parameter('obstacles_topic', '/obstacles')
        self.declare_parameter('lidar_frame', 'laser_frame')
        self.declare_parameter('publish_debug_clouds', True)
        
        # Algorithm constraints
        self.ransac_max_iterations = 120
        self.ransac_distance_threshold = 0.15
        self.dbscan_eps = 0.45
        self.dbscan_min_points = 8
        self.min_cluster_size = 8
        self.max_cluster_size = 5000
        self.min_hull_points = 3

        # Region of Interest limits
        self.roi = {
            'min_x': 0.3, 'max_x': 12.0,
            'min_y': -4.0, 'max_y': 4.0,
            'min_z': -1.5, 'max_z': 2.0
        }

        self.lidar_frame = self.get_parameter('lidar_frame').value
        self.publish_debug_clouds = self.get_parameter('publish_debug_clouds').value

        # ROS interface setup
        self.subscription = self.create_subscription(
            PointCloud2,
            self.get_parameter('input_topic').value,
            self._pointcloud_callback,
            10
        )
        self.obstacles_pub = self.create_publisher(PolygonStamped, self.get_parameter('obstacles_topic').value, 50)

        if self.publish_debug_clouds:
            self.ground_pub = self.create_publisher(PointCloud2, '/ground_points', 10)
            self.nonground_pub = self.create_publisher(PointCloud2, '/nonground_points', 10)
            self.front_pub = self.create_publisher(PointCloud2, '/front_points', 10)

        self.roi_marker_pub = self.create_publisher(Marker, '/roi_visual', 10)
        self.create_timer(1.0, self.publish_roi_marker)

        # Diagnostics setup
        self.last_cloud_time = None
        self.last_obstacle_count = 0
        self.diag_updater = diagnostic_updater.Updater(self)
        self.diag_updater.setHardwareID("lidar_perception")
        self.diag_updater.add("Obstacle Detection", self._diagnostics_callback)

        self.get_logger().info('LiDAR obstacle publisher is ready')

    # ================= CALLBACK ====================
    def _diagnostics_callback(self, stat):
        """
        Updates the ROS diagnostics system with the current health of the node.
        Warns if data hasn't arrived, and errors if the point cloud stream drops.
        """
        stat.add("Last Obstacle Count", str(self.last_obstacle_count))
        if self.last_cloud_time is None:
            stat.summary(diagnostic_msgs.msg.DiagnosticStatus.WARN, "Waiting for initial PointCloud data...")
        else:
            time_diff = (self.get_clock().now() - self.last_cloud_time).nanoseconds / 1e9
            if time_diff > 2.0:
                stat.summary(diagnostic_msgs.msg.DiagnosticStatus.ERROR, f"PointCloud STALE ({time_diff:.1f}s)")
            else:
                stat.summary(diagnostic_msgs.msg.DiagnosticStatus.OK, "Processing normal")
        return stat

    def _pointcloud_callback(self, msg):
        """
        Main pipeline callback. Executed every time a new PointCloud2 message is received.
        Orchestrates ground removal, cropping, clustering, hull generation, and publishing.
        """
        self.last_cloud_time = self.get_clock().now()

        # Extract X, Y, Z coordinates into a numpy array, ignoring NaNs
        raw_data = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        xyz = np.array([(p[0], p[1], p[2]) for p in raw_data], dtype=np.float32)

        if xyz.size == 0:
            return

        # 1) Ground segmentation using Open3D
        ground_pts, nonground_pts = ransac_ground_segmentation_o3d(
            xyz,
            distance_threshold=self.ransac_distance_threshold,
            max_iterations=self.ransac_max_iterations
        )

        # 2) Crop to ROI
        if len(nonground_pts) > 0:
            roi_mask = np.array([point_in_roi(p, **self.roi) for p in nonground_pts], dtype=bool)
            front_pts = nonground_pts[roi_mask]
        else:
            front_pts = np.empty((0, 3), dtype=np.float32)

        # Publish intermediate clouds for RViz debugging
        if self.publish_debug_clouds:
            self.ground_pub.publish(make_cloud_msg(msg.header, ground_pts))
            self.nonground_pub.publish(make_cloud_msg(msg.header, nonground_pts))
            self.front_pub.publish(make_cloud_msg(msg.header, front_pts))

        if len(front_pts) < self.min_cluster_size:
            return

        # 3) DBSCAN clustering using Scikit-Learn
        clusters = dbscan_2d_sklearn(front_pts[:, :2], eps=self.dbscan_eps, min_points=self.dbscan_min_points)

        obstacle_count = 0
        for cluster_indices in clusters:
            if not (self.min_cluster_size <= len(cluster_indices) <= self.max_cluster_size):
                continue

            cluster_pts = front_pts[cluster_indices]
            
            # 4) Convex Hull using SciPy
            hull_xy = convex_hull_2d_scipy(cluster_pts[:, :2])

            if len(hull_xy) < self.min_hull_points:
                continue

            # Build and publish the polygon message
            poly = PolygonStamped()
            poly.header = msg.header
            for p in hull_xy:
                pt = Point32(x=float(p[0]), y=float(p[1]), z=0.0)
                poly.polygon.points.append(pt)

            self.obstacles_pub.publish(poly)
            obstacle_count += 1

        self.last_obstacle_count = obstacle_count

    def publish_roi_marker(self):
        """
        Publishes a semi-transparent red wireframe box to RViz 
        representing the active 3D Region of Interest constraints.
        """
        marker = Marker()
        marker.header.frame_id = self.lidar_frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.05
        marker.color.a = 0.5
        marker.color.r = 1.0
        
        x_lim = [self.roi['min_x'], self.roi['max_x']]
        y_lim = [self.roi['min_y'], self.roi['max_y']]
        z_lim = [self.roi['min_z'], self.roi['max_z']]
        
        def add_line(p1, p2):
            marker.points.extend([
                Point(x=float(p1[0]), y=float(p1[1]), z=float(p1[2])),
                Point(x=float(p2[0]), y=float(p2[1]), z=float(p2[2]))
            ])

        # Draw the Bottom, Top, and Pillar edges of the box
        for z in z_lim:
            add_line([x_lim[0], y_lim[0], z], [x_lim[1], y_lim[0], z])
            add_line([x_lim[1], y_lim[0], z], [x_lim[1], y_lim[1], z])
            add_line([x_lim[1], y_lim[1], z], [x_lim[0], y_lim[1], z])
            add_line([x_lim[0], y_lim[1], z], [x_lim[0], y_lim[0], z])
            
        add_line([x_lim[0], y_lim[0], z_lim[0]], [x_lim[0], y_lim[0], z_lim[1]])
        add_line([x_lim[1], y_lim[0], z_lim[0]], [x_lim[1], y_lim[0], z_lim[1]])
        add_line([x_lim[1], y_lim[1], z_lim[0]], [x_lim[1], y_lim[1], z_lim[1]])
        add_line([x_lim[0], y_lim[1], z_lim[0]], [x_lim[0], y_lim[1], z_lim[1]])
        
        self.roi_marker_pub.publish(marker)

def main(args=None):
    rclpy.init(args=args)
    node = LidarObstacleNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()