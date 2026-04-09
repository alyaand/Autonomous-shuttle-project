#!/usr/bin/env python3
"""
File: waypoint_visualizer.py
Author: Kane Weng
Date: Feb 28, 2026

Description:
  A dedicated visualization node for the NiFT planner. This script reads a flat 
  list of waypoint coordinates from a ROS 2 parameter and translates them into 
  standard RViz visualization markers. It allows operators to see exactly 
  where the shuttle is attempting to navigate on the map.

  Key Features:
  - Parameter Parsing: Automatically groups a flattened 1D array parameter 
    (e.g., [x1, y1, x2, y2]) into functional 2D waypoint pairs.
  - Dual-Layer Rendering: Publishes distinct green spheres to indicate exact 
    waypoint nodes, overlaid with a connected yellow line strip to clearly 
    illustrate the continuous planned trajectory.
  - Low Overhead: Bundles all visual elements into a single MarkerArray 
    published at 1Hz, minimizing unnecessary topic bandwidth.

Usage:
  ros2 run nift_planner waypoint_visualizer --ros-args -p waypoints:="[0.0, 0.0, 5.0, 0.0, 10.0, 5.0]"
"""

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point

class WaypointVisualizer(Node):
    def __init__(self):
        super().__init__('waypoint_visualizer')
        self.publisher = self.create_publisher(MarkerArray, 'navigation_waypoints', 10)
        
        # Waypoints
        self.declare_parameter('waypoints', [0.0, 0.0])
        waypoints_flat = self.get_parameter('waypoints').value
        self.waypoints = [waypoints_flat[i:i + 2] for i in range(0, len(waypoints_flat), 2)]
        self.timer = self.create_timer(1.0, self.publish_markers)

    def publish_markers(self):
        marker_array = MarkerArray()
        
        # Sphere Markers for points
        for i, wp in enumerate(self.waypoints):
            marker = Marker()
            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = "waypoint_nodes"
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = float(wp[0])
            marker.pose.position.y = float(wp[1])
            marker.pose.position.z = 0.1
            marker.scale.x = 0.3
            marker.scale.y = 0.3
            marker.scale.z = 0.3
            marker.color.a = 1.0
            marker.color.g = 1.0 # Green dots
            marker_array.markers.append(marker)

        # Line Strip to show the path
        line_strip = Marker()
        line_strip.header.frame_id = "map"
        line_strip.header.stamp = self.get_clock().now().to_msg()
        line_strip.ns = "waypoint_path"
        line_strip.id = 100
        line_strip.type = Marker.LINE_STRIP
        line_strip.action = Marker.ADD
        line_strip.scale.x = 0.05 # Line width
        line_strip.color.a = 0.8
        line_strip.color.r = 1.0
        line_strip.color.g = 1.0 # Yellow path

        for wp in self.waypoints:
            p = Point()
            p.x = float(wp[0])
            p.y = float(wp[1])
            p.z = 0.05
            line_strip.points.append(p)
        
        marker_array.markers.append(line_strip)
        self.publisher.publish(marker_array)

def main():
    rclpy.init()
    node = WaypointVisualizer()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()