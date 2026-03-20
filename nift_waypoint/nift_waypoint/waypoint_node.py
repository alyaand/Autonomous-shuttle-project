#!/usr/bin/env python3
import rclpy
from rclpy.node import Node

import lanelet2
from lanelet2.projection import UtmProjector
from lanelet2.traffic_rules import Locations, Participants
from lanelet2.routing import RoutingGraph

from sensor_msgs.msg import NavSatFix
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


class WaypointNode(Node):
    def __init__(self):
        super().__init__('waypoint_node')

        self.declare_parameter('map_file', '')
        self.declare_parameter('map_origin_lat', 42.3005)
        self.declare_parameter('map_origin_lon', -83.6987)

        self.map_file = self.get_parameter('map_file').value
        self.map_origin_lat = self.get_parameter('map_origin_lat').value
        self.map_origin_lon = self.get_parameter('map_origin_lon').value
        self.fix_count = 0
        if not self.map_file:
            self.get_logger().error('map_file parameter is empty')
            raise RuntimeError('map_file parameter is empty')

        self.get_logger().info(f'Loading map from: {self.map_file}')
        self.get_logger().info(
            f'Using origin lat={self.map_origin_lat}, lon={self.map_origin_lon}'
        )

        origin = lanelet2.io.Origin(self.map_origin_lat, self.map_origin_lon)
        self.projector = UtmProjector(origin)

        self.lanelet_map = lanelet2.io.load(self.map_file, self.projector)
        
        self.traffic_rules = lanelet2.traffic_rules.create(
            Locations.Germany,
            Participants.Vehicle
        )

        self.routing_graph = RoutingGraph(self.lanelet_map, self.traffic_rules)

        num_lanelets = len(self.lanelet_map.laneletLayer)
        self.get_logger().info(f'Map loaded successfully. lanelet count = {num_lanelets}')

        self.sub_fix = self.create_subscription(
            NavSatFix,
            '/gnss/fix',
            self.fix_callback,
            qos_profile_sensor_data
        )
        self.latest_goal = None
        self.sub_goal = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_callback,
            10
        )
        self.path_pub = self.create_publisher(
            Path,
            '/planned_path',
            10
        )

    def fix_callback(self, msg: NavSatFix):
        gps_point = lanelet2.core.GPSPoint(msg.latitude, msg.longitude, msg.altitude)
        map_point = self.projector.forward(gps_point)

        query_pt = lanelet2.core.BasicPoint2d(map_point.x, map_point.y)
        nearest = lanelet2.geometry.findNearest(self.lanelet_map.laneletLayer, query_pt, 1)

        if len(nearest) == 0:
            self.get_logger().warn('No nearest lanelet found')
            return

        nearest_dist, nearest_lanelet = nearest[0]

        self.fix_count += 1
        if self.fix_count % 10 == 0:
            self.get_logger().info(
                f'GNSS lat={msg.latitude:.8f}, lon={msg.longitude:.8f} -> '
                f'map x={map_point.x:.3f}, y={map_point.y:.3f} | '
                f'nearest lanelet id={nearest_lanelet.id}, dist={nearest_dist:.3f}'
            )
    def goal_callback(self, msg: PoseStamped):
        self.latest_goal = msg

        goal_pt = lanelet2.core.BasicPoint2d(
            msg.pose.position.x,
            msg.pose.position.y
        )
        nearest = lanelet2.geometry.findNearest(
            self.lanelet_map.laneletLayer,
            goal_pt,
            1
        )

        if len(nearest) == 0:
            self.get_logger().warn(
                f'Received goal_pose: x={msg.pose.position.x:.3f}, '
                f'y={msg.pose.position.y:.3f}, but no nearest lanelet found'
            )
            return

        nearest_dist, nearest_lanelet = nearest[0]

        self.get_logger().info(
            f'Received goal_pose: x={msg.pose.position.x:.3f}, '
            f'y={msg.pose.position.y:.3f}, z={msg.pose.position.z:.3f} | '
            f'nearest goal lanelet id={nearest_lanelet.id}, dist={nearest_dist:.3f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = WaypointNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()