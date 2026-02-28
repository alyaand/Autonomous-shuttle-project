#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point

class WaypointVisualizer(Node):
    def __init__(self):
        super().__init__('waypoint_visualizer')
        self.publisher = self.create_publisher(MarkerArray, 'navigation_waypoints', 10)
        
        # Waypoints [x, y, yaw]
        self.waypoints = [
            [2.0, 0.0, 0.0],    # Straight start
            [4.0, 0.0, 0.0],    # Extend straight for stability
            [5.5, 0.5, 0.4],    # Gentle start to turn
            [6.5, 1.5, 0.8],    # Mid-turn
            [7.0, 3.0, 1.57],   # Facing North
            [7.0, 5.0, 1.57],   # Straight North
            [6.0, 6.5, 2.3],    # Gentle left turn
            [3.0, 7.0, 3.14],   # Facing West
            [0.0, 7.0, 3.14],   # Straight West
            [-1.5, 5.0, 4.0],   # Sweeping turn back home
            [0.0, 0.0, 0.0]     # Home
        ]
        self.timer = self.create_timer(1.0, self.publish_markers)

    def publish_markers(self):
        marker_array = MarkerArray()
        
        # 1. Sphere Markers for points
        for i, wp in enumerate(self.waypoints):
            marker = Marker()
            marker.header.frame_id = "odom"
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

        # 2. Line Strip to show the path
        line_strip = Marker()
        line_strip.header.frame_id = "odom"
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