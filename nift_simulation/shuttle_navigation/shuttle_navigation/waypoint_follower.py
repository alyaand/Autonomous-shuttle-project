import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import math
import numpy as np
from .navigation_utils import NavAlgos # Import our new utils

class WaypointFollower(Node):
    def __init__(self):
        super().__init__('waypoint_follower')
        
        # Declare a parameter so you can switch algos from the terminal
        # Options: 'simple' or 'pure_pursuit'
        self.declare_parameter('algo_type', 'pure_pursuit')
        
        self.odom_sub = self.create_subscription(Odometry, '/odometry/local', self.odom_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/ackermann_like_controller/cmd_vel', 10)
        
        self.waypoints = [
            [2.0, 0.0], [4.0, 0.0], [5.5, 0.5], [6.5, 1.5], 
            [7.0, 3.0], [7.0, 5.0], [6.0, 6.5], [3.0, 7.0], 
            [0.0, 7.0], [-1.5, 5.0], [0.0, 0.0]
        ]
        self.current_wp_idx = 0
        self.curr_x = 0.0
        self.curr_y = 0.0
        self.curr_yaw = 0.0
        
        self.max_steer = 0.26 # 15 degrees
        self.goal_tolerance = 1.0
        self.timer = self.create_timer(0.1, self.control_loop)

    def odom_callback(self, msg):
        self.curr_x = msg.pose.pose.position.x
        self.curr_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.curr_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def control_loop(self):
        if self.current_wp_idx >= len(self.waypoints):
            self.stop_robot()
            return

        algo = self.get_parameter('algo_type').get_parameter_value().string_value
        
        # 1. Progress Tracking (Always use current WP)
        target = self.waypoints[self.current_wp_idx]
        dist = math.sqrt((target[0]-self.curr_x)**2 + (target[1]-self.curr_y)**2)

        if dist < self.goal_tolerance:
            self.current_wp_idx += 1
            return

        # 2. Steering Calculation (Lookahead logic)
        # We look at the index + 1 to 'anticipate' the turn
        look_idx = min(self.current_wp_idx + 1, len(self.waypoints)-1)
        look_target = self.waypoints[look_idx]

        if algo == 'pure_pursuit':
            steering_angle = NavAlgos.pure_pursuit(
                self.curr_x, self.curr_y, self.curr_yaw, 
                look_target[0], look_target[1]
            )
        else:
            steering_angle = NavAlgos.simple_goto(
                self.curr_x, self.curr_y, self.curr_yaw, 
                look_target[0], look_target[1]
            )

        msg = Twist()
        msg.linear.x = 0.5
        msg.angular.z = np.clip(steering_angle, -self.max_steer, self.max_steer)
        self.cmd_pub.publish(msg)
        
        self.get_logger().info(f'Using {algo} | Steer: {steering_angle:.2f} | WP: {self.current_wp_idx}')

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

def main():
    rclpy.init()
    node = WaypointFollower()
    rclpy.spin(node)
    rclpy.shutdown()