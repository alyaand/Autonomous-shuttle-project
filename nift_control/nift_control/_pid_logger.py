#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
import csv
import os
from datetime import datetime

class PidLogger(Node):
    def __init__(self):
        super().__init__('pid_logger')
        
        # --- CONFIGURATION ---
        # Stores in ~/nift_ws/src/logs (or wherever you run the launch file from)
        log_dir = os.path.join(os.getcwd(), 'src', 'nift_control', 'test_logs')
        if not os.path.exists(log_dir):
            os.makedirs(log_dir)
            
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.filename = os.path.join(log_dir, f'nift_pid_test_{timestamp}.csv')
        # ---------------------
        
        # Subscriptions
        self.sub_cmd = self.create_subscription(TwistStamped, '/control', self.cmd_callback, 10)
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.vel_callback, 10)

        # Storage
        self.desired_speed = 0.0
        self.actual_speed = 0.0
        
        # Initialize CSV
        self.get_logger().info(f'Logging data to {self.filename}')
        with open(self.filename, mode='w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['timestamp_ns', 'desired_speed_ms', 'actual_speed_ms', 'error'])

        # Timer to log data at 10Hz
        self.create_timer(0.1, self.log_to_file)

    def cmd_callback(self, msg):
        self.desired_speed = msg.twist.linear.x

    def vel_callback(self, msg):
        self.actual_speed = msg.twist.linear.x

    def log_to_file(self):
        now = self.get_clock().now().nanoseconds
        error = self.desired_speed - self.actual_speed
        
        with open(self.filename, mode='a', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([now, self.desired_speed, self.actual_speed, error])

def main(args=None):
    rclpy.init(args=args)
    node = PidLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Logging stopped.')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()