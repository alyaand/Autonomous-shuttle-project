#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
import matplotlib.pyplot as plt
from collections import deque
import os
from datetime import datetime

class PidGrapher(Node):
    def __init__(self):
        super().__init__('pid_grapher')
        self.sub_cmd = self.create_subscription(TwistStamped, '/control', self.cmd_callback, 10)
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.vel_callback, 10)

        # Buffer setup
        self.max_pts = 200 # Increased to show more history
        self.times = deque(maxlen=self.max_pts)
        self.desired = deque(maxlen=self.max_pts)
        self.actual = deque(maxlen=self.max_pts)
        self.start_time = self.get_clock().now()

        self.cur_des = 0.0
        self.cur_act = 0.0

        # Matplotlib interactive setup
        plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(10, 6))
        self.line_des, = self.ax.plot([], [], 'r--', label="Desired Speed (m/s)", linewidth=2)
        self.line_act, = self.ax.plot([], [], 'b-', label="Actual Speed (m/s)", linewidth=2)
        
        # FIXED Y-SCALE
        self.ax.set_ylim(0, 6) 
        self.ax.set_ylabel("Speed (m/s)")
        self.ax.set_xlabel("Time (s)")
        self.ax.set_title("NiFT Longitudinal Control Performance")
        self.ax.grid(True, which='both', linestyle='--', alpha=0.5)
        self.ax.legend(loc='upper right')

        self.create_timer(0.1, self.update_plot)

    def cmd_callback(self, msg):
        self.cur_des = msg.twist.linear.x

    def vel_callback(self, msg):
        self.cur_act = msg.twist.linear.x

    def update_plot(self):
        now = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        self.times.append(now)
        self.desired.append(self.cur_des)
        self.actual.append(self.cur_act)

        # Update lines
        self.line_des.set_data(self.times, self.desired)
        self.line_act.set_data(self.times, self.actual)
        
        # X-axis follows the time
        if len(self.times) > 1:
            self.ax.set_xlim(min(self.times), max(self.times))
        
        self.fig.canvas.draw()
        self.fig.canvas.flush_events()

    def save_final_plot(self):
        """Saves the current view of the graph to the logs folder."""
        log_dir = os.path.join(os.getcwd(), 'src', 'nift_control', 'test_logs')
        if not os.path.exists(log_dir):
            os.makedirs(log_dir)
            
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        save_path = os.path.join(log_dir, f'pid_plot_{timestamp}.png')
        
        self.get_logger().info(f"Saving final plot to {save_path}")
        # Stop interactive mode to save a clean static image
        plt.ioff()
        self.fig.savefig(save_path)
        self.get_logger().info("Plot saved successfully.")

def main(args=None):
    rclpy.init(args=args)
    node = PidGrapher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Grapher stopping...')
        node.save_final_plot() # Save the image on Ctrl+C
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()