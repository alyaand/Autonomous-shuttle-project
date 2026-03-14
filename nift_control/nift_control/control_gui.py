#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from rclpy.qos import qos_profile_sensor_data
import tkinter as tk
from tkinter import ttk

class ControlGuiNode(Node):
    def __init__(self):
        super().__init__('control_gui_node')
        
        # --- Publishers & Subscribers ---
        self.publisher_ = self.create_publisher(TwistStamped, '/control', 10)
        
        # Subscribing to GNSS data for feedback
        self.sub_vel = self.create_subscription(
            TwistStamped, 
            '/gnss/vel', 
            self.gps_vel_callback, 
            qos_profile_sensor_data
        )
        
        # --- UI Initialization (CRITICAL: Root first) ---
        self.root = tk.Tk()
        self.root.title("NiFT Control Interface")
        self.root.geometry("1000x850")
        self.root.configure(padx=20, pady=20)

        # Variables for live feedback
        self.current_speed_str = tk.StringVar(value="0.00")
        self.current_steer_str = tk.StringVar(value="0.0")

        # 1. Header
        self.title_label = ttk.Label(
            self.root, 
            text="NiFT Manual Control & Telemetry", 
            font=('Arial', 16, 'bold')
        )
        self.title_label.pack(pady=(0, 15))

        # 2. Telemetry Display (Feedback from GNSS)
        self.telemetry_frame = ttk.LabelFrame(self.root, text=" Live GNSS Feedback ", padding=10)
        self.telemetry_frame.pack(fill=tk.X, pady=10)
        
        # Grid layout for telemetry
        self.telemetry_frame.columnconfigure(0, weight=1)
        self.telemetry_frame.columnconfigure(1, weight=1)

        # Speed Readout
        ttk.Label(self.telemetry_frame, text="Current Speed", font=('Arial', 10)).grid(row=0, column=0)
        self.speed_display = ttk.Label(
            self.telemetry_frame, 
            textvariable=self.current_speed_str, 
            font=('Courier', 22, 'bold'),
            foreground="#007acc"
        )
        self.speed_display.grid(row=1, column=0)
        ttk.Label(self.telemetry_frame, text="m/s", font=('Arial', 9)).grid(row=2, column=0)

        # Steering Readout
        ttk.Label(self.telemetry_frame, text="Current Steer", font=('Arial', 10)).grid(row=0, column=1)
        self.steer_display = ttk.Label(
            self.telemetry_frame, 
            textvariable=self.current_steer_str, 
            font=('Courier', 22, 'bold'),
            foreground="#28a745" # Green color for steering
        )
        self.steer_display.grid(row=1, column=1)
        ttk.Label(self.telemetry_frame, text="deg", font=('Arial', 9)).grid(row=2, column=1)

        # 3. Control Container (Manual Inputs)
        self.control_frame = ttk.Frame(self.root)
        self.control_frame.pack(fill=tk.BOTH, expand=True, pady=10)

        # Speed Slider (Left)
        self.speed_frame = ttk.LabelFrame(self.control_frame, text=" Target Speed ", padding=10)
        self.speed_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=5)

        self.speed_slider = tk.Scale(
            self.speed_frame, from_=5.0, to=0.0, resolution=0.1, 
            orient=tk.VERTICAL, length=150, width=25
        )
        self.speed_slider.set(0.0)
        self.speed_slider.pack(expand=True)

        # Steering Slider (Right)
        self.steer_frame = ttk.LabelFrame(self.control_frame, text=" Target Steer ", padding=10)
        self.steer_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=5)

        self.steer_slider = tk.Scale(
            self.steer_frame, from_=-15, to=15, resolution=1, 
            orient=tk.HORIZONTAL, length=150, width=25
        )
        self.steer_slider.set(0)
        self.steer_slider.pack(expand=True, pady=30)

        # 4. E-Stop Button
        self.estop_btn = tk.Button(
            self.root, text="EMERGENCY STOP", bg="#cc0000", fg="white", 
            font=('Arial', 14, 'bold'), command=self.trigger_estop, height=2
        )
        self.estop_btn.pack(side=tk.BOTTOM, fill=tk.X, pady=(10, 0))

        # Timer to publish commands at 10Hz
        self.timer = self.create_timer(0.1, self.publish_callback)

    def gps_vel_callback(self, msg):
        """Updates the UI with actual velocity and steering from GNSS."""
        actual_speed = msg.twist.linear.x
        actual_steer = msg.twist.angular.z
        
        self.current_speed_str.set(f"{actual_speed:.2f}")
        self.current_steer_str.set(f"{actual_steer:.1f}")

    def trigger_estop(self):
        self.speed_slider.set(0.0)
        self.steer_slider.set(0)
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'estop'
        msg.twist.linear.x = 0.0
        msg.twist.angular.z = 0.0
        self.publisher_.publish(msg)
        self.get_logger().warn("!!! EMERGENCY STOP SENT !!!")

    def publish_callback(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'drive'
        msg.twist.linear.x = float(self.speed_slider.get())
        msg.twist.angular.z = float(self.steer_slider.get())
        self.publisher_.publish(msg)

    def run(self):
        try:
            while rclpy.ok():
                self.root.update_idletasks()
                self.root.update()
                rclpy.spin_once(self, timeout_sec=0.01)
        except (tk.TclError, KeyboardInterrupt):
            pass

def main(args=None):
    rclpy.init(args=args)
    node = ControlGuiNode()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()