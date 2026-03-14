#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64
from rclpy.qos import qos_profile_sensor_data
import tkinter as tk
from tkinter import ttk
import math

class ControlGuiNode(Node):
    def __init__(self):
        super().__init__('control_gui_node')
        
        # --- Publishers ---
        self.publisher_ = self.create_publisher(TwistStamped, '/control', 10)
        
        # --- Subscribers ---
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.vel_callback, qos_profile_sensor_data)
        self.sub_fix = self.create_subscription(NavSatFix, '/gnss/fix', self.fix_callback, qos_profile_sensor_data)
        self.sub_heading = self.create_subscription(Float64, '/gnss/heading_deg', self.heading_callback, qos_profile_sensor_data)
        
        # --- State Variables for Linearization ---
        self.origin_lat = None
        self.origin_lon = None

        # --- UI Initialization ---
        self.root = tk.Tk()
        self.root.title("NiFT Monitor & Control")
        self.root.geometry("1200x650")
        self.root.configure(padx=20, pady=20)

        # StringVars for UI updates
        self.speed_str = tk.StringVar(value="0.00")
        self.heading_str = tk.StringVar(value="0.0")
        self.lat_str = tk.StringVar(value="0.000000")
        self.lon_str = tk.StringVar(value="0.000000")
        self.local_x_str = tk.StringVar(value="0.0")
        self.local_y_str = tk.StringVar(value="0.0")

        # 1. Header
        ttk.Label(self.root, text="NiFT Systems: GNSS Monitor & PID Tester", font=('Arial', 16, 'bold')).pack(pady=(0, 15))

        # 2. Telemetry Section (GNSS Monitoring)
        tele_frame = ttk.LabelFrame(self.root, text=" Live Telemetry ", padding=10)
        tele_frame.pack(fill=tk.X, pady=10)

        # Layout: Grid for Telemetry
        # Row 0: Speed & Heading
        ttk.Label(tele_frame, text="Speed (m/s):").grid(row=0, column=0, sticky='w')
        ttk.Label(tele_frame, textvariable=self.speed_str, font=('Courier', 14, 'bold'), foreground="blue").grid(row=0, column=1, padx=10)
        
        ttk.Label(tele_frame, text="Heading (deg):").grid(row=0, column=2, sticky='w', padx=(20, 0))
        ttk.Label(tele_frame, textvariable=self.heading_str, font=('Courier', 14, 'bold'), foreground="green").grid(row=0, column=3, padx=10)

        # Row 1: Lat & Lon
        ttk.Label(tele_frame, text="Latitude:").grid(row=1, column=0, sticky='w', pady=(10,0))
        ttk.Label(tele_frame, textvariable=self.lat_str, font=('Courier', 10)).grid(row=1, column=1, pady=(10,0))
        
        ttk.Label(tele_frame, text="Longitude:").grid(row=1, column=2, sticky='w', padx=(20, 0), pady=(10,0))
        ttk.Label(tele_frame, textvariable=self.lon_str, font=('Courier', 10)).grid(row=1, column=3, pady=(10,0))

        # Row 2: Linearized Position (Relative to start)
        ttk.Label(tele_frame, text="Local E (m):").grid(row=2, column=0, sticky='w', pady=(10,0))
        ttk.Label(tele_frame, textvariable=self.local_x_str, font=('Courier', 12, 'bold')).grid(row=2, column=1, pady=(10,0))
        
        ttk.Label(tele_frame, text="Local N (m):").grid(row=2, column=2, sticky='w', padx=(20, 0), pady=(10,0))
        ttk.Label(tele_frame, textvariable=self.local_y_str, font=('Courier', 12, 'bold')).grid(row=2, column=3, pady=(10,0))

        # 3. Manual Control Section
        ctrl_main_frame = ttk.Frame(self.root)
        ctrl_main_frame.pack(fill=tk.BOTH, expand=True, pady=10)

        # Sliders
        speed_f = ttk.LabelFrame(ctrl_main_frame, text=" Target Speed ", padding=10)
        speed_f.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=5)
        self.speed_slider = tk.Scale(speed_f, from_=5.0, to=0.0, resolution=0.1, orient=tk.VERTICAL, length=150)
        self.speed_slider.pack()

        steer_f = ttk.LabelFrame(ctrl_main_frame, text=" Target Steer ", padding=10)
        steer_f.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True, padx=5)
        self.steer_slider = tk.Scale(steer_f, from_=-15, to=15, resolution=1, orient=tk.HORIZONTAL, length=150)
        self.steer_slider.pack(pady=40)

        # 4. E-Stop
        self.estop_btn = tk.Button(self.root, text="EMERGENCY STOP", bg="#cc0000", fg="white", 
                                   font=('Arial', 14, 'bold'), command=self.trigger_estop, height=2)
        self.estop_btn.pack(side=tk.BOTTOM, fill=tk.X, pady=(10, 0))

        self.timer = self.create_timer(0.1, self.publish_callback)

    def vel_callback(self, msg):
        self.speed_str.set(f"{msg.twist.linear.x:.2f}")

    def heading_callback(self, msg):
        self.heading_str.set(f"{msg.data:.1f}")

    def fix_callback(self, msg):
        # Update raw strings
        self.lat_str.set(f"{msg.latitude:.6f}")
        self.lon_str.set(f"{msg.longitude:.6f}")

        # Linearization logic (Lat/Lon to Meters)
        if self.origin_lat is None:
            self.origin_lat = msg.latitude
            self.origin_lon = msg.longitude
            self.get_logger().info(f"GNSS Origin Set: {self.origin_lat}, {self.origin_lon}")

        # Simple Equirectangular Projection (Good for small areas)
        # 1 degree lat approx 111,111 meters
        # 1 degree lon approx 111,111 * cos(lat) meters
        y_meters = (msg.latitude - self.origin_lat) * 111111.0
        x_meters = (msg.longitude - self.origin_lon) * 111111.0 * math.cos(math.radians(self.origin_lat))
        
        self.local_x_str.set(f"{x_meters:.2f}")
        self.local_y_str.set(f"{y_meters:.2f}")

    def trigger_estop(self):
        self.speed_slider.set(0.0)
        self.steer_slider.set(0)
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'estop'
        msg.twist.linear.x = 0.0
        msg.twist.angular.z = 0.0
        self.publisher_.publish(msg)
        self.get_logger().warn("EMERGENCY STOP SENT")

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