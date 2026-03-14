#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64
from can_msgs.msg import Frame
from rclpy.qos import qos_profile_sensor_data
import tkinter as tk
from tkinter import ttk
import math
import numpy as np
from nift_control import can_node as can

class ControlGuiNode(Node):
    def __init__(self):
        super().__init__('control_gui_node')
        
        # --- Publishers ---
        self.publisher_twist = self.create_publisher(TwistStamped, '/control', 10)
        self.publisher_can = self.create_publisher(Frame, 'to_can_bus', 10)
        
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
        self.root.geometry("1200x850")
        self.root.configure(padx=20, pady=20)

        # StringVars for UI updates
        self.speed_str = tk.StringVar(value="0.00")
        self.heading_str = tk.StringVar(value="0.0")
        self.lat_str = tk.StringVar(value="0.000000")
        self.lon_str = tk.StringVar(value="0.000000")
        self.local_x_str = tk.StringVar(value="0.0")
        self.local_y_str = tk.StringVar(value="0.0")

        # --- BUILD UI ---
        self._build_telemetry_ui()
        self._build_twist_control_ui()
        self._build_manual_can_ui()

        # 4. E-Stop
        self.estop_btn = tk.Button(self.root, text="EMERGENCY STOP", bg="#cc0000", fg="white", 
                                   font=('Arial', 14, 'bold'), command=self.trigger_estop, height=2)
        self.estop_btn.pack(side=tk.BOTTOM, fill=tk.X, pady=(10, 0))

        self.timer = self.create_timer(0.1, self.publish_twist_callback)

    # ========================= UI ============================= #
    def _build_telemetry_ui(self):
        tele_frame = ttk.LabelFrame(self.root, text=" Live Telemetry ", padding=10)
        tele_frame.pack(fill=tk.X, padx=20, pady=10)
        
        labels = [("Speed (m/s):", self.speed_str), ("Heading (deg):", self.heading_str),
                  ("Latitude:", self.lat_str), ("Longitude:", self.lon_str),
                  ("Local E (m):", self.local_x_str), ("Local N (m):", self.local_y_str)]
        
        for i, (text, var) in enumerate(labels):
            row, col = divmod(i, 2)
            ttk.Label(tele_frame, text=text).grid(row=row, column=col*2, sticky='w', padx=5)
            ttk.Label(tele_frame, textvariable=var, font=('Courier', 10, 'bold')).grid(row=row, column=col*2+1, sticky='w', padx=20)

    def _build_twist_control_ui(self):
        self.twist_frame = ttk.LabelFrame(self.root, text=" Standard Twist Control (Active) ", padding=10)
        self.twist_frame.pack(fill=tk.X, padx=20, pady=5)
        
        # Switched to HORIZONTAL and from 0.0 to 5.0 for intuitive left-to-right speed
        self.speed_slider = tk.Scale(self.twist_frame, from_=0.0, to=5.0, 
                                     resolution=0.1, orient=tk.HORIZONTAL, 
                                     label="Target Speed (m/s)")
        self.speed_slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=10)
        
        self.steer_slider = tk.Scale(self.twist_frame, from_=-15, to=15, 
                                     resolution=1, orient=tk.HORIZONTAL, 
                                     label="Steering Angle (deg)")
        self.steer_slider.pack(side=tk.RIGHT, fill=tk.X, expand=True, padx=10)

    def _build_manual_can_ui(self):
        # Frame Container
        self.can_layer_frame = ttk.LabelFrame(self.root, text=" Manual CAN Direct Injection ", padding=10)
        self.can_layer_frame.pack(fill=tk.X, padx=20, pady=10)

        # 1. Toggle Button
        self.can_active = tk.BooleanVar(value=False)
        self.toggle_btn = ttk.Checkbutton(self.can_layer_frame, text="ENABLE DIRECT CAN (Bypasses Twist)", 
                                          variable=self.can_active, command=self.on_toggle_can)
        self.toggle_btn.grid(row=0, column=0, columnspan=4, pady=5)

        # 2. Input Fields
        ttk.Label(self.can_layer_frame, text="Gear (0:N, 1:F, 2:R)").grid(row=1, column=0)
        self.gear_entry = ttk.Entry(self.can_layer_frame, width=5)
        self.gear_entry.insert(0, "0")
        self.gear_entry.grid(row=2, column=0)

        ttk.Label(self.can_layer_frame, text="Brake (0-255)").grid(row=1, column=1)
        self.brake_entry = ttk.Entry(self.can_layer_frame, width=5)
        self.brake_entry.insert(0, "0")
        self.brake_entry.grid(row=2, column=1)

        ttk.Label(self.can_layer_frame, text="Pedal (0-255)").grid(row=1, column=2)
        self.pedal_entry = ttk.Entry(self.can_layer_frame, width=5)
        self.pedal_entry.insert(0, "0")
        self.pedal_entry.grid(row=2, column=2)

        ttk.Label(self.can_layer_frame, text="Steer (-15 to 15)").grid(row=1, column=3)
        self.steer_entry = ttk.Entry(self.can_layer_frame, width=5)
        self.steer_entry.insert(0, "0")
        self.steer_entry.grid(row=2, column=3)

        # 3. Send Button
        self.send_can_btn = tk.Button(self.can_layer_frame, text="SEND CAN FRAME", bg="#ff9900", 
                                      command=self.publish_manual_can, state=tk.DISABLED)
        self.send_can_btn.grid(row=1, column=4, rowspan=2, padx=20)

    def on_toggle_can(self):
        state = tk.NORMAL if self.can_active.get() else tk.DISABLED
        self.send_can_btn.config(state=state)
        # Visually gray out Twist controls if CAN is active
        self.twist_frame.configure(text=" Standard Twist Control (DISABLED) " if self.can_active.get() else " Standard Twist Control (Active) ")
    # ========================================================== #

    def publish_manual_can(self):
        try:
            msg = Frame(is_rtr=False, is_error=False, is_extended=False)
            msg.id = can.CAN_ID_COMMAND
            msg.dlc = can.DLC_COMMAND
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'manual_gui'

            # Parse inputs
            gear = np.clip(int(self.gear_entry.get()), 0, 2)
            brake = np.clip(int(self.brake_entry.get()), 0, 255)
            pedal = np.clip(int(self.pedal_entry.get()), 0, 255)
            steer = np.clip(int(self.steer_entry.get()), -15, 15)      
            msg.data[0:5] = [gear, brake, pedal, *can.compute_steering(steer)]
            self.publisher_can.publish(msg)
            data_hex = ' '.join([f'{x:02X}' for x in msg.data])
            self.get_logger().info(f"Published {msg.header.frame_id}: ID=0x{msg.id:X} Data=[{data_hex}]")
        except ValueError:
            self.get_logger().error("Invalid input in CAN fields. Use integers.")

    def publish_twist_callback(self):
        # Only publish Twist if manual CAN layer is NOT active
        if not self.can_active.get():
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'drive'
            msg.twist.linear.x = float(self.speed_slider.get())
            msg.twist.angular.z = float(self.steer_slider.get())
            self.publisher_twist.publish(msg)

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
        # 1. Send Twist Estop (Triggers ControlNode E-Stop logic)
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'estop'
        msg.twist.linear.x = 0.0
        msg.twist.angular.z = 0.0
        self.publisher_twist.publish(msg)
        
        # 2. Send Direct CAN Estop (Bypasses everything for immediate hardware stop)
        can_msg = Frame(is_rtr=False, is_error=False, is_extended=False)
        can.set_estop(can_msg)
        can_msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher_can.publish(can_msg)
        
        self.get_logger().warn("EMERGENCY STOP SENT")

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