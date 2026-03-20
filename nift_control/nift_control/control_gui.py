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
from nift_control.can_node import set_command, set_estop

class ControlGuiNode(Node):
    def __init__(self):
        super().__init__('control_gui_node')
        
        self.publisher_twist = self.create_publisher(TwistStamped, '/control', 10)
        self.publisher_can = self.create_publisher(Frame, 'to_can_bus', 10)
        
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.vel_callback, qos_profile_sensor_data)
        self.sub_fix = self.create_subscription(NavSatFix, '/gnss/fix', self.fix_callback, qos_profile_sensor_data)
        self.sub_heading = self.create_subscription(Float64, '/gnss/heading_deg', self.heading_callback, qos_profile_sensor_data)
        
        self.origin_lat, self.origin_lon = None, None

        # UI Setup
        self.root = tk.Tk()
        self.root.title("NiFT Monitor & Control")
        self.root.geometry("1000x700")

        self.speed_str, self.heading_str = tk.StringVar(value="0.00"), tk.StringVar(value="0.0")
        self.lat_str, self.lon_str = tk.StringVar(value="0.000000"), tk.StringVar(value="0.000000")
        self.local_x_str, self.local_y_str = tk.StringVar(value="0.0"), tk.StringVar(value="0.0")

        self._build_mode_selector_ui()
        self._build_telemetry_ui()
        self._build_twist_control_ui()
        self._build_manual_can_ui()

        # E-Stop (Space binding removed)
        self.estop_btn = tk.Button(self.root, text="EMERGENCY STOP", bg="#cc0000", fg="white", 
                                   font=('Arial', 14, 'bold'), command=self.trigger_estop, height=2)
        self.estop_btn.pack(side=tk.BOTTOM, fill=tk.X, padx=20, pady=20)

        self.timer = self.create_timer(0.1, self.publish_twist_callback)

    #========================= UI Setup =========================#
    def _build_telemetry_ui(self):
        frame = ttk.LabelFrame(self.root, text=" Live Telemetry ", padding=10)
        frame.pack(fill=tk.X, padx=20, pady=10)
        labels = [("Speed (m/s):", self.speed_str), ("Heading (deg):", self.heading_str),
                  ("Lat:", self.lat_str), ("Lon:", self.lon_str),
                  ("Local E:", self.local_x_str), ("Local N:", self.local_y_str)]
        for i, (txt, var) in enumerate(labels):
            row, col = divmod(i, 2)
            ttk.Label(frame, text=txt).grid(row=row, column=col*2, sticky='w', padx=5)
            ttk.Label(frame, textvariable=var, font=('Courier', 10, 'bold')).grid(row=row, column=col*2+1, sticky='w', padx=10)

    def _build_twist_control_ui(self):
        self.twist_frame = ttk.LabelFrame(self.root, text=" Standard Twist Control ", padding=10)
        self.twist_frame.pack(fill=tk.X, padx=20, pady=5)

        # Speed
        sf = ttk.Frame(self.twist_frame)
        sf.pack(fill=tk.X, pady=5)
        ttk.Label(sf, text="Speed (m/s):").pack(side=tk.LEFT)
        self.speed_slider = tk.Scale(sf, from_=0.0, to=5.0, resolution=0.1, orient=tk.HORIZONTAL, 
                                     command=lambda v: self._sync_entry(v, self.speed_entry))
        self.speed_slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)
        self.speed_entry = ttk.Entry(sf, width=6)
        self.speed_entry.insert(0, "0.0")
        self.speed_entry.pack(side=tk.LEFT)
        self.speed_entry.bind('<Return>', lambda e: self._sync_slider(self.speed_entry, self.speed_slider))

        # Steer
        tf = ttk.Frame(self.twist_frame)
        tf.pack(fill=tk.X, pady=5)
        ttk.Label(tf, text="Steer (deg):").pack(side=tk.LEFT)
        self.steer_slider = tk.Scale(tf, from_=-15, to=15, resolution=1, orient=tk.HORIZONTAL, 
                                     command=lambda v: self._sync_entry(v, self.steer_entry))
        self.steer_slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)
        self.steer_entry = ttk.Entry(tf, width=6)
        self.steer_entry.insert(0, "0")
        self.steer_entry.pack(side=tk.LEFT)
        self.steer_entry.bind('<Return>', lambda e: self._sync_slider(self.steer_entry, self.steer_slider))

    def _sync_entry(self, val, entry_widget):
        entry_widget.delete(0, tk.END)
        entry_widget.insert(0, str(val))

    def _sync_slider(self, entry_widget, slider_widget):
        try:
            val = float(entry_widget.get())
            slider_widget.set(val)
        except ValueError:
            pass

    def _build_mode_selector_ui(self):
        # Create a variable to track the state
        self.control_mode = tk.StringVar(value="STANDBY")

        mode_frame = ttk.LabelFrame(self.root, text=" System State ", padding=10)
        mode_frame.pack(fill=tk.X, padx=20, pady=5)

        # Radio buttons for mutually exclusive states
        ttk.Radiobutton(mode_frame, text="STANDBY (Read-Only)", variable=self.control_mode, 
                        value="STANDBY", command=self._update_ui_state).pack(side=tk.LEFT, padx=10)
        ttk.Radiobutton(mode_frame, text="TWIST CONTROL", variable=self.control_mode, 
                        value="TWIST", command=self._update_ui_state).pack(side=tk.LEFT, padx=10)
        ttk.Radiobutton(mode_frame, text="MANUAL CAN", variable=self.control_mode, 
                        value="CAN", command=self._update_ui_state).pack(side=tk.LEFT, padx=10)

    def _update_ui_state(self):
        mode = self.control_mode.get()
        
        # Handle CAN Send Button
        if mode == "CAN":
            self.send_can_btn.config(state=tk.NORMAL)
        else:
            self.send_can_btn.config(state=tk.DISABLED)
            
        # Optional: You can also disable the twist sliders when not in TWIST mode
        if mode == "TWIST":
            self.speed_slider.config(state=tk.NORMAL)
            self.steer_slider.config(state=tk.NORMAL)
        else:
            self.speed_slider.config(state=tk.DISABLED)
            self.steer_slider.config(state=tk.DISABLED)

    def _build_manual_can_ui(self):
        self.can_layer_frame = ttk.LabelFrame(self.root, text=" Manual CAN Layer ", padding=10)
        self.can_layer_frame.pack(fill=tk.X, padx=20, pady=10)
        
        self.entries = []
        fields = ["Gear", "Brake", "Pedal", "Steer"]
        for i, label in enumerate(fields):
            ttk.Label(self.can_layer_frame, text=label).grid(row=1, column=i)
            e = ttk.Entry(self.can_layer_frame, width=7)
            e.insert(0, "0")
            e.grid(row=2, column=i, padx=2)
            self.entries.append(e)
        
        self.send_can_btn = tk.Button(self.can_layer_frame, text="SEND", bg="#ff9900", state=tk.DISABLED, command=self.publish_manual_can)
        self.send_can_btn.grid(row=1, column=4, rowspan=2, padx=10)

    #========================= Publish =========================#

    def publish_manual_can(self):
        try:
            vals = [int(e.get()) for e in self.entries]
            msg = set_command(*vals ,state='manual_can', time=self.get_clock().now().to_msg())
            self.publisher_can.publish(msg)
            data_hex = ' '.join([f'{x:02X}' for x in msg.data])
            self.get_logger().info(f"Published {msg.header.frame_id}: ID=0x{msg.id:X} Data=[{data_hex}]")
        except: self.get_logger().error("CAN Input Error")

    def publish_twist_callback(self):
        # ONLY publish if Twist mode is actively selected
        if self.control_mode.get() == "TWIST":
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'drive'
            msg.twist.linear.x = float(self.speed_slider.get())
            msg.twist.angular.z = float(self.steer_slider.get())
            self.publisher_twist.publish(msg)

    def trigger_estop(self):
        # 1. Force the UI back to standby
        self.control_mode.set("STANDBY")
        self._update_ui_state()
        
        # 2. Reset sliders visually
        self.speed_slider.config(state=tk.NORMAL) # Briefly enable to set to 0
        self.speed_slider.set(0.0) 
        self.steer_slider.config(state=tk.NORMAL)
        self.steer_slider.set(0)
        self.speed_slider.config(state=tk.DISABLED)
        self.steer_slider.config(state=tk.DISABLED)

        # 3. Send the kill messages
        t_msg = TwistStamped()
        t_msg.header.frame_id = 'estop'
        self.publisher_twist.publish(t_msg)
        
        c_msg = set_estop(time=self.get_clock().now().to_msg())
        self.publisher_can.publish(c_msg)
        
        self.get_logger().warn("ESTOP TRIGGERED - SYSTEM IN STANDBY")

    #========================= Callback Functions =========================#
    def vel_callback(self, msg): 
        self.speed_str.set(f"{msg.twist.linear.x:.2f}")
    
    def heading_callback(self, msg): 
        self.heading_str.set(f"{msg.data:.1f}")
    
    def fix_callback(self, msg):
        # Initialize lat/lon origin 
        if self.origin_lat is None: 
            self.origin_lat, self.origin_lon = msg.latitude, msg.longitude
        
        y = (msg.latitude - self.origin_lat) * 111111.0
        x = (msg.longitude - self.origin_lon) * 111111.0 * math.cos(math.radians(self.origin_lat))

        self.lat_str.set(f"{msg.latitude:.6f}")
        self.lon_str.set(f"{msg.longitude:.6f}")
        self.local_x_str.set(f"{x:.2f}")
        self.local_y_str.set(f"{y:.2f}")

    #========================= Run Loop =========================#
    def run(self):
        while rclpy.ok():
            self.root.update_idletasks()
            self.root.update()
            rclpy.spin_once(self, timeout_sec=0.01)

def main(args=None):
    rclpy.init(args=args)
    node = ControlGuiNode()
    node.run()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()