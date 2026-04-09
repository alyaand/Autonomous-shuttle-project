#!/usr/bin/env python3
"""
File: control_gui.py
Author: Kane Weng
Date: Mar 15, 2026

Description:
  A Tkinter-based Graphical User Interface (GUI) for monitoring and testing the 
  NiFT shuttle autonomy stack. Its primary purpose is to manually feed target 
  velocities (Twist) and steering angles directly to the control node.
  
  Features:
  - Live Telemetry Dashboard: Displays current speed, heading, and local positioning.
  - Twist Control: Sends manual W/A/S/D commands to /control.
  - ADRC Live Tuning: Dynamically adjusts controller parameters (b0, w_cl, k_eso) on the fly.
  - Manual CAN Layer: Directly formats and sends hardware-level CAN frames for debugging.
  - Software E-Stop: Instantly overrides all commands and halts the vehicle.

Usage:
  ros2 run nift_control control_gui_node
"""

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
from nift_control.utils.can_node import set_command, set_estop
from geometry_msgs.msg import Vector3

class ControlGuiNode(Node):
    def __init__(self):
        super().__init__('control_gui_node')
        
        self.publisher_twist = self.create_publisher(TwistStamped, '/control', 10)
        self.publisher_can = self.create_publisher(Frame, 'to_can_bus', 10)
        self.publisher_tune = self.create_publisher(Vector3, '/tune_adrc', 10)
        
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.vel_callback, qos_profile_sensor_data)
        self.sub_fix = self.create_subscription(NavSatFix, '/gnss/fix', self.fix_callback, qos_profile_sensor_data)
        self.sub_heading = self.create_subscription(Float64, '/gnss/heading_deg', self.heading_callback, qos_profile_sensor_data)
        
        self.origin_lat, self.origin_lon = None, None

        # UI Setup
        self.root = tk.Tk()
        self.root.title("NiFT Monitor & Control")
        self.root.geometry("900x800")

        self.speed_str, self.heading_str = tk.StringVar(value="0.00"), tk.StringVar(value="0.0")
        self.lat_str, self.lon_str = tk.StringVar(value="0.000000"), tk.StringVar(value="0.000000")
        self.local_x_str, self.local_y_str = tk.StringVar(value="0.0"), tk.StringVar(value="0.0")

        self._build_combined_telemetry_ui()
        self._build_mode_selector_ui()
        self._build_twist_control_ui()
        self._build_manual_can_ui()
        self._build_tuning_ui()

        # E-Stop (Space binding removed)
        self.estop_btn = tk.Button(self.root, text="EMERGENCY STOP", bg="#cc0000", fg="white", 
                                   font=('Arial', 14, 'bold'), command=self.trigger_estop, height=2)
        self.estop_btn.pack(side=tk.BOTTOM, fill=tk.X, padx=20, pady=20)

        self.timer = self.create_timer(0.1, self.publish_twist_callback)

    #========================= UI Setup =========================#
    def _build_combined_telemetry_ui(self):
        # Master Frame for the top section
        top_frame = ttk.LabelFrame(self.root, text=" Live Telemetry & Dashboard ", padding=10)
        top_frame.pack(fill=tk.X, padx=20, pady=10)

        # --- LEFT SIDE: Text Telemetry ---
        text_frame = ttk.Frame(top_frame)
        text_frame.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 40)) # 40px padding to separate from dials

        labels = [("Speed (m/s):", self.speed_str), ("Heading (deg):", self.heading_str),
                  ("Lat:", self.lat_str), ("Lon:", self.lon_str),
                  ("Local E:", self.local_x_str), ("Local N:", self.local_y_str)]
        
        for i, (txt, var) in enumerate(labels):
            # Formatted in a single vertical column for a cleaner look
            ttk.Label(text_frame, text=txt, width=15).grid(row=i, column=0, sticky='w', pady=4)
            ttk.Label(text_frame, textvariable=var, font=('Courier', 12, 'bold')).grid(row=i, column=1, sticky='w', pady=4)

        # --- RIGHT SIDE: Canvas Dashboard ---
        # The canvas packs to the left of the remaining space, expanding to fill nicely
        self.canvas = tk.Canvas(top_frame, width=400, height=200, bg="#1e1e1e", highlightthickness=0)
        self.canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        # Draw Speedometer (Sweep from 150 deg down to -90 deg)
        self.canvas.create_arc(20, 20, 180, 180, start=150, extent=-240, style=tk.ARC, outline="#444444", width=5)
        self.speed_dash_text = self.canvas.create_text(100, 140, text="0.0 m/s", fill="#00ffcc", font=("Courier", 14, "bold"))
        self.speed_needle = self.canvas.create_line(100, 100, 40, 100, fill="#00ffcc", width=3)

        # Draw Heading Compass
        self.canvas.create_oval(220, 20, 380, 180, outline="#444444", width=5)
        self.canvas.create_text(300, 10, text="N", fill="white", font=("Arial", 10, "bold"))
        self.canvas.create_text(300, 190, text="S", fill="white", font=("Arial", 10, "bold"))
        self.canvas.create_text(210, 100, text="W", fill="white", font=("Arial", 10, "bold"))
        self.canvas.create_text(390, 100, text="E", fill="white", font=("Arial", 10, "bold"))
        
        self.heading_dash_text = self.canvas.create_text(300, 140, text="0.0°", fill="#ff3366", font=("Courier", 14, "bold"))
        self.heading_needle = self.canvas.create_line(300, 100, 300, 30, fill="#ff3366", width=3, arrow=tk.LAST)

    def _build_twist_control_ui(self):
        self.twist_frame = ttk.LabelFrame(self.root, text=" Standard Twist Control (Use W/A/S/D) ", padding=10)
        self.twist_frame.pack(fill=tk.X, padx=20, pady=5)

        # Tkinter variables automatically sync any widgets attached to them
        self.cmd_speed = tk.DoubleVar(value=0.0)
        self.cmd_steer = tk.IntVar(value=0)

        # --- SPEED CONTROL ---
        sf = ttk.Frame(self.twist_frame)
        sf.pack(fill=tk.X, pady=5)
        ttk.Label(sf, text="Speed (m/s):", width=12).pack(side=tk.LEFT)
        
        # Replace Entry with a Spinbox (adds little up/down clicker arrows)
        self.speed_spinbox = ttk.Spinbox(sf, from_=-5.0, to=5.0, increment=0.1, 
                                         textvariable=self.cmd_speed, width=8, format="%.1f")
        self.speed_spinbox.pack(side=tk.LEFT, padx=5)
        
        self.speed_slider = tk.Scale(sf, from_=-5.0, to=5.0, resolution=0.1, orient=tk.HORIZONTAL, 
                                     variable=self.cmd_speed)
        self.speed_slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)

        # --- STEER CONTROL ---
        tf = ttk.Frame(self.twist_frame)
        tf.pack(fill=tk.X, pady=5)
        ttk.Label(tf, text="Steer (deg):", width=12).pack(side=tk.LEFT)
        
        self.steer_spinbox = ttk.Spinbox(tf, from_=-15, to=15, increment=1, 
                                         textvariable=self.cmd_steer, width=8)
        self.steer_spinbox.pack(side=tk.LEFT, padx=5)

        self.steer_slider = tk.Scale(tf, from_=-15, to=15, resolution=1, orient=tk.HORIZONTAL, 
                                     variable=self.cmd_steer)
        self.steer_slider.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=5)

        # --- BIND KEYBOARD CONTROLS ---
        # Binds WASD and Arrow keys to the whole window
        self.root.bind('<w>', lambda e: self._adjust_speed(0.1))
        self.root.bind('Up', lambda e: self._adjust_speed(0.1))
        
        self.root.bind('<s>', lambda e: self._adjust_speed(-0.1))
        self.root.bind('Down', lambda e: self._adjust_speed(-0.1))
        
        self.root.bind('<a>', lambda e: self._adjust_steer(-1))
        self.root.bind('Left', lambda e: self._adjust_steer(-1))
        
        self.root.bind('<d>', lambda e: self._adjust_steer(1))
        self.root.bind('Right', lambda e: self._adjust_steer(1))
        
        # Spacebar to zero out steering instantly (very helpful for testing)
        self.root.bind('<space>', lambda e: self.cmd_steer.set(0))

    def _adjust_speed(self, delta):
        if self.control_mode.get() == "TWIST":
            new_val = round(self.cmd_speed.get() + delta, 1)
            # Clamp between 0.0 and 5.0 (adjust as needed)
            new_val = max(-5.0, min(5.0, new_val))
            self.cmd_speed.set(new_val)

    def _adjust_steer(self, delta):
        if self.control_mode.get() == "TWIST":
            new_val = self.cmd_steer.get() + delta
            # Clamp between -15 and 15
            new_val = max(-15, min(15, new_val))
            self.cmd_steer.set(new_val)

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

    def _build_tuning_ui(self):
        tune_frame = ttk.LabelFrame(self.root, text=" ADRC Live Tuning ", padding=10)
        tune_frame.pack(fill=tk.X, padx=20, pady=5)

        self.var_b0 = tk.DoubleVar(value=0.5)
        self.var_wcl = tk.DoubleVar(value=2.0)
        self.var_keso = tk.DoubleVar(value=5.0)

        # Helper to create input rows without sliders
        def make_tune_row(parent, label_txt, var):
            row = ttk.Frame(parent)
            row.pack(fill=tk.X, pady=2)
            ttk.Label(row, text=label_txt, width=15).pack(side=tk.LEFT)
            # Use a standard Entry for unrestricted input
            ttk.Entry(row, textvariable=var, width=10).pack(side=tk.LEFT, padx=5)

        make_tune_row(tune_frame, "b0 (Gain):", self.var_b0)
        make_tune_row(tune_frame, "w_cl (Bandwidth):", self.var_wcl)
        make_tune_row(tune_frame, "k_eso (Observer):", self.var_keso)

        tk.Button(tune_frame, text="SEND TUNING", bg="#0066cc", fg="white", 
                  command=self.publish_tuning).pack(side=tk.RIGHT, padx=10)
        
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
            msg.twist.linear.x = self.cmd_speed.get()
            msg.twist.angular.z = float(self.steer_slider.get())
            self.publisher_twist.publish(msg)

    def publish_tuning(self):
        msg = Vector3()
        msg.x = self.var_b0.get()
        msg.y = self.var_wcl.get()
        msg.z = self.var_keso.get()
        self.publisher_tune.publish(msg)
        self.get_logger().info(f"Published Tuning: b0={msg.x}, w_cl={msg.y}, k_eso={msg.z}")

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
        speed = msg.twist.linear.x
        self.speed_str.set(f"{speed:.2f}")
        
        # Dashboard Update
        max_speed = 10.0  # Adjust this to change the top speed on the dial
        clamped_speed = max(0.0, min(speed, max_speed)) 
        
        # Map speed to an angle (150 degrees down to -90 degrees)
        angle_deg = 150 - (clamped_speed / max_speed) * 240
        angle_rad = math.radians(angle_deg)
        
        r = 70 # Radius of the needle
        cx, cy = 100, 100 # Center of the speedometer
        nx = cx + r * math.cos(angle_rad)
        ny = cy - r * math.sin(angle_rad) # Y is inverted in Tkinter Canvas
        
        self.canvas.coords(self.speed_needle, cx, cy, nx, ny)
        self.canvas.itemconfig(self.speed_dash_text, text=f"{speed:.1f} m/s")
    
    def heading_callback(self, msg): 
        heading = msg.data
        self.heading_str.set(f"{heading:.1f}")
        
        # Dashboard Update (0 is North/Up, 90 is East/Right)
        # Math standard: 0 is Right. So we offset by 90 degrees.
        angle_rad = math.radians(90 - heading)
        
        r = 70
        cx, cy = 300, 100
        nx = cx + r * math.cos(angle_rad)
        ny = cy - r * math.sin(angle_rad)
        
        self.canvas.coords(self.heading_needle, cx, cy, nx, ny)
        self.canvas.itemconfig(self.heading_dash_text, text=f"{heading:.1f}°")
    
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