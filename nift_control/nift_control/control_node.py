#!/usr/bin/env python3
"""
File: control_node.py
Author: Kane Weng
Date: Mar 12, 2026

Description:
  The main high-frequency (20Hz) control executor for the NiFT shuttle. 
  It subscribes to target Twist commands from the planner and current vehicle 
  speed from the GNSS. It uses an Active Disturbance Rejection Controller (ADRC) 
  to compute the necessary actuation effort, which is then safely mapped to 
  physical gear, brake, and throttle CAN commands via the NiftVehicleBridge state machine.

  Key Features:
  - Live Tuning: Listens to '/tune_adrc' to dynamically update ADRC parameters 
    (b0, w_cl, k_eso) on the fly without interrupting the control loop.
  - Safety Watchdog: Automatically halts and silences the vehicle if the upstream 
    planner stops sending commands for more than 0.5 seconds.

Usage:
  ros2 run nift_control control_node
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from can_msgs.msg import Frame   # from the can_msgs package
from geometry_msgs.msg import TwistStamped
from geometry_msgs.msg import Vector3   # for tuning params

from nift_control.utils.can_node import Gear, set_command, set_estop
from nift_control.utils.implementations import *

# --- DIAGNOSTICS IMPORTS ---
import diagnostic_updater
import diagnostic_msgs.msg

# Constants
CONTROL_FREQUENCY = 20      # [Hz]
WATCHDOG_TIMEOUT = 0.5

class ControlNode(Node):
    def __init__(self):
        super().__init__('ControlNode')
        
        # --- Controller Setup ---
        #=====================================================#
        #------------------ TUNE PARAM HERE ------------------#
        #=====================================================#
        self.controller = ADRCController(
            delta=1.0/CONTROL_FREQUENCY, 
            b0=0.5,   # Tuning: System gain TODO decrease it second
            w_cl=2.0, # Tuning: Controller bandwidth TODO increase this first
            k_eso=5.0, # Tuning: Observer bandwidth ratio 
        )
            # PIDController(kp=2000.0, ki=0.0, kd=200)
        #=====================================================#
        #-----------------------------------------------------#
        #=====================================================#
        self.bridge = NiftVehicleBridge()

        # --- Timestamps ---
        self.last_loop_time = self.get_clock().now()
        self.last_control_time = self.get_clock().now()
        
        # --- Subs/Pubs ---
        self.subscription_pos = self.create_subscription(TwistStamped, '/control', self.control_callback, 10)
        self.pub = self.create_publisher(Frame, 'to_can_bus', 10)
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.gps_vel_callback, qos_profile_sensor_data)
        self.sub_tune = self.create_subscription(Vector3, '/tune_adrc', self.tune_callback, 10)

        # --- State ---
        self.state = "idle"
        self.current_speed = 0.0
        self.desired_speed = 0.0
        self.desired_steer = 0.0

        # --- DIAGNOSTICS SETUP ---
        self.diag_updater = diagnostic_updater.Updater(self)
        self.diag_updater.setHardwareID("control_stack")
        self.diag_updater.add("ADRC & Bridge", self._diagnostics_callback)

        # Control loop (20Hz, faster rate compared to planner)
        self.timer = self.create_timer(1.0/CONTROL_FREQUENCY, self.control_loop)

    #==================== CALLBACK FUNCTIONS ========================#
    def _diagnostics_callback(self, stat):
        stat.add("Current Mode", self.state)
        stat.add("Bridge State", str(self.bridge.state.name))
        stat.add("Target Speed", f"{self.desired_speed:.2f}")
        
        dt_watchdog = (self.get_clock().now() - self.last_control_time).nanoseconds / 1e9
        
        if self.state == "estop":
            stat.summary(diagnostic_msgs.msg.DiagnosticStatus.ERROR, "E-STOP ACTIVE")
        elif dt_watchdog > WATCHDOG_TIMEOUT:
            stat.summary(diagnostic_msgs.msg.DiagnosticStatus.WARN, "Watchdog Silenced (Waiting for commands)")
        else:
            stat.summary(diagnostic_msgs.msg.DiagnosticStatus.OK, "Active and Outputting CAN frames")
        return stat
    
    def gps_vel_callback(self, msg: TwistStamped):
        speed = msg.twist.linear.x

        # Artificially flip the sign if we are in REVERSE so the math works
        if self.bridge.state == VehicleState.REVERSE:
            self.current_speed = -abs(speed)
        else:
            self.current_speed = abs(speed)

    def control_callback(self, msg_in: TwistStamped):
        self.last_control_time = self.get_clock().now()

        self.state = msg_in.header.frame_id
        self.desired_speed = msg_in.twist.linear.x
        self.desired_steer = msg_in.twist.angular.z

        if self.state == 'estop':
            self.trigger_estop()

    # ===================================#
    # TODO: Remove this after fine-tuning
    # ===================================#
    def tune_callback(self, msg: Vector3):
        # msg.x = b0, msg.y = w_cl, msg.z = k_eso
        self.get_logger().info(f"Live Tuning Received -> b0: {msg.x:.2f}, w_cl: {msg.y:.2f}, k_eso: {msg.z:.2f}")
        
        # Save the old controller's state so we don't jerk the vehicle
        old_u_prev = self.controller.u_prev
        old_xhat = self.controller.xhat
        
        # Re-instantiate the controller with the new parameters
        self.controller = ADRCController(delta=1.0/CONTROL_FREQUENCY, b0=msg.x, w_cl=msg.y, k_eso=msg.z)
        
        # Port over the old state to ensure a "bumpless" transfer
        self.controller.u_prev = old_u_prev
        self.controller.xhat = old_xhat

    #==================== MAIN CONTROL LOGIC ========================#
    def control_loop(self):
        # Time
        now = self.get_clock().now()
        dt = (now - self.last_loop_time).nanoseconds / 1e9
        self.last_loop_time = now

        # Check Watchdog: If last msg was too long ago, force zero speed
        dt_watchdog = (now - self.last_control_time).nanoseconds / 1e9
        if dt_watchdog > WATCHDOG_TIMEOUT:
            # If we were previously active, send one final stop command
            if self.state != "inactive":
                self.get_logger().warn("Watchdog Timeout: Silencing ControlNode to allow Manual Mode or Safety.")
                self.trigger_stop_and_silence()
                self.state = "inactive"
            return

        # Compute Control Command
        u = self.controller.compute(self.current_speed, self.desired_speed, dt)

        # Setting throttle, brake, and gear
        gear, brake, throttle = self.bridge.map_signals(u, self.desired_speed, self.current_speed)
        
        # Publish frame
        self.publish_can_frame(gear, brake, throttle)

    #==================== PUBLISH CAN FRAME ========================#
    def publish_can_frame(self, gear, brake, throttle):
        cmd = set_command(gear, brake, throttle, self.desired_steer,
                          self.state, time=self.get_clock().now().to_msg())
        self.pub.publish(cmd)

    def trigger_estop(self):
        cmd = set_estop(time=self.get_clock().now().to_msg())
        self.pub.publish(cmd)
        self.controller.reset()
        self.bridge.reset()
    
    def trigger_stop_and_silence(self):
        """Sends a single Neutral/Brake command before going silent."""
        cmd = set_command(Gear.NEUTRAL, 255, 0, self.desired_steer, "watchdog_silence",
                          time=self.get_clock().now().to_msg())
        self.pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()