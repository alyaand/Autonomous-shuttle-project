#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.parameter import Parameter
from rcl_interfaces.msg import SetParametersResult

from can_msgs.msg import Frame   # from the can_msgs package
from geometry_msgs.msg import TwistStamped
from nift_control.can_node import Gear, set_command, set_estop
from nift_control.implementations import *
import numpy as np

# Constants
CONTROL_FREQUENCY = 20      # [Hz]
WATCHDOG_TIMEOUT = 0.5

class ControlNode(Node):
    def __init__(self):
        super().__init__('ControlNode')

        # --- Parameters ---
        # Allow switching via: ros2 param set /ControlNode controller_type "pid"
        self.declare_parameter('controller_type', 'adrc')
        
        # --- Controller Setup ---
        """
        Parameters to tune:
            pid: kp, ki, kd
            adrc: b0 (increase for response to error)
                  w_cl (increase to chase target speed faster)
                  k_eso (keep between 5 & 10)
        """
        self.controllers = {
            "pid": PIDController(kp=2000.0, ki=0.0, kd=200),
            "adrc": ADRCController(
                order=1, 
                delta=1.0/CONTROL_FREQUENCY, 
                b0=0.5,   # Tuning: System gain
                w_cl=2.0, # Tuning: Controller bandwidth
                k_eso=5.0 # Tuning: Observer bandwidth ratio
            ),
            "constant": ConstantController()
        }
        self.active_controller = self.get_active_controller()
        self.add_on_set_parameters_callback(self.parameter_callback)
        self.bridge = NiftVehicleBridge()

        # --- Timestamps ---
        self.last_loop_time = self.get_clock().now()
        self.last_control_time = self.get_clock().now()
        
        # --- Subs/Pubs ---
        self.subscription_pos = self.create_subscription(TwistStamped, '/control', self.control_callback, 10)
        self.pub = self.create_publisher(Frame, 'to_can_bus', 10)
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.gps_vel_callback, qos_profile_sensor_data)

        # --- State ---
        self.state = "idle"
        self.current_speed = 0.0
        self.desired_speed = 0.0
        self.desired_steer = 0.0

        # Control loop (20Hz, faster rate compared to planner)
        self.timer = self.create_timer(1.0/CONTROL_FREQUENCY, self.control_loop)

    #==================== CONTROLLER SETUP WITH PARAMETER ========================#
    def get_active_controller(self):
        """Helper to fetch controller object based on parameter."""
        ctrl_name = self.get_parameter('controller_type').get_parameter_value().string_value
        return self.controllers.get(ctrl_name, self.controllers["pid"])
    
    def parameter_callback(self, params):
        """Allows switching controllers via 'ros2 param set' while running."""
        for param in params:
            if param.name == "controller_type" and param.type_ == Parameter.Type.STRING:
                new_ctrl = param.value
                if new_ctrl in self.controllers:
                    self.get_logger().info(f"Switching to {new_ctrl} controller.")
                    self.active_controller = self.controllers[new_ctrl]
                    self.active_controller.reset()
                else:
                    self.get_logger().error(f"Controller '{new_ctrl}' not found!")
                    return SetParametersResult(successful=False)
        return SetParametersResult(successful=True)
    
    #==================== CALLBACK FUNCTIONS ========================#
    def gps_vel_callback(self, msg: TwistStamped):
        self.current_speed = msg.twist.linear.x

    def control_callback(self, msg_in: TwistStamped):
        self.last_control_time = self.get_clock().now()

        self.state = msg_in.header.frame_id
        self.desired_speed = msg_in.twist.linear.x
        self.desired_steer = msg_in.twist.angular.z

        if self.state == 'estop':
            self.trigger_estop()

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
        u = self.active_controller.compute(self.current_speed, self.desired_speed, dt)

        # Setting throttle, brake, and gear
        gear, brake, throttle = self.bridge.map_signals(u, self.desired_speed)
        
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
        self.active_controller.reset()
    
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