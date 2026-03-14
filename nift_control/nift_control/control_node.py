#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from can_msgs.msg import Frame   # from the can_msgs package
from geometry_msgs.msg import TwistStamped
from nift_control import can_node as can

from enum import IntEnum
import numpy as np

# Constants
CONTROL_FREQUENCY = 20      # [Hz]

class ControlNode(Node):
    def __init__(self):
        super().__init__('ControlNode')
        self.subscription_pos = self.create_subscription(TwistStamped, '/control', self.control_callback, 10)
        self.pub = self.create_publisher(Frame, 'to_can_bus', 10)
        # self.get_logger().info('static CAN publisher is ready')

        # Subscribe to vel topic for PID control
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.gps_vel_callback, qos_profile_sensor_data)

        # Variables for control
        self.state = ""
        self.desired_steer = 0.0
        self.current_speed = 0.0    # From gps
        self.desired_speed = 0.0    # From planner node
        self.previous_speed = 0.0
        self.integral_error = 0.0   # All measured errors are stored here
        self.previous_error = 0.0
        self.first_run = True       # To prevent derivative spikes

        self.throttle = 0
        self.brake = 0
        self.gear = can.Gear.NEUTRAL

        # Control loop (20Hz, faster rate compared to planner)
        self.timer = self.create_timer(0.05, self.control_loop)

    def gps_vel_callback(self, msg: TwistStamped):
        self.current_speed = msg.twist.linear.x

    def control_callback(self, msg_in: TwistStamped):
        self.state = msg_in.header.frame_id
        # Handle estop
        if (self.state == 'estop'):
            cmd = Frame(is_rtr=False, is_error=False, is_extended=False)
            can.set_estop(cmd)
            self.pub.publish(cmd)
        
        self.desired_speed = msg_in.twist.linear.x
        self.desired_steer = msg_in.twist.angular.z

    def control_loop(self):
        """
        Implement Longitudinal control here
        """

        # PID Constants (Tune is required)
        kp, ki, kd = 40.0, 0.5, 0.1 
        dt = 1.0 / CONTROL_FREQUENCY

        v = self.current_speed
        v_desired = self.desired_speed

        # PID Controller
        e_current = v_desired - v
        if self.first_run:      # Handle the first run to avoid a massive derivative jump
            self.previous_error = e_current
            self.first_run = False
        
        Proportional = kp * e_current

        self.integral_error += e_current * dt 
        Integral = ki * self.integral_error

        Derivative = kd * ((e_current - self.previous_error)/dt)
        self.previous_error = e_current

        u = Proportional + Integral + Derivative

        # Setting throttle, brake, and gear
        if u >= 0:
            self.throttle = int(np.clip(u, 0, 255))
            self.brake = 0
            self.gear = can.Gear.FORWARD if v_desired > 0.2 else can.Gear.NEUTRAL
        else:
            self.throttle = 0
            self.brake = int(np.clip(u, 0, 255))
            self.gear = can.Gear.FORWARD # Keep in gear while slowing down
        
        # Publish frame
        cmd = Frame(is_rtr=False, is_error=False, is_extended=False)
        can.set_command(cmd, self.state, self.gear, self.brake, self.throttle, self.desired_steer)
        
        self.pub.publish(cmd)
        data_hex = ' '.join([f'{x:02X}' for x in cmd.data])
        self.get_logger().info(f"Published {cmd.header.frame_id}: ID=0x{cmd.id:X} Data=[{data_hex}]")

def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()