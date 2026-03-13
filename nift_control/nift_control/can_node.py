#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from can_msgs.msg import Frame   # from the can_msgs package
from geometry_msgs.msg import TwistStamped

import sys
from enum import IntEnum
import numpy as np

# Constants
CAN_ID_ESTOP = 0X100
CAN_ID_COMMAND = 0X101
DLC_ESTOP = 1
DLC_COMMAND = 5
STEERING_FACTOR = 100
STEERING_OFFSET = 1500
STEERING_ANGLE_MAX = 15
CONTROL_FREQUENCY = 20      # [Hz]

# ENUM for ReqGearSelection
class Gear(IntEnum):
    NEUTRAL = 0
    FORWARD = 1
    REVERSE = 2

def compute_steering(steering_angle: int) -> tuple:
    """
    Generate the data bytes for steering angle using Motorola (Big Endian) bit-swapping logic.

    Notes for steering:     Range: -15 deg ~ 15 deg
                            Formula: (Angle * Factor) + Offset (Factor: 100, Offset: 1500)
                            Motorola Mode: Byte 3 & Byte 4 store data in reverse order.

    Example values:         HARD_LEFT:  0    (0x0000) -> [0x00, 0x00]
                            CENTER:     1500 (0x05DC) -> [0xDC, 0x05]
                            HARD_RIGHT: 3000 (0x0BB8) -> [0xB8, 0x0B]

    :param steering_angle: Target angle in degrees.
    :return: A tuple containing (low_byte, high_byte) for CAN data[3] and data[4].
    """
    steering_angle = np.clip(steering_angle, -STEERING_ANGLE_MAX, STEERING_ANGLE_MAX)   # Force steering_angle to stay within [-15, 15]       
    val = int((steering_angle * STEERING_FACTOR) + STEERING_OFFSET)
    high_byte = val >> 8
    low_byte  = val & 0xFF
    return (low_byte, high_byte)

class CanNode(Node):
    def __init__(self):
        super().__init__('CanNode')
        self.subscription_pos = self.create_subscription(TwistStamped, '/control', self.control_callback, 10)
        self.pub = self.create_publisher(Frame, 'to_can_bus', 10)
        # self.get_logger().info('static CAN publisher is ready')

        # Subscribe to vel topic for PID control
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.gps_vel_callback, qos_profile_sensor_data)

        # Variables for control
        self.state = None
        self.desired_steer = 0.0
        self.current_speed = 0.0    # From gps
        self.desired_speed = 0.0    # From planner node
        self.previous_speed = 0.0
        self.integral_error = 0.0   # All measured errors are stored here
        self.previous_error = 0.0
        self.first_run = True       # To prevent derivative spikes

        self.throttle = 0
        self.brake = 0
        self.gear = Gear.NEUTRAL

        # Control loop (20Hz, faster rate compared to planner)
        self.timer = self.create_timer(0.05, self.control_loop)

    def set_estop(self, msg: Frame, enable: bool=True):
        """
        Setting a CAN frame to Estop.

        :param msg: can_msgs/msg/Frame
        :param enable: A boolean for enabling estop (default True).
        """
        msg.id = CAN_ID_ESTOP                             
        msg.data[0] = enable
        msg.dlc = DLC_ESTOP
        msg.header.frame_id = 'estop'
    
    def set_command(self, msg: Frame, state:str, gear: Gear, brake: int, 
                    pedal: int, steering_angle:int):
        """
        Setting a CAN frame with vehicle movement commands.

        :param msg: can_msgs/msg/Frame
        :param state: The type of the CAN message (string label).
        :param gear: Gear enum (0: GEAR.NEUTRAL, 1: GEAR.FORWARD, 2: GEAR.REVERSE).
        :param brake: Brake percentage (integer 0 ~ 255).
        :param pedal: Pedal percentage (integer 0 ~ 255).
        :param steering_angle: Degree of steering angle (integer -15 ~ 15).
        """
        msg.id = CAN_ID_COMMAND                             
        msg.data[0:5] = [gear, brake, pedal, *compute_steering(steering_angle)]
        msg.dlc = DLC_COMMAND
        msg.header.frame_id = state

    def gps_vel_callback(self, msg: TwistStamped):
        self.current_speed = msg.twist.linear.x

    def control_callback(self, msg_in: TwistStamped):
        self.state = msg_in.header.frame_id
        # Handle estop
        if (self.state == 'estop'):
            cmd = Frame(is_rtr=False, is_error=False, is_extended=False)
            self.set_estop(cmd)
        
        self.desired_speed = msg_in.twist.linear.x
        self.desired_steer = msg_in.twist.angular.z

    def control_loop(self):
        """
        Implement Longitudinal control here
        """

        # PID Constants (Tune is required)
        kp, ki, kd = 1.0, 0.5, 0.01 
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
        u = np.clip(int(u), 0, 255) 
        if u >= 0:
            self.throttle = u
            self.brake = 0
        else:
            self.throttle = 0
            self.brake = u
        
        if np.abs(v_desired) > 0:
            self.gear = Gear.FORWARD    # Currently no reverse gear setup yet
        else:
            self.gear = Gear.NEUTRAL
        
        # Publish frame
        cmd = Frame(is_rtr=False, is_error=False, is_extended=False)
        self.set_command(cmd, self.state, self.gear, self.brake, self.throttle, self.desired_steer)
        
        self.pub.publish(cmd)
        data_hex = ' '.join([f'{x:02X}' for x in cmd.data])
        self.get_logger().info(f"Published {cmd.header.frame_id}: ID=0x{cmd.id:X} Data=[{data_hex}]")
        
    #===================== MANUAL MODE (FOR TESTING) =======================#
    def publish_frame_manual(self):  
        msg = Frame(is_rtr=False, is_error=False, is_extended=False)
        # Mapping: { 'command': ('State Name', gear, brake, pedal, steering_angle) }
        cmd_map = {
            'f':  ('forward',       Gear.FORWARD, 0, 0, 0),
            'f1': ('f_acc_slow',    Gear.FORWARD, 0, 80, 0),
            'f2': ('f_acc_mod',     Gear.FORWARD, 0, 160, 0),
            'f3': ('f_acc_fast',    Gear.FORWARD, 0, 255, 0),
            'b1': ('break_fast',    Gear.NEUTRAL, 255, 0, 0),
            'b2': ('break_mod',     Gear.NEUTRAL, 160, 0, 0),
            'b3': ('break_slow',    Gear.NEUTRAL, 80, 0, 0),
            'fr': ('f_right_full',      Gear.FORWARD, 0, 0, 15),
            'fl': ('f_left_full',       Gear.FORWARD, 0, 0, -15),
            'sr': ('set_right_full',    Gear.NEUTRAL, 0, 0, 15),
            'sl': ('set_left_full',     Gear.NEUTRAL, 0, 0, -15),
            'r':  ('reverse',       Gear.REVERSE, 0, 0, 0),
            'r1': ('r_acc_slow',    Gear.REVERSE, 0, 80, 0),
            'r2': ('r_acc_mod',     Gear.REVERSE, 0, 160, 0),
            'r3': ('r_acc_fast',    Gear.REVERSE, 0, 255, 0),
        }

        print("\n--- CAN Controller Manual Node ---")        
        print("Press 'q' to quit\n")
        try:
            while rclpy.ok():
                try:
                    user_input = input(">> ").strip().lower()
                except EOFError:
                    break

                if user_input == 'q':
                    self.get_logger().info("Shutting down...")
                    break
                
                if user_input == 'e':
                    self.set_estop(msg)
                elif user_input in cmd_map:
                    self.set_user_input(msg, *cmd_map[user_input])
                else:
                    self.get_logger().warn(f"unknown user_input '{user_input}'")
                    return

                self.pub.publish(msg)
                data_hex = ' '.join([f'{x:02X}' for x in msg.data])
                self.get_logger().info(f"Published {msg.header.frame_id}: ID=0x{msg.id:X} Data=[{data_hex}]")
                
                rclpy.spin_once(self, timeout_sec=0)
        except KeyboardInterrupt:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = CanNode()

    if len(sys.argv)==2 and sys.argv[1] == "1":
        node.publish_frame_manual();    # Need extra arg to run manual testing mode
    else:
        rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()