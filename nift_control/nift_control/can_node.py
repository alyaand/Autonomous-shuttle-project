#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from can_msgs.msg import Frame   # from the can_msgs package
from geometry_msgs.msg import TwistStamped

import sys
from typing import List, Tuple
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

        # Subscribe to topic "control"
        self.subscription_pos = self.create_subscription(TwistStamped, '/control', self.control_callback, 10)
        # Publish CAN frames on topic "to_can_bus"
        self.pub = self.create_publisher(Frame, 'to_can_bus', 10)
        self.get_logger().info('static CAN publisher is ready')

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

    def control_callback(self, msg_in: TwistStamped):
        """
        Control the vehicle based on the input subscribed from the /control topic
        """
        cmd = Frame(is_rtr=False, is_error=False, is_extended=False)

        # Handle estop
        if (msg_in.header.frame_id == 'estop'):
            self.set_estop(cmd)
        else:
            # TODO: Figure out how to transform from TwistStamped message to Frame message
            # TwistStamped: includes linear speed & steering angle
            # Frame:        requires gear, brake, pedal, steering angle
            gear = {1.0: Gear.FORWARD, 0.0: Gear.NEUTRAL, -1.0: Gear.REVERSE}[np.sign(msg_in.twist.linear.x)]
            brake = 0   # Need change here
            pedal = 0   # Need change here
            steering_deg = msg_in.twist.angular.z
            self.set_command(cmd, state=msg_in.header.frame_id, gear=gear, brake=brake, 
                                     pedal=pedal, steering_angle=steering_deg)
        
        self.pub.publish(cmd)
        data_hex = ' '.join([f'{x:02X}' for x in cmd.data])
        self.get_logger().info(f"Published {cmd.header.frame_id}: ID=0x{cmd.id:X} Data=[{data_hex}]")

    #===================== MANUAL MODE (FOR TESTING) =======================#
    def publish_frame_manual(self, command: str):  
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

        if command == 'e':
            self.set_estop(msg)
        elif command in cmd_map:
            self.set_command(msg, *cmd_map[command])
        else:
            self.get_logger().warn(f"unknown command '{command}'")
            return

        self.pub.publish(msg)
        data_hex = ' '.join([f'{x:02X}' for x in msg.data])
        self.get_logger().info(f"Published {msg.header.frame_id}: ID=0x{msg.id:X} Data=[{data_hex}]")


def main(args=None):
    rclpy.init(args=args)
    node = CanNode()

    if len(sys.argv)==2 and sys.argv[1] == "1":
        # For computer testing mode
        print("\n--- CAN Controller Manual Node ---")        
        print("Press 'q' to quit\n")
        try:
            while rclpy.ok():
                try:
                    user_input = input(">> ").strip().lower()
                except EOFError:
                    break

                if user_input == 'q':
                    node.get_logger().info("Shutting down...")
                    break
                
                node.publish_frame_manual(user_input)
                rclpy.spin_once(node, timeout_sec=0)
        except KeyboardInterrupt:
            pass
    else:
        rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()