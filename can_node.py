#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from can_msgs.msg import Frame   # from the can_msgs package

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


class StaticCanPublisher(Node):
    def __init__(self):
        super().__init__('static_can_publisher')
        # publish CAN frames on topic "to_can_bus"
        self.pub = self.create_publisher(Frame, 'to_can_bus', 10)
        self.get_logger().info('static CAN publisher is ready')

    def set_estop(self, msg: Frame, enable: bool=True) -> str:
        """
        Setting a CAN frame to Estop.

        :param msg: can_msgs/msg/Frame
        :param enable: A boolean for enabling estop (default True).
        :return: String 'estop' indicating the state.
        """
        msg.id = CAN_ID_ESTOP                             
        msg.data[0] = enable
        msg.dlc = DLC_ESTOP
        return 'estop'
    
    def set_command(self, msg: Frame, state:str, gear: Gear, brake: int, 
                    pedal: int, steering_angle:int) -> str:
        """
        Setting a CAN frame with vehicle movement commands.

        :param msg: can_msgs/msg/Frame
        :param state: The type of the CAN message (string label).
        :param gear: Gear enum (0: GEAR.NEUTRAL, 1: GEAR.FORWARD, 2: GEAR.REVERSE).
        :param brake: Brake percentage (integer 0 ~ 255).
        :param pedal: Pedal percentage (integer 0 ~ 255).
        :param steering_angle: Degree of steering angle (integer -15 ~ 15).
        :return: The input state string.
        """
        msg.id = CAN_ID_COMMAND                             
        msg.data[0:5] = [gear, brake, pedal, *self.compute_steering(steering_angle)]
        msg.dlc = DLC_COMMAND
    
        return state
    
    def compute_steering(self, steering_angle: int) -> tuple:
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

    def publish_frame(self, command):  
        msg = Frame()
        msg.is_rtr = False          # Remote Transmission Request (Not needed)
        msg.is_error = False        # Flag for error frames (Not needed)
        msg.is_extended = False     # Bit extension for ID (Not needed)

        # Mapping: { 'command': ('State Name', gear, brake, pedal, steering_angle) }
        cmd_map = {
            'n':  ('simple neutral', Gear.NEUTRAL, 0, 0, 0),
            'f':  ('simple forward', Gear.FORWARD, 0, 0, 0),
            'r':  ('simple reverse', Gear.REVERSE, 0, 0, 0),
            'sl': ('steer left',     Gear.FORWARD, 0, 0, -15),
            'sr': ('steer right',    Gear.FORWARD, 0, 0, 15),
            'b' : ('simple break',   Gear.NEUTRAL, 255, 0, 0),
            'f1':  ('pedal forward', Gear.FORWARD, 0, 50, 0),
            'f2':  ('pedal forward', Gear.FORWARD, 0, 100, 0),
            'f3':  ('pedal forward', Gear.FORWARD, 0, 150, 0),
            'f4':  ('pedal forward', Gear.FORWARD, 0, 200, 0),
            'r1':  ('pedal forward', Gear.REVERSE, 0, 50, 0),
            'r2':  ('pedal forward', Gear.REVERSE, 0, 100, 0),
            'r3':  ('pedal forward', Gear.REVERSE, 0, 150, 0),
            'r4':  ('pedal forward', Gear.REVERSE, 0, 200, 0)
        }

        if command == 'e':
            state = self.set_estop(msg)
        elif command in cmd_map:
            state = self.set_command(msg, *cmd_map[command])
        else:
            self.get_logger().warn(f"unknown command '{command}'")
            return

        self.pub.publish(msg)
        data_hex = ' '.join([f'{x:02X}' for x in msg.data])
        self.get_logger().info(f"Published {state}: ID=0x{msg.id:X} Data=[{data_hex}]")

def main(args=None):
    rclpy.init(args=args)
    node = StaticCanPublisher()
    
    print("\n--- CAN Controller Node ---")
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
            
            node.publish_frame(user_input)
            rclpy.spin_once(node, timeout_sec=0)

    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()