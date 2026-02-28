import math
import numpy as np

class NavAlgos:
    @staticmethod
    def simple_goto(curr_x, curr_y, curr_yaw, target_x, target_y):
        """Simple Proportional Control (The one that currently fails turns)"""
        dx = target_x - curr_x
        dy = target_y - curr_y
        angle_to_target = math.atan2(dy, dx)
        alpha = angle_to_target - curr_yaw
        return math.atan2(math.sin(alpha), math.cos(alpha))

    @staticmethod
    def pure_pursuit(curr_x, curr_y, curr_yaw, target_x, target_y, lookahead_dist=1.5):
        """
        Pure Pursuit Logic:
        Calculates the curvature required to hit a lookahead point.
        For Ackermann: steering_angle = atan(2 * L * sin(alpha) / lookahead_dist)
        """
        L = 1.0 # Approximate wheelbase of your shuttle
        dx = target_x - curr_x
        dy = target_y - curr_y
        
        # Angle to the lookahead point
        alpha = math.atan2(dy, dx) - curr_yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        
        # Ackermann Steering Formula
        steering_angle = math.atan2(2.0 * L * math.sin(alpha), lookahead_dist)
        return steering_angle