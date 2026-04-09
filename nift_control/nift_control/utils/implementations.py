"""
File: implementations.py
Author: Kane Weng
Date: Mar 14, 2026

Description:
  Concrete implementations of the vehicle control interfaces defined in interfaces.py.
  Contains lateral steering controllers (Pure Pursuit), longitudinal speed 
  controllers (PID, Active Disturbance Rejection Control), and Vehicle Bridges 
  that utilize a Finite State Machine to safely map raw control signals into 
  physical hardware actuation (gear, brake, throttle).
"""

import math
import numpy as np
from .can_node import Gear
from .interfaces import LongitudinalController, LateralController, VehicleBridge
from enum import Enum
from nift_integration.shuttle_config import ShuttleConfig

shuttle = ShuttleConfig()

class VehicleState(Enum):
    STANDBY = 0
    FORWARD = 1
    REVERSE = 2
    BRAKING_TO_REVERSE = 3
    BRAKING_TO_FORWARD = 4

__all__ = [
    "PurePursuitController",
    "PIDController",
    "ADRCController",
    "ConstantController",
    "SimpleVehicleBridge",
    "NiftVehicleBridge",
    "VehicleState"
]

# Constants
CAN_CMD_LIMIT = 255           # Maximum CAN bus actuator command (0-255)

# ===============================================#
#               LATERAL CONTROLLERS              #
# ===============================================#
class PurePursuitController(LateralController):
    def __init__(self, ld_min, ld_max, base_speed):
        self.L = shuttle.wheel_base
        self.ld_min = ld_min
        self.ld_max = ld_max
        self.base_speed = base_speed

    def compute(self, curr_x, curr_y, curr_yaw, curr_speed, local_path):
        if not local_path or len(local_path) < 2:
            return 0.0, 0.0 # Safety fallback if path is empty

        # Calculate Adaptive Lookahead
        speed_ratio = np.clip(abs(curr_speed) / self.base_speed, 0.0, 1.0)
        ld = self.ld_min + (self.ld_max - self.ld_min) * speed_ratio

        # Find the Lookahead Point on the local path
        tx, ty = self._get_lookahead_point(curr_x, curr_y, ld, local_path)

        # Compute Pure Pursuit Steering Angle
        # Shift coordinates to rear axle
        curr_x_rear = curr_x - (self.L / 2.0) * math.cos(curr_yaw)
        curr_y_rear = curr_y - (self.L / 2.0) * math.sin(curr_yaw)

        dx = tx - curr_x_rear
        dy = ty - curr_y_rear
        
        alpha = math.atan2(dy, dx) - curr_yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha)) # Normalize
        
        steering_angle = math.atan2(2.0 * self.L * math.sin(alpha), ld)

        # Calculate Cross Track Error (CTE) against the first path segment
        p1 = np.array(local_path[0][:2])
        p2 = np.array(local_path[1][:2])
        cte = abs(np.cross(p2-p1, p1-np.array([curr_x_rear, curr_y_rear]))) / np.linalg.norm(p2-p1)

        return steering_angle, cte

    def _get_lookahead_point(self, curr_x, curr_y, ld, local_path):
        """Scans the provided local path segment for the lookahead intersection."""
        best_point = None
        curr_pos = np.array([curr_x, curr_y])

        # RESTRICTION: Only check the first 3 segments to prevent U-turn skipping
        search_end = min(3, len(local_path) - 1)

        for i in range(search_end):
            p1 = np.array(local_path[i][:2])
            p2 = np.array(local_path[i+1][:2])

            V = p2 - p1         
            D = p1 - curr_pos   
            
            a = np.dot(V, V)
            b = 2 * np.dot(D, V)
            c = np.dot(D, D) - ld**2
            discriminant = b**2 - 4*a*c

            if discriminant >= 0:
                discriminant = math.sqrt(discriminant)
                t2 = (-b + discriminant) / (2 * a)

                if 0 <= t2 <= 1:
                    best_point = p1 + t2 * V
                    break

        if best_point is None:
            # FALLBACK: Aim directly at the next immediate waypoint (index 1)
            target = local_path[min(1, len(local_path) - 1)]
            return target[0], target[1]

        return best_point[0], best_point[1]

    def reset(self):
        pass

# ===============================================#
#            LONGITUDINAL CONTROLLERS            #
# ===============================================#
class PIDController(LongitudinalController):
    def __init__(self, kp=40.0, ki=0.5, kd=0.1):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.integral_error = 0.0
        self.previous_error = 0.0
        self.first_run = True

    def compute(self, current_speed:float, desired_speed:float, dt:float) -> float:
        """
        PID Control Logic
        
        Args: current_speed (float): The current measured speed of the system.
              desired_speed (float): The target speed the system aims to reach.
              dt (float): The time interval since the last update (delta time).

        Returns: The calculated control signal to be applied to the system.
        """
        error = desired_speed - current_speed
        if self.first_run:
            self.previous_error = error
            self.first_run = False

        self.integral_error = np.clip(self.integral_error + (error * dt), -50, 50)
        derivative = (error - self.previous_error) / dt
        self.previous_error = error

        u = (self.kp * error) + (self.ki * self.integral_error) + (self.kd * derivative)
        u_lim = np.clip(u, -CAN_CMD_LIMIT, CAN_CMD_LIMIT)

        return u_lim
    
    def reset(self):
        self.integral_error = 0.0
        self.first_run = True

class ADRCController(LongitudinalController):
    def __init__(self, delta=0.05, b0=1, w_cl=2.0, k_eso=5.0):
        """
        Initialize the Active Disturbance Rejection Controller (ADRC).

        This implementation uses a discrete-time Linear Extended State Observer (LESO) 
        to estimate system states and "Total Disturbance" (f) in real-time.

        Args:
            delta (float): The fixed sampling time in seconds (e.g., 0.05 for 20Hz).
            b0 (float): Critical gain. How powerfully the throttle actually affects the speed.
            w_cl (float): Bandwidth. How aggressively the controller chases the target.
            k_eso (float): Observer ratio. How much faster the Observer thinks compared to the controller.
        """
        self.delta = delta # 1/20Hz = 0.05
        self.b0 = b0
        self.u_prev = 0.0
        
        # --- 1. TUNING THE CONTROLLER ---
        # Convert the desired bandwidth (w_cl) into a Proportional Gain (Kp).
        # The math guarantees the shuttle will settle on the target speed in ~4/w_cl seconds.
        t_settle = 4 / w_cl
        sCL = -4 / t_settle
        self.Kp = -2 * sCL
        
        # --- 2. TUNING THE OBSERVER ---
        # The observer needs to be faster than the controller so it can detect 
        # disturbances (like a hill) before the controller tries to react.
        sESO = k_eso * sCL
        zESO = np.exp(sESO * delta) # Moving from continuous time to discrete steps
        
        # self.L is the "Correction factor". It tells the observer how much to change its guess 
        # when its prediction doesn't match the actual sensor reading.
        self.L = np.array([
            1 - (zESO)**2,                 # How fast to correct the speed estimate
            (1 / delta) * (1 - zESO)**2    # How fast to correct the disturbance estimate
        ]).reshape(-1, 1)

        # --- 3. THE INTERNAL PHYSICS ENGINE ---
        # These matrices represent the ideal, frictionless physics of the shuttle.
        self.Ad = np.array([[1, delta], [0, 1]])   # State transition (Speed + Disturbance)
        self.Bd = np.array([[b0 * delta], [0]])    # How the throttle input affects the state
        self.Cd = np.array([[1, 0]])               # We only have a sensor for state 1 (Speed)
        
        # Pre-compute the Observer's "Update Matrix". 
        # This combines the ideal physics (Ad, Bd) with the correction factor (L).
        self.oA = self.Ad - self.L @ self.Cd @ self.Ad
        self.oB = self.Bd - self.L @ self.Cd @ self.Bd

        # --- 4. MEMORY ---
        # self.xhat is the observer's notebook: 
        # xhat[0] = Estimated Speed
        # xhat[1] = Estimated Ghost Force (Total Disturbance)
        self.xhat = np.zeros((2, 1))

    def compute(self, y, r, dt=None):
        """
        Calculate the next control action.
        y: Current measured speed
        r: Target speed
        dt: Actual time since last call (Optional: ADRC usually assumes fixed self.delta)
        """
        # --- STEP 1: THE OBSERVER UPDATES ITS NOTEBOOK ---
        # xhat[k] = oA*xhat[k-1] + oB*u[k-1] + L*y[k]
        # New guess = (Internal Physics * Old Guess) + (Physics * Last Throttle) + (Correction * Actual Sensor)
        self.xhat = self.oA @ self.xhat + self.oB * self.u_prev + self.L * y
        est_speed = self.xhat[0, 0]
        est_disturbance = self.xhat[1, 0]
        
        # --- STEP 2: THE CONTROL LAW ---
        # u = (Proportional Control) - (Disturbance Cancellation)
        # 1. Kp * (r - est_speed): Standard P-control acting on the *clean* estimated speed, not the noisy sensor.
        # 2. - est_disturbance: We perfectly subtract the unknown friction/hill forces.
        # 3. / b0: We scale the whole thing by how powerful our motor is.
        u = (self.Kp * (r - est_speed) - est_disturbance) / self.b0
        
        u_lim = np.clip(u, -CAN_CMD_LIMIT, CAN_CMD_LIMIT)
        self.u_prev = u_lim
        return u_lim

    def reset(self):
        self.xhat = np.zeros((2, 1))
        self.u_prev = 0.0

class ConstantController(LongitudinalController):
    """Clear the Observer's memory (useful if the vehicle is stopped and restarted)"""
    def compute(self, current_speed, desired_speed, dt):
        return 50.0 if desired_speed > 0.1 else 0.0
    
    def reset(self):
        pass
    
#===============================================#
#               ACTUATOR BRIDGE                 #
#===============================================#
class SimpleVehicleBridge(VehicleBridge):
    """Specific mapping for the NIFT CAN hardware."""
    def map_signals(self, u, target_speed, current_speed):
        if u >= 0:
            throttle = int(np.clip(u, 0, 255))
            brake = 0
            # Stay in Forward unless we explicitly want to be stopped
            gear = Gear.FORWARD if target_speed > 0.05 else Gear.NEUTRAL
        else:
            throttle = 0
            brake = int(np.clip(abs(u), 0, 255))
            gear = Gear.FORWARD # Keep gear engaged while braking for engine braking/control
        return gear, brake, throttle
    
    def reset(self):
        pass
    
class NiftVehicleBridge(VehicleBridge):
    def __init__(self):
        self.state = VehicleState.STANDBY
        self.zero_speed_tolerance = 0.1  # m/s (speed at which we consider the vehicle "stopped")

    def map_signals(self, u, target_speed, current_speed):
        """
        Maps the ADRC control effort (u) to physical gear, brake, and throttle,
        guarded by a Finite State Machine.
        """
        
        # ==========================================
        # 1. STATE MACHINE TRANSITIONS
        # ==========================================
        is_stopped = abs(current_speed) <= self.zero_speed_tolerance
        
        if self.state == VehicleState.STANDBY:
            if target_speed > self.zero_speed_tolerance:
                self.state = VehicleState.FORWARD
            elif target_speed < -self.zero_speed_tolerance:
                self.state = VehicleState.REVERSE

        elif self.state == VehicleState.FORWARD:
            if target_speed < -self.zero_speed_tolerance:
                self.state = VehicleState.BRAKING_TO_REVERSE
            elif abs(target_speed) <= self.zero_speed_tolerance and is_stopped:
                self.state = VehicleState.STANDBY

        elif self.state == VehicleState.REVERSE:
            if target_speed > self.zero_speed_tolerance:
                self.state = VehicleState.BRAKING_TO_FORWARD
            elif abs(target_speed) <= self.zero_speed_tolerance and is_stopped:
                self.state = VehicleState.STANDBY

        elif self.state == VehicleState.BRAKING_TO_REVERSE:
            # 1. PRIORITY: Did the planner change its mind back to forward?
            if target_speed > self.zero_speed_tolerance: 
                self.state = VehicleState.FORWARD
            
            # 2. If intent hasn't changed, check if we have successfully stopped
            elif is_stopped:
                if abs(target_speed) <= self.zero_speed_tolerance:
                    self.state = VehicleState.STANDBY # Planner decided to just park it
                else:
                    self.state = VehicleState.REVERSE # Safe to shift into reverse

        elif self.state == VehicleState.BRAKING_TO_FORWARD:
            # 1. PRIORITY: Did the planner change its mind back to reverse?
            if target_speed < -self.zero_speed_tolerance: 
                self.state = VehicleState.REVERSE
            
            # 2. If intent hasn't changed, check if we have successfully stopped
            elif is_stopped:
                if abs(target_speed) <= self.zero_speed_tolerance:
                    self.state = VehicleState.STANDBY # Planner decided to just park it
                else:
                    self.state = VehicleState.FORWARD # Safe to shift into forward

        # ==========================================
        # 2. MAP 'u' TO HARDWARE BASED ON STATE
        # ==========================================
        throttle = 0
        brake = 0
        gear = Gear.NEUTRAL
        actuation_mag = int(np.clip(abs(u), 0, CAN_CMD_LIMIT))

        if self.state in [VehicleState.FORWARD, VehicleState.BRAKING_TO_REVERSE]:
            gear = Gear.FORWARD
            if u > 0 and self.state == VehicleState.FORWARD:
                throttle = actuation_mag
            else:
                brake = actuation_mag
                if self.state == VehicleState.BRAKING_TO_REVERSE:
                    brake = max(brake, 50) 

        elif self.state in [VehicleState.REVERSE, VehicleState.BRAKING_TO_FORWARD]:
            gear = Gear.REVERSE
            if u < 0 and self.state == VehicleState.REVERSE:
                throttle = actuation_mag
            else:
                brake = actuation_mag
                if self.state == VehicleState.BRAKING_TO_FORWARD:
                    brake = max(brake, 50)

        elif self.state == VehicleState.STANDBY:
            gear = Gear.NEUTRAL
            brake = max(actuation_mag, 50) 

        return gear, brake, throttle
    
    def reset(self):
        self.state = VehicleState.STANDBY