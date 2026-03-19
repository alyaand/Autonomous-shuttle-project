import numpy as np
from nift_control.can_node import Gear
from .interfaces import LongitudinalController, VehicleBridge

#========================= CONTROLLER CLASS ==========================#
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

        Returns: The calculated control signal (e.g., throttle or voltage) 
                 to be applied to the system.
        """
        error = desired_speed - current_speed
        if self.first_run:
            self.previous_error = error
            self.first_run = False

        self.integral_error = np.clip(self.integral_error + (error * dt), -50, 50)
        derivative = (error - self.previous_error) / dt
        self.previous_error = error

        return (self.kp * error) + (self.ki * self.integral_error) + (self.kd * derivative)
    
    def reset(self):
        self.integral_error = 0.0
        self.first_run = True

class ConstantController(LongitudinalController):
    """Simple debug controller that just outputs a fixed value."""
    def compute(self, current_speed, desired_speed, dt):
        return 50.0 if desired_speed > 0.1 else 0.0
    
    def reset(self):
        pass
    
#================ ACTUATOR BRIDGE ==============#
class NiftVehicleBridge(VehicleBridge):
    """Specific mapping for the NIFT CAN hardware."""
    def map_signals(self, u, target_speed):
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