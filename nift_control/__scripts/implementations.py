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

class ADRCController(LongitudinalController):
    def __init__(self, order=1, delta=0.05, b0=1.0, w_cl=2.0, k_eso=5.0, m_lim=(0, 255)):
        self.delta = delta # 1/20Hz = 0.05
        self.b0 = b0
        
        # 1. Discrete Pole Placement (The "Herbst" Method)
        sCL = -w_cl
        self.Kp = -2 * sCL if order == 1 else sCL**2
        
        sESO = k_eso * sCL
        zESO = np.exp(sESO * delta)
        
        # Discrete Observer Gains
        self.L = np.array([
            1 - (zESO)**2,
            (1 / delta) * (1 - zESO)**2
        ]).reshape(-1, 1)

        # 2. State Space Matrices (Discrete)
        self.Ad = np.array([[1, delta], [0, 1]])
        self.Bd = np.array([[b0 * delta], [0]])
        self.Cd = np.array([[1, 0]])
        
        # Pre-compute the observer matrix: (Ad - L*Cd*Ad)
        self.oA = self.Ad - self.L @ self.Cd @ self.Ad
        self.oB = self.Bd - self.L @ self.Cd @ self.Bd

        self.xhat = np.zeros((2, 1))
        self.m_lim = m_lim
        self.u_prev = 0.0

    def compute(self, y, r, dt):
        """
        Initialize the Active Disturbance Rejection Controller (ADRC).

        This implementation uses a discrete-time Linear Extended State Observer (LESO) 
        to estimate system states and "Total Disturbance" (f) in real-time.

        Args:
            order (int): System order (1 for speed tracking).
            delta (float): Sampling time in seconds (1/frequency).
            b0 (float): Critical gain parameter (system sensitivity to input).
            w_cl (float): Desired closed-loop bandwidth (controller aggression).
            k_eso (float): Observer bandwidth ratio (usually 5x to 10x of w_cl).
            m_lim (tuple): Magnitude limits for the output signal (min, max).
        """
        # 1. Update Observer (One-step update)
        # xhat[k] = oA*xhat[k-1] + oB*u[k-1] + L*y[k]
        self.xhat = self.oA @ self.xhat + self.oB * self.u_prev + self.L * y
        
        # 2. Control Law
        # u = (Kp/b0)*r - (w.T @ xhat)
        # simplified for 1st order:
        u = (self.Kp / self.b0) * r - (self.Kp / self.b0 * self.xhat[0,0] + 1/self.b0 * self.xhat[1,0])
        
        # 3. Apply Magnitude Limits (Saturation)
        u_lim = np.clip(u, self.m_lim[0], self.m_lim[1])
        
        self.u_prev = u_lim
        return u_lim

    def reset(self):
        self.xhat = np.zeros((2, 1))
        self.u_prev = 0.0

class ConstantController(LongitudinalController):
    """Simple debug controller that just outputs a fixed value."""
    def compute(self, current_speed, desired_speed, dt):
        return 50.0 if desired_speed > 0.1 else 0.0
    
    def reset(self):
        pass
    
#===============================================#
#============== ACTUATOR BRIDGE ================#
#===============================================#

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