import numpy as np
from nift_control.can_node import Gear
from .interfaces import LongitudinalController, VehicleBridge

#===============================================#
#============== CONTROLLER CLASS ===============#
#===============================================#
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
    def __init__(self, delta=0.05, b0=1, w_cl=2.0, k_eso=5.0, m_lim=(0, 255)):
        """
        Initialize the Active Disturbance Rejection Controller (ADRC).

        This implementation uses a discrete-time Linear Extended State Observer (LESO) 
        to estimate system states and "Total Disturbance" (f) in real-time.

        Args:
            delta (float): The fixed sampling time in seconds (e.g., 0.05 for 20Hz).
            b0 (float): Critical gain. How powerfully the throttle actually affects the speed.
            w_cl (float): Bandwidth. How aggressively the controller chases the target.
            k_eso (float): Observer ratio. How much faster the Observer thinks compared to the controller.
            m_lim (tuple): Throttle/Brake physical limits (min, max).
        """
        self.delta = delta # 1/20Hz = 0.05
        self.b0 = b0
        self.m_lim = m_lim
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
        
        u_lim = np.clip(u, self.m_lim[0], self.m_lim[1])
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