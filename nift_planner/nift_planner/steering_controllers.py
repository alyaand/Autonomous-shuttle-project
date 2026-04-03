import math
import numpy as np

# ==========================================
# VEHICLE CONSTANTS
# ==========================================
SHUTTLE_WHEELBASE = 2.082           # [m]
SHUTTLE_MAX_STEERING_ANGLE = 0.2618 # [rad], equivalent to ±15 degrees
SHUTTLE_MAX_SPEED = 4.91744         # [m/s]


# ==========================================
# LATERAL CONTROLLERS
# ==========================================
class PurePursuitController:
    def __init__(self, waypoints, ld_min, ld_max, base_speed):
        self.waypoints = waypoints
        self.ld_min = ld_min
        self.ld_max = ld_max
        self.base_speed = base_speed

    def compute_steering(self, curr_x_rear, curr_y_rear, curr_yaw, curr_vel, current_wp_idx):
        """
        Calculates the pure pursuit steering angle.
        Returns: (steering_angle, target_x, target_y, lookahead_dist, updated_wp_idx)
        """
        # Define Adaptive Lookahead (ld)
        speed_ratio = np.clip(abs(curr_vel) / self.base_speed, 0.0, 1.0)
        ld = self.ld_min + (self.ld_max - self.ld_min) * speed_ratio

        # Get Target Point
        tx, ty, new_idx = self._get_lookahead_point(curr_x_rear, curr_y_rear, ld, current_wp_idx)

        # Pure Pursuit Math (Moved from NavAlgos)
        dx = tx - curr_x_rear
        dy = ty - curr_y_rear
        
        # Angle to the lookahead point
        alpha = math.atan2(dy, dx) - curr_yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))    # Normalize alpha
        
        # Ackermann Steering Formula
        steering_angle = math.atan2(2.0 * SHUTTLE_WHEELBASE * math.sin(alpha), ld)

        return steering_angle, tx, ty, ld, new_idx

    def _get_lookahead_point(self, curr_x_rear, curr_y_rear, lookahead_dist, current_wp_idx):
        best_point = None
        search_end_idx = min(current_wp_idx + 20, len(self.waypoints) - 1)  # Need to verify
        updated_idx = current_wp_idx

        for i in range(current_wp_idx, search_end_idx):
            p1 = np.array(self.waypoints[i])
            p2 = np.array(self.waypoints[i+1])
            curr_pos = np.array([curr_x_rear, curr_y_rear])

            V = p2 - p1         
            D = p1 - curr_pos   
            
            a = np.dot(V, V)
            b = 2 * np.dot(D, V)
            c = np.dot(D, D) - lookahead_dist**2
            discriminant = b**2 - 4*a*c

            if discriminant >= 0:
                discriminant = math.sqrt(discriminant)
                t2 = (-b + discriminant) / (2 * a)

                if 0 <= t2 <= 1:
                    best_point = p1 + t2 * V
                    if i > current_wp_idx:
                        updated_idx = i
                    break

        if best_point is None:
            target = self.waypoints[min(current_wp_idx+1, len(self.waypoints)-1)]
            return target[0], target[1], updated_idx

        return best_point[0], best_point[1], updated_idx


class SimpleGotoController:
    """ 
    Proportional Control (Example of how easy it is to add new controllers)
    """
    def __init__(self, waypoints):
        self.waypoints = waypoints

    def compute_steering(self, curr_x, curr_y, curr_yaw, current_wp_idx):
        # Target the immediate next waypoint
        tx, ty = self.waypoints[min(current_wp_idx + 1, len(self.waypoints) - 1)]
        
        # Simple math (Moved from NavAlgos)
        dx = tx - curr_x
        dy = ty - curr_y
        angle_to_target = math.atan2(dy, dx)
        alpha = angle_to_target - curr_yaw
        steering_angle = math.atan2(math.sin(alpha), math.cos(alpha))  # Normalize alpha

        # We return a dummy 'ld' value of 0.0 to match the output signature
        return steering_angle, tx, ty, 0.0, current_wp_idx