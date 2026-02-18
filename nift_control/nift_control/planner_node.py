import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import numpy as np
from typing import List, Tuple

from nav_msgs.msg import Path
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import TwistStamped

def calculate_signed_cte(A: np.ndarray, B: np.ndarray, P: np.ndarray) -> tuple:
    """
    Computes signed perpendicular distance from point P to line AB.
    Returns (cte, side, line_dist)
    """
    line_vec = B - A
    line_dist = np.linalg.norm(line_vec)
    
    if line_dist < 1e-6:
        return 0.0, 0.0, line_dist
    
    # 2D cross product (determinant)
    cross_product = np.cross(line_vec, P - A)
    cte = np.abs(cross_product) / line_dist
    side = np.sign(cross_product)
    
    return cte, side, line_dist

def get_control_from_cte(cte: float, side: float) -> tuple:
    """
    Control logic mapping CTE to steering and velocity.
    """
    if cte > 2.0:
        return 15.0 * side, 1.0
    elif cte > 0.5:
        return 8.0 * side, 3.0
    else:
        return 0.0, 5.0

class PlannerNode(Node):
    def __init__(self):
        super().__init__('planner_node')

        # Subscribers (Message types needs to change according to Localization & Segmentation node)
        self.sub_fix = self.create_subscription(NavSatFix, '/gnss/fix', self.gps_fix_callback, qos_profile_sensor_data)
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.gps_vel_callback, qos_profile_sensor_data)
        # self.sub_obs = self.create_subscription(PolygonArray, '/obstacles', self.obstacle_callback, 10)

        # Publisher (Message type not sure yet)
        self.publisher_plan = self.create_publisher(Path, '/plan', 10)

        # State Variables
        self.current_lat = None
        self.current_lon = None
        self.current_speed = 0.0
        self.obstacles = []
        # self.waypoints = self._load_map_waypoints() # Load JSON/YAML here
        
        # Main Timer (Control Loop - 10Hz)
        self.timer = self.create_timer(0.1, self.plan_loop)
        self.get_logger().info("Planner Node has started.")

    # def _load_map_waypoints(self):
    #     self.get_logger().info("Loading static waypoints from map...")
    #     # TODO: Implement JSON/YAML parsing here (store in self.waypoints)

    #     return []
    
    # def _compute_path_following(self) -> tuple:
    #     """
    #     Computes velocity and steering based on perpendicular distance to the waypoint link.

    #     :return: A tuple of (steering_angle, velocity)
    #     """
    #     if len(self.waypoints) < 2:
    #         return 0, 0
        
    #     # Get current position (P) and current link (A -> B)
    #     A = np.array(self.waypoints[0])
    #     B = np.array(self.waypoints[1])
    #     P = np.array([self.current_pose.position.x, self.current_pose.position.y])

    #     # Compute the signed perpendicular distance from P to track AB
    #     cte, side, line_dist = calculate_signed_cte(A, B, P)

    #     if line_dist < 1e-6:
    #         self.get_logger().warn("Waypoint link A and B are identical.")
    #         return 0.0, 0.0

    #     # Map CTE to corresponding steering angle and velocity
    #     return get_control_from_cte(cte, side)

    def gps_fix_callback(self, msg: NavSatFix):
        """
        Handles incoming Global Position data.
        """
        # Extract coordinates
        self.current_lat = msg.latitude
        self.current_lon = msg.longitude
        alt = msg.altitude

        # Tip: In a real planner, you'd likely convert LLA to UTM or a local Map frame here
        self.get_logger().info(f"Received Fix: Lat={self.current_lat:.6f}, Lon={self.current_lon:.6f}") # Change to debug later on

    def gps_vel_callback(self, msg: TwistStamped):
        """
        Handles incoming Velocity data.
        """
        # The beacon node puts speed in twist.linear.x
        self.current_speed = msg.twist.linear.x
        
        ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        
        self.get_logger().info(f"Current Speed: {self.current_speed:.2f} m/s at time {ts}")     # Change to debug later on

    # def obstacle_callback(self, msg: PolygonArray):
    #     """
    #     Updates the list of detected obstacles from the segmentation node.
    #     """
    #     self.obstacles = msg.polygons
    #     # TODO: Look into segmentation

    def plan_loop(self):
        """
        Main control and planning loop executed at a regular frequency.
        """
        return

        # --- COMPUTE CONTROL ---
        # Calculate steering and velocity based on the current track (A -> B)
        # steering_angle, velocity = self._compute_path_following()

        # --- OBSTACLE CHECK ---
        # If an obstacle is detected within a safety threshold, override velocity

        # --- PUBLISH DRIVE COMMANDS ---
        # Here you would publish to your drive topic
        

def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()