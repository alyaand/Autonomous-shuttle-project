import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PolygonArray # Assuming standard types
from nav_msgs.msg import Path
import numpy as np
from typing import List, Tuple
# Note: Import additional message types here

import yaml
import os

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
        self.subscription_pos = self.create_subscription(PoseStamped, '/position', self.position_callback, 10)
        self.subscription_obs = self.create_subscription(PolygonArray, '/obstacles', self.obstacle_callback, 10)

        # Publisher (Message type not sure yet)
        self.publisher_plan = self.create_publisher(Path, '/plan', 10)

        # State Variables
        self.current_pose = None
        self.obstacles = []
        self.waypoints = self._load_map_waypoints() # Load JSON/YAML here
        
        # Main Timer (Control Loop - 10Hz)
        self.timer = self.create_timer(0.1, self.plan_loop)
        self.get_logger().info("Planner Node has started.")

    def _load_map_waypoints(self):
        self.get_logger().info("Loading static waypoints from map...")
        # TODO: Implement JSON/YAML parsing here (store in self.waypoints)

        # Get the directory where this current .py file is located
        current_dir = os.path.dirname(os.path.abspath(__file__))
        file_path = os.path.join(current_dir, 'map_waypoints.yaml')

        try:
            with open(file_path, 'r') as file:
                data = yaml.safe_load(file)
                self.waypoints = data.get('waypoints', [])
                self.get_logger().info(f"Loaded {len(self.waypoints)} waypoints from {file_path}")
                
        except FileNotFoundError:
            self.get_logger().error(f"Could not find YAML file at {file_path}")
        except Exception as e:
            self.get_logger().error(f"Error: {e}")
        
    
    def _compute_path_following(self) -> tuple:
        """
        Computes velocity and steering based on perpendicular distance to the waypoint link.
        
        :param self: The PlannerNode instance.
        :return: A tuple of (steering_angle, velocity)
        """
        if len(self.waypoints) < 2:
            return 0, 0
        
        # Get current position (P) and current link (A -> B)
        A = np.array(self.waypoints[0])
        B = np.array(self.waypoints[1])
        P = np.array([self.current_pose.position.x, self.current_pose.position.y])

        # Compute the signed perpendicular distance from P to track AB
        cte, side, line_dist = calculate_signed_cte(A, B, P)

        if line_dist < 1e-6:
            self.get_logger().warn("Waypoint link A and B are identical.")
            return 0.0, 0.0

        # Map CTE to corresponding steering angle and velocity
        return get_control_from_cte(cte, side)

    def position_callback(self, msg: PoseStamped):
        """
        Updates the vehicle's current position and orientation from the localization node.
        """
        self.current_pose = msg.pose
        # TODO: Look into localization

    def obstacle_callback(self, msg: PolygonArray):
        """
        Updates the list of detected obstacles from the segmentation node.
        """
        self.obstacles = msg.polygons
        # TODO: Look into segmentation

    def plan_loop(self):
        """
        Main control and planning loop executed at a regular frequency.
        """
        if self.current_pose is None or not self.waypoints:
            return

        # --- 1. COMPUTE CONTROL ---
        # Calculate steering and velocity based on the current track (A -> B)
        steering_angle, velocity = self._compute_path_following()

        # --- 2. OBSTACLE CHECK (Example Logic) ---
        # If an obstacle is detected within a safety threshold, override velocity
        # if self._is_obstacle_ahead():
        #     self.get_logger().warn("Obstacle detected! Emergency Braking.")
        #     velocity = 0.0

        # --- 3. PUBLISH DRIVE COMMANDS ---
        # Here you would publish to your drive topic (e.g., AckermannDrive or Twist)
        # self.publisher_drive.publish(self._create_drive_msg(steering_angle, velocity))

        # --- 4. PATH VISUALIZATION ---
        new_plan = Path()
        new_plan.header.stamp = self.get_clock().now().to_msg()
        new_plan.header.frame_id = "map"

        # Convert waypoints list [(x1,y1), (x2,y2)...] to PoseStamped objects
        path_poses = []
        for wp in self.waypoints:
            ps = PoseStamped()
            ps.header = new_plan.header
            ps.pose.position.x = float(wp[0])
            ps.pose.position.y = float(wp[1])
            ps.pose.position.z = 0.0
            ps.pose.orientation.w = 1.0  # Identity quaternion
            path_poses.append(ps)

        new_plan.poses = path_poses
        self.publisher_plan.publish(new_plan)

def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()