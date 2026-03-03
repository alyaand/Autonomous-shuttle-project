import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from typing import List, Tuple
from nav_msgs.msg import Path
from geometry_msgs.msg import TwistStamped
from .utils import calculate_signed_cte, get_control_from_cte

class PlannerNode(Node):
    def __init__(self):
        super().__init__('planner_node')

        # Subscribers (Message types needs to change according to Localization & Segmentation node)
        #       Note: subscriber to /gnss/fix is replaced with tf2, check plan_loop()
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.gps_vel_callback, qos_profile_sensor_data)
        # self.sub_obs = self.create_subscription(PolygonArray, '/obstacles', self.obstacle_callback, 10)

        # Publisher (Message type not sure yet)
        self.publisher_plan = self.create_publisher(TwistStamped, '/control', 10)

        # --- TF2 SETUP ---
        # The buffer stores the last few seconds of TF data.
        self.tf_buffer = Buffer()
        # The listener secretly subscribes to /tf and feeds the buffer.
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # State Variables
        self.current_x = 0.0
        self.current_y = 0.0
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
        # 1. Ask TF2 for the shuttle's current coordinates
        try:
            # Look up the transform from 'map' (parent) to 'base_link' (child)
            trans = self.tf_buffer.lookup_transform(
                'map',
                'base_link',
                rclpy.time.Time() # Getting the latest available transform
            )
            
            # Update state variables directly from the transform translation
            self.current_x = trans.transform.translation.x
            self.current_y = trans.transform.translation.y

            self.get_logger().info(f"Position: x={self.current_x:.2f}m, y={self.current_y:.2f}m")
            
        except TransformException as ex:
            self.get_logger().warn(f"Waiting for map -> base_link transform: {ex}")
            # Do not proceed with planning if we don't know where the shuttle is!
            return

        # --- COMPUTE CONTROL ---
        # Calculate steering and velocity based on the current track (A -> B)
        # steering_angle, velocity = self._compute_path_following()

        # --- OBSTACLE CHECK ---
        # If an obstacle is detected within a safety threshold, override velocity

        # --- PUBLISH DRIVE COMMANDS ---
        # Here you would publish to your drive topic
        pass
        

def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()