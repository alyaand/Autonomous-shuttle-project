import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import math
import numpy as np

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker
from nift_planner._navigation_utils import NavAlgos

# Constants
NAV_GOAL_TOLERANCE = 1.0        # [m]
NAV_PURE_PURSUIT_LD_MIN = 4.0   # [m]
NAV_PURE_PURSUIT_LD_MAX = 8.0   # [m]
NAV_BASE_SPEED = 3.5            # [m/s]
NAV_CTE_TOLERANCE = 1.5         # [m]
NAV_DECEL_DISTANCE = 6.0        # [m]
NAV_MIN_CRAWL_SPEED = 0.5       # [m/s]

class PlannerNode(Node):
    def __init__(self):
        super().__init__('planner_node')

        path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # Subscribers 
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.gps_vel_callback, qos_profile_sensor_data)
        self.path_sub = self.create_subscription(Path, '/planned_path', self.path_callback, path_qos)
        # TODO: add lidar node topic
        # self.sub_obs = self.create_subscription(PolygonArray, '/obstacles', self.obstacle_callback, 10)

        # Publisher
        self.cmd_pub = self.create_publisher(TwistStamped, '/control', 10)
        self.marker_pub = self.create_publisher(Marker, '/waypoint_target_marker', 10)  # Visualization

        # TF2 SETUP
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # State Variables
        self.waypoints = []
        self.current_wp_idx = 0
        self.curr_x = 0.0
        self.curr_y = 0.0
        self.curr_x_rear = 0.0
        self.curr_y_rear = 0.0
        self.curr_yaw = 0.0
        self.curr_vel = 0.0
        # TODO: Figure out what vars needed for obj detection
        
        self.timer = self.create_timer(0.1, self.plan_loop)
        self.get_logger().info("Planner Node has started. Waiting for /planned_path...")

    def gps_vel_callback(self, msg: TwistStamped):
        """ Handles incoming Velocity data. """
        self.curr_vel = msg.twist.linear.x

    def path_callback(self, msg: Path):
        """ Dynamically updates waypoints when a new path is received. """
        if len(msg.poses) < 2:
            self.waypoints = []
            self.current_wp_idx = 0
            self._stop_robot()
            self.get_logger().warning('Received /planned_path with fewer than 2 poses; cleared current route')
            return

        self.waypoints = [
            [pose.pose.position.x, pose.pose.position.y]
            for pose in msg.poses
        ]
        self.current_wp_idx = 0
        self.get_logger().info(f'Received new planned_path with {len(self.waypoints)} waypoints')

    def get_robot_pose(self):
        """
        Look up the current position of the robot in the MAP frame.
            In simulation: This automatically handles the GPS + Odom fusion.
            In reality:    The tf2 tree now only got gps location, no heading info
        """
        try:
            # Look up transform from 'map' to 'base_link'
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform('map', 'base_link', now)
            
            self.curr_x = trans.transform.translation.x
            self.curr_y = trans.transform.translation.y
            
            # TODO: Convert Quaternion to Yaw (Haven't figure out this part)
            # q = trans.transform.rotation
            # self.curr_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

            return True
        except TransformException as ex:
            self.get_logger().info(f'Could not transform map to base_link: {ex}')
            return False

    #=================== MAIN CONTROL LOGIC ===================#
    def plan_loop(self):
        if not self.get_robot_pose() or len(self.waypoints) < 2:
            return
        
        # Compute the location of the rear of the shuttle (for pure pursuit)       
        self.curr_x_rear = self.curr_x - (NavAlgos.SHUTTLE_WHEELBASE / 2.0) * math.cos(self.curr_yaw)
        self.curr_y_rear = self.curr_y - (NavAlgos.SHUTTLE_WHEELBASE / 2.0) * math.sin(self.curr_yaw)
        
        base_speed = NAV_BASE_SPEED
        dist_final = 999.0
        
        # Loop-Safe Stopping & Deceleration logic
        is_final_segment = (self.current_wp_idx >= len(self.waypoints) - 2)

        if is_final_segment:
            last_wp = self.waypoints[-1]
            dist_final = math.hypot(last_wp[0] - self.curr_x_rear, last_wp[1] - self.curr_y_rear)

            # Stop Condition
            if dist_final < NAV_GOAL_TOLERANCE:
                self._stop_robot()
                self.get_logger().info("Arrived at Final Destination.")
                self.waypoints = []  # Clear to prevent re-triggering
                return

            # Deceleration Condition
            if dist_final < NAV_DECEL_DISTANCE:
                decel_ratio = (dist_final - NAV_GOAL_TOLERANCE) / (NAV_DECEL_DISTANCE - NAV_GOAL_TOLERANCE)
                decel_ratio = np.clip(decel_ratio, 0.0, 1.0)
                base_speed = NAV_MIN_CRAWL_SPEED + (NAV_BASE_SPEED - NAV_MIN_CRAWL_SPEED) * decel_ratio
        
        # Define Adaptive Lookahead (ld)
        speed_ratio = np.clip(abs(self.curr_vel) / NAV_BASE_SPEED, 0.0, 1.0)
        ld = NAV_PURE_PURSUIT_LD_MIN + (NAV_PURE_PURSUIT_LD_MAX - NAV_PURE_PURSUIT_LD_MIN) * speed_ratio

        # Get Interpolated Target Point and CTE, and publish the Target point on RViz
        tx, ty, cte = self._get_lookahead_point(ld)
        # self.publish_marker(tx, ty)

        # Run pure pursuit navigation algorithm
        steering_angle = NavAlgos.pure_pursuit(
            self.curr_x_rear, self.curr_y_rear,     # Use rear here
            self.curr_yaw, tx, ty, ld
        )

        # Implement Speed Control
        speed_factor = np.clip(1.0 - (cte / NAV_CTE_TOLERANCE), 0.5, 1.0)
        steer_limit_factor = 1.0 - (abs(steering_angle) / NavAlgos.SHUTTLE_MAX_STEERING_ANGLE) * 0.4
        target_speed = np.clip(base_speed * speed_factor * steer_limit_factor, NAV_MIN_CRAWL_SPEED, NavAlgos.SHUTTLE_MAX_SPEED)

        # Publish speed and steering angle to the controller
        msg = TwistStamped()
        msg.header.frame_id = 'go'  # Note: anything except estop will be fine, 'estop' triggers estop CAN message
        msg.twist.linear.x = target_speed
        msg.twist.angular.z = np.clip(steering_angle, 
                                -NavAlgos.SHUTTLE_MAX_STEERING_ANGLE, 
                                NavAlgos.SHUTTLE_MAX_STEERING_ANGLE)    # Clip between -15 ~ 15 degrees
        self.cmd_pub.publish(msg)
        
        self.get_logger().info(f'v: {target_speed:.2f} | Ld: {ld:.2f} | CTE: {cte:.2f} | next_WP: {self.current_wp_idx+1}')
        
    #==================== HELPER FUNCTION FOR PURE PURSUIT ALGO + CTE =======================#
    def _get_lookahead_point(self, lookahead_dist):
        """
        Finds the point on the path that is 'lookahead_dist' away from (curr_x, curr_y).
        Returns: (target_x, target_y, cross_track_error)
        """
        best_point = None
        cte = 0.0
        # Search {i}-{i+1} segment & {i+1}-{i+2} segment only
        search_end_idx = min(self.current_wp_idx + 2, len(self.waypoints) - 1)

        # Iterate through current & next path segments to find the best target point
        for i in range(self.current_wp_idx, search_end_idx):
            p1 = np.array(self.waypoints[i])
            p2 = np.array(self.waypoints[i+1])
            curr_pos = np.array([self.curr_x_rear, self.curr_y_rear])

            V = p2 - p1     
            D = p1 - curr_pos 
            a = np.dot(V, V)
            b = 2 * np.dot(D, V)
            c = np.dot(D, D) - lookahead_dist**2
            discriminant = b**2 - 4*a*c

            if discriminant >= 0:
                discriminant = math.sqrt(discriminant)
                t2 = (-b + discriminant) / (2 * a)

                # Check the further point (t2), ignore the point closer to p1 (t1)
                if 0 <= t2 <= 1:
                    best_point = p1 + t2 * V
                    # Check: if the valid target point is on the next segment, 
                    # Update our waypoint index progress
                    if i > self.current_wp_idx:
                        self.get_logger().info(f"Advancing to Segment {i}-{i+1}")
                        self.current_wp_idx = i
                    break

        # Calculate Cross Track Error (CTE) for speed control
        # CTE is the shortest distance from robot to the current segment
        p1 = np.array(self.waypoints[self.current_wp_idx])
        p2 = np.array(self.waypoints[self.current_wp_idx+1])
        cte = abs(np.cross(p2-p1, p1-np.array([self.curr_x_rear, self.curr_y_rear]))) / np.linalg.norm(p2-p1)       

        # Fallback: if no intersection (segment too short or Ld too big), 
        # just aim for the next waypoint 
        if best_point is None:
            target = self.waypoints[min(self.current_wp_idx+1, len(self.waypoints)-1)]
            return target[0], target[1], cte

        return best_point[0], best_point[1], cte
    
    def _stop_robot(self):
        msg = TwistStamped()    # Sending 0.0 speed and 0.0 steering angle    
        self.cmd_pub.publish(msg)

    def publish_marker(self, x, y):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.type = Marker.SPHERE
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = 0.5
        marker.scale.x = marker.scale.y = marker.scale.z = 0.6
        marker.color.a = 1.0
        marker.color.r = 1.0
        self.marker_pub.publish(marker)

def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()