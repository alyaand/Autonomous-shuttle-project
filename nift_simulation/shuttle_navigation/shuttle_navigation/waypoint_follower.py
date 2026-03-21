import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker
import math
import numpy as np
from tf2_ros import Buffer, TransformException, TransformListener
from .navigation_utils import NavAlgos

# Constants
NAV_GOAL_TOLERANCE = 3.5        # [m]
NAV_PURE_PURSUIT_LD_MIN = 4.0   # [m]
NAV_PURE_PURSUIT_LD_MAX = 8.0   # [m]
NAV_BASE_SPEED = 3.5            # [m/s]
NAV_CTE_TOLERANCE = 1.5         # [m]

class WaypointFollowerGlobal(Node):
    def __init__(self):
        super().__init__('waypoint_follower_global')

        path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.declare_parameter('odom_topic', '/ackermann_like_controller/odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('path_frame', 'map')
        self.declare_parameter('goal_tolerance_m', NAV_GOAL_TOLERANCE)
        self.odom_topic = self.get_parameter('odom_topic').value
        self.base_frame = self.get_parameter('base_frame').value
        self.path_frame = self.get_parameter('path_frame').value
        self.goal_tolerance_m = float(self.get_parameter('goal_tolerance_m').value)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Publishers and Subscribers
        self.odom_sub = self.create_subscription(Odometry, self.odom_topic, self.odom_callback, 10)
        self.path_sub = self.create_subscription(Path, '/planned_path', self.path_callback, path_qos)
        self.cmd_pub = self.create_publisher(Twist, '/ackermann_like_controller/cmd_vel', 10)
        self.marker_pub = self.create_publisher(Marker, '/waypoint_target_marker', 10)
        
        # Dynamic waypoints, populated from /planned_path
        self.waypoints = []

        # Variables for control loop
        self.current_wp_idx = 0
        self.curr_x = 0.0
        self.curr_y = 0.0
        self.curr_x_rear = 0.0
        self.curr_y_rear = 0.0
        self.curr_yaw = 0.0
        self.curr_vel = 0.0
        self.goal_reached = False
        self.has_odom_pose = False
        self.using_tf_pose = False
        
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info(
            f'Waiting for dynamic paths on /planned_path and odometry on {self.odom_topic}; '
            f'goal tolerance={self.goal_tolerance_m:.2f} m'
        )

    def odom_callback(self, msg):
        self.curr_vel = msg.twist.twist.linear.x
        self.curr_x = msg.pose.pose.position.x
        self.curr_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        self.curr_yaw = math.atan2(
            2 * (q.w * q.z + q.x * q.y),
            1 - 2 * (q.y * q.y + q.z * q.z)
        )
        self.has_odom_pose = True

    def path_callback(self, msg: Path):
        if len(msg.poses) < 2:
            self.waypoints = []
            self.current_wp_idx = 0
            self.goal_reached = False
            self._stop_robot()
            self.get_logger().warn('Received /planned_path with fewer than 2 poses; cleared current route')
            return

        self.waypoints = [
            [pose.pose.position.x, pose.pose.position.y]
            for pose in msg.poses
        ]
        self.current_wp_idx = 0
        self.goal_reached = False
        self.get_logger().info(f'Received new planned_path with {len(self.waypoints)} waypoints')

    def get_robot_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.path_frame,
                self.base_frame,
                Time(),
            )
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            self.curr_x = translation.x
            self.curr_y = translation.y
            self.curr_yaw = math.atan2(
                2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                1 - 2 * (rotation.y * rotation.y + rotation.z * rotation.z)
            )
            self.using_tf_pose = True
            return True
        except TransformException:
            pass

        if self.has_odom_pose:
            if self.using_tf_pose:
                self.get_logger().warn(
                    f'Lost TF pose {self.path_frame}->{self.base_frame}; falling back to odometry'
                )
            self.using_tf_pose = False
            return True
        self.get_logger().info(
            f'Waiting for {self.path_frame}->{self.base_frame} TF or odometry on {self.odom_topic}'
        )
        return False

    def control_loop(self):
        if not self.get_robot_pose():
            return

        if len(self.waypoints) < 2:
            return

        if self.goal_reached:
            self._stop_robot()
            return
        
        # Check: if the next waypoint is the last one
        if self.current_wp_idx+1 >= len(self.waypoints) - 1:
            last_wp = self.waypoints[-1]
            dist_final = math.sqrt((last_wp[0]-self.curr_x)**2 + (last_wp[1]-self.curr_y)**2)
            if dist_final < self.goal_tolerance_m:
                self._stop_robot()
                self.get_logger().info(
                    f'Arrived at Final Destination within {dist_final:.2f} m '
                    f'(tolerance {self.goal_tolerance_m:.2f} m).'
                )
                self.goal_reached = True
                return

        # Compute the location of the rear of the shuttle (for pure pursuit)       
        self.curr_x_rear = self.curr_x - (NavAlgos.SHUTTLE_WHEELBASE / 2.0) * math.cos(self.curr_yaw)
        self.curr_y_rear = self.curr_y - (NavAlgos.SHUTTLE_WHEELBASE / 2.0) * math.sin(self.curr_yaw)
        
        # Define Adaptive Lookahead (ld)
        speed_ratio = np.clip(abs(self.curr_vel) / NAV_BASE_SPEED, 0.0, 1.0)
        ld = NAV_PURE_PURSUIT_LD_MIN + (NAV_PURE_PURSUIT_LD_MAX - NAV_PURE_PURSUIT_LD_MIN) * speed_ratio

        # Get Interpolated Target Point and CTE, and publish the Target point on RViz
        tx, ty, cte = self._get_lookahead_point(ld)
        self.publish_marker(tx, ty)

        # Run pure pursuit navigation algorithm
        steering_angle = NavAlgos.pure_pursuit(
            self.curr_x_rear, self.curr_y_rear,     # Use rear here
            self.curr_yaw, tx, ty, ld
        )

        # Implement Speed Control
        base_speed = NAV_BASE_SPEED
        speed_factor = np.clip(1.0 - (cte / NAV_CTE_TOLERANCE), 0.5, 1.0)
        steer_limit_factor = 1.0 - (abs(steering_angle) / NavAlgos.SHUTTLE_MAX_STEERING_ANGLE) * 0.4    # Further slow down if steering is sharp to prevent "skidding" in sim
        target_speed = np.clip(base_speed * speed_factor * steer_limit_factor, 1.0, NavAlgos.SHUTTLE_MAX_SPEED)

        # Publish speed and steering angle to the controller
        msg = Twist()
        msg.linear.x = target_speed
        msg.angular.z = np.clip(steering_angle, 
                                -NavAlgos.SHUTTLE_MAX_STEERING_ANGLE, 
                                NavAlgos.SHUTTLE_MAX_STEERING_ANGLE)    # Clip between -15 ~ 15 degrees
        self.cmd_pub.publish(msg)
        
        self.get_logger().info(f'v: {target_speed:.2f} | Ld: {ld:.2f} | CTE: {cte:.2f} | next_WP: {self.current_wp_idx+1}')
        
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

            V = p2 - p1         # Vector from P1 to P2
            D = p1 - curr_pos   # Vector from Robot to P1
            # Solve quadratic: |p1 + t*V - curr_pos|^2 = Ld^2
            #                  ((V^2)t^2 + (2DV)t + (D^2 - Ld^2) = 0)
            a = np.dot(V, V)
            b = 2 * np.dot(D, V)
            c = np.dot(D, D) - lookahead_dist**2
            discriminant = b**2 - 4*a*c

            if discriminant >= 0:
                discriminant = math.sqrt(discriminant)
                # t1 = (-b - discriminant) / (2 * a)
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
        msg = Twist()
        self.cmd_pub.publish(msg)
    
    #=============== VISUALIZATION =====================#
    def publish_marker(self, x, y):
        marker = Marker()
        marker.header.frame_id, marker.type = "map", Marker.SPHERE
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = x, y, 0.5
        marker.scale.x = marker.scale.y = marker.scale.z = 0.6
        marker.color.a, marker.color.r = 1.0, 1.0 
        self.marker_pub.publish(marker)

def main():
    rclpy.init()
    node = WaypointFollowerGlobal()
    rclpy.spin(node)
    rclpy.shutdown()
