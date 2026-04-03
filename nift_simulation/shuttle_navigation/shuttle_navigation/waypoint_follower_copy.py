import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Path
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from std_srvs.srv import Trigger
import math
import numpy as np
from .steering_controllers import PurePursuitController
from .steering_controllers import SHUTTLE_WHEELBASE, SHUTTLE_MAX_STEERING_ANGLE, SHUTTLE_MAX_SPEED

# Constants
NAV_GOAL_TOLERANCE = 1.5        # [m]
NAV_PURE_PURSUIT_LD_MIN = 4.0   # [m]
NAV_PURE_PURSUIT_LD_MAX = 8.0   # [m]
NAV_BASE_SPEED = 3.5            # [m/s]
NAV_CTE_TOLERANCE = 1.5         # [m]
NAV_DECEL_DISTANCE = 6.0        # [m]
NAV_MIN_CRAWL_SPEED = 0.5       # [m/s]

class WaypointFollowerGlobal(Node):
    def __init__(self):
        super().__init__('waypoint_follower_global')

        path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # TF Setup
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Publishers and Subscribers
        self.odom_sub = self.create_subscription(TwistStamped, '/gnss/vel', self.velocity_callback, qos_profile_sensor_data)
        self.path_sub = self.create_subscription(Path, '/planned_path', self.path_callback, path_qos)
        self.cmd_pub = self.create_publisher(TwistStamped, '/control', 10)
        self.marker_pub = self.create_publisher(Marker, '/waypoint_target_marker', 10)
        self.telemetry_pub = self.create_publisher(String, '/nav_telemetry', 10)

        # Dynamic waypoints, populated from /planned_path
        self.waypoints = []
        self.controller = None

        # Variables for control loop
        self.current_wp_idx = 0
        self.curr_x = 0.0
        self.curr_y = 0.0
        self.curr_x_rear = 0.0
        self.curr_y_rear = 0.0
        self.curr_yaw = 0.0
        self.curr_vel = 0.0

        # Navigation flag and service server
        self.is_navigating = False
        self.srv = self.create_service(Trigger, 'start_navigation', self.start_nav_callback)
        self.get_logger().info("Navigation Node Ready. Waiting for '/start_navigation' service call...")
        # Trigger cmd: ros2 service call /start_navigation std_srvs/srv/Trigger

        self.timer = self.create_timer(0.1, self.control_loop)

    def velocity_callback(self, msg):
        # We only care about the speed for the adaptive lookahead calculation
        self.curr_vel = msg.twist.linear.x

    def path_callback(self, msg: Path):
        if len(msg.poses) < 2:
            self.waypoints = []
            self.controller = None
            self.current_wp_idx = 0
            self.is_navigating = False
            self._stop_robot()
            self.get_logger().warning('Received /planned_path with fewer than 2 poses; cleared current route')
            return

        self.waypoints = [
            [pose.pose.position.x, pose.pose.position.y]
            for pose in msg.poses
        ]
        self.current_wp_idx = 0
        self.controller = PurePursuitController(
            self.waypoints,
            NAV_PURE_PURSUIT_LD_MIN,
            NAV_PURE_PURSUIT_LD_MAX,
            NAV_BASE_SPEED
        )
        self.get_logger().info(f'Received new planned_path with {len(self.waypoints)} waypoints')

    def start_nav_callback(self, request, response):
        self.is_navigating = True
        self.get_logger().info("Start Navigation Service Called! Initiating pure pursuit...")
        response.success = True
        response.message = "Navigation started successfully."
        return response

    def get_robot_pose(self):
        """
        Look up the current position of the robot in the MAP frame.
        This automatically handles the GPS + Odom fusion.
        """
        try:
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform('map', 'base_link', now)
            self.curr_x = trans.transform.translation.x
            self.curr_y = trans.transform.translation.y
            q = trans.transform.rotation
            self.curr_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return True
        except TransformException as ex:
            self.get_logger().info(f'Could not transform map to base_link: {ex}')
            return False

    def control_loop(self):
        if not self.is_navigating or not self.get_robot_pose():
            return

        if len(self.waypoints) < 2 or self.controller is None:
            return

        # Compute the location of the rear of the shuttle (for pure pursuit)
        self.curr_x_rear = self.curr_x - (SHUTTLE_WHEELBASE / 2.0) * math.cos(self.curr_yaw)
        self.curr_y_rear = self.curr_y - (SHUTTLE_WHEELBASE / 2.0) * math.sin(self.curr_yaw)

        base_speed = NAV_BASE_SPEED
        dist_final = 999.0  # Default dummy value

        # Loop-Safe Stopping & Deceleration logic
        is_final_segment = (self.current_wp_idx >= len(self.waypoints) - 2)

        if is_final_segment:
            last_wp = self.waypoints[-1]
            dist_final = math.hypot(last_wp[0] - self.curr_x_rear, last_wp[1] - self.curr_y_rear)

            # Stop Condition
            if dist_final < NAV_GOAL_TOLERANCE:
                self._stop_robot()
                self.get_logger().info("Arrived at Final Destination.")
                self.timer.cancel()
                return

            # Deceleration Condition
            if dist_final < NAV_DECEL_DISTANCE:
                decel_ratio = (dist_final - NAV_GOAL_TOLERANCE) / (NAV_DECEL_DISTANCE - NAV_GOAL_TOLERANCE)
                decel_ratio = np.clip(decel_ratio, 0.0, 1.0)
                base_speed = NAV_MIN_CRAWL_SPEED + (NAV_BASE_SPEED - NAV_MIN_CRAWL_SPEED) * decel_ratio

        # Controller
        steering_angle, tx, ty, ld, self.current_wp_idx = self.controller.compute_steering(
            self.curr_x_rear, self.curr_y_rear, self.curr_yaw, self.curr_vel, self.current_wp_idx
        )
        self.publish_marker(tx, ty)

        # Calculate CTE
        p1 = np.array(self.waypoints[self.current_wp_idx])
        p2 = np.array(self.waypoints[self.current_wp_idx + 1])
        cte = abs(np.cross(p2 - p1, p1 - np.array([self.curr_x_rear, self.curr_y_rear]))) / np.linalg.norm(p2 - p1)

        # Implement Speed Control limits
        speed_factor = np.clip(1.0 - (cte / NAV_CTE_TOLERANCE), 0.5, 1.0)
        steer_limit_factor = 1.0 - (abs(steering_angle) / SHUTTLE_MAX_STEERING_ANGLE) * 0.4
        target_speed = np.clip(base_speed * speed_factor * steer_limit_factor, 0.0, SHUTTLE_MAX_SPEED)

        # Publish speed and steering angle to the controller
        msg = TwistStamped()
        msg.header.frame_id = 'go'  # Note: anything except estop will be fine, 'estop' triggers estop CAN message
        msg.twist.linear.x = target_speed
        msg.twist.angular.z = np.clip(steering_angle, 
                                SHUTTLE_MAX_STEERING_ANGLE, 
                                SHUTTLE_MAX_STEERING_ANGLE)    # Clip between -15 ~ 15 degrees
        self.cmd_pub.publish(msg)

        # Log details to RViz
        telemetry_text = (
            f"Target V:  {target_speed:.2f} m/s\n"
            f"Curr V:    {self.curr_vel:.2f} m/s\n"
            f"Dist End:  {dist_final:.2f} m\n"
            f"CTE:       {cte:.2f} m\n"
            f"Next WP:   {self.current_wp_idx+1}\n"
            f"Pos X:     {self.curr_x:.2f}\n"
            f"Pos Y:     {self.curr_y:.2f}"
        )
        telemetry_msg = String()
        telemetry_msg.data = telemetry_text
        self.telemetry_pub.publish(telemetry_msg)

    def _stop_robot(self):
        msg = TwistStamped()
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
