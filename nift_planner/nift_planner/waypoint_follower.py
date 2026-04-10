#!/usr/bin/env python3
"""
File: waypoint_follower.py
Author: Kane Weng
Date: Mar 19, 2026

Description:
  The primary trajectory execution node for the NiFT planner. It receives 
  a global path and utilizes a lateral controller (e.g., Pure Pursuit) to 
  calculate the necessary steering and velocity commands to track the route. 
  It actively monitors the cross-track error (CTE) and distance to the 
  final destination to dynamically scale the vehicle's speed for safety.

  Key Features:
  - Sim/Real Abstraction: Utilizes a ROS 2 parameter (`use_sim_mode`) to 
    seamlessly toggle command outputs between the simulation interface 
    (Twist) and the physical real-world control stack (TwistStamped).
  - Adaptive Speed Control: Automatically decelerates as it approaches the 
    final waypoint or if the vehicle experiences high cross-track error.
  - Diagnostic & Telemetry Streams: Publishes live navigation statistics 
    and visual target markers to RViz for real-time debugging.

Usage:
  ros2 run nift_planner waypoint_follower --ros-args -p use_sim_mode:=false
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped, Twist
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
from nift_integration.shuttle_config import ShuttleConfig

# Import centralized vehicle configuration
config = ShuttleConfig()

# --- DIAGNOSTICS IMPORTS ---
import diagnostic_updater
import diagnostic_msgs.msg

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

        # Declare the sim mode parameter (Default is False -> Real World Mode)
        self.declare_parameter('use_sim_mode', False)
        self.use_sim_mode = self.get_parameter('use_sim_mode').value

        path_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        # TF Setup
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # ---------------------------------------------------------
        # Architecture Toggle: Sim vs. Real Pubs & Subs
        # ---------------------------------------------------------
        if self.use_sim_mode:
            self.get_logger().info("--- Running in SIMULATION Mode ---")
            self.cmd_pub = self.create_publisher(Twist, '/ackermann_like_controller/cmd_vel', 10)
        else:
            self.get_logger().info("--- Running in REAL WORLD Mode ---")
            self.cmd_pub = self.create_publisher(TwistStamped, '/control', 10)

        # Common Publishers / Subscribers
        self.odom_sub = self.create_subscription(TwistStamped, '/gnss/vel', self.velocity_callback, qos_profile_sensor_data)
        self.path_sub = self.create_subscription(Path, '/planned_path', self.path_callback, path_qos)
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

        # --- DIAGNOSTICS SETUP ---
        self.diag_updater = diagnostic_updater.Updater(self)
        self.diag_updater.setHardwareID("nav_stack")
        self.diag_updater.add("Waypoint Follower", self._diagnostics_callback)

        self.get_logger().info("Navigation Node Ready. Waiting for '/start_navigation' service call...")

        self.timer = self.create_timer(0.1, self.control_loop)

    #================================================================#
    #                      CALLBACK FUNCTIONS                        #
    #================================================================#
    def _diagnostics_callback(self, stat):
        stat.add("Sim Mode Enabled", str(self.use_sim_mode))
        stat.add("Active Waypoints", str(len(self.waypoints)))
        stat.add("Current Target IDX", str(self.current_wp_idx))
        stat.add("Is Navigating (Flag)", str(self.is_navigating))
        
        if self.is_navigating and len(self.waypoints) < 2:
            stat.summary(diagnostic_msgs.msg.DiagnosticStatus.ERROR, "Navigating is TRUE but no valid path exists!")
        elif self.is_navigating:
            stat.summary(diagnostic_msgs.msg.DiagnosticStatus.OK, "Actively following route")
        elif len(self.waypoints) >= 2:
            stat.summary(diagnostic_msgs.msg.DiagnosticStatus.OK, "Route loaded, waiting for Start Navigation command")
        else:
            stat.summary(diagnostic_msgs.msg.DiagnosticStatus.OK, "Idle: Waiting for goal")
        return stat
    
    def velocity_callback(self, msg: TwistStamped):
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

    #================================================================#
    #                      MAIN CONTROL LOGIC                        #
    #================================================================#
    def control_loop(self):
        if not self.is_navigating or not self._get_robot_pose():
            return

        if len(self.waypoints) < 2 or self.controller is None:
            return

        # Compute the location of the rear of the shuttle (for pure pursuit)
        self.curr_x_rear = self.curr_x - (config.wheel_base / 2.0) * math.cos(self.curr_yaw)
        self.curr_y_rear = self.curr_y - (config.wheel_base / 2.0) * math.sin(self.curr_yaw)

        base_speed = NAV_BASE_SPEED
        dist_final = 999.0  

        # Loop-Safe Stopping & Deceleration logic
        is_final_segment = (self.current_wp_idx >= len(self.waypoints) - 2)

        if is_final_segment:
            last_wp = self.waypoints[-1]
            dist_final = math.hypot(last_wp[0] - self.curr_x_rear, last_wp[1] - self.curr_y_rear)

            if dist_final < NAV_GOAL_TOLERANCE:
                self._stop_robot()
                self.get_logger().info("Arrived at Final Destination.")
                self.timer.cancel()
                return

            if dist_final < NAV_DECEL_DISTANCE:
                decel_ratio = (dist_final - NAV_GOAL_TOLERANCE) / (NAV_DECEL_DISTANCE - NAV_GOAL_TOLERANCE)
                decel_ratio = np.clip(decel_ratio, 0.0, 1.0)
                base_speed = NAV_MIN_CRAWL_SPEED + (NAV_BASE_SPEED - NAV_MIN_CRAWL_SPEED) * decel_ratio

        # Controller
        steering_angle, tx, ty, ld, self.current_wp_idx = self.controller.compute_steering(
            self.curr_x_rear, self.curr_y_rear, self.curr_yaw, self.curr_vel, self.current_wp_idx
        )
        self._publish_marker(tx, ty)

        # Calculate CTE (Safely bounded)
        next_idx = min(self.current_wp_idx + 1, len(self.waypoints) - 1)
        p1 = np.array(self.waypoints[self.current_wp_idx])
        p2 = np.array(self.waypoints[next_idx])

        dist = np.linalg.norm(p2 - p1)
        if dist < 1e-6:
            cte = 0.0
        else:
            cte = abs(np.cross(p2 - p1, p1 - np.array([self.curr_x_rear, self.curr_y_rear]))) / dist

        # Implement Speed Control limits
        speed_factor = np.clip(1.0 - (cte / NAV_CTE_TOLERANCE), 0.5, 1.0)
        steer_limit_factor = 1.0 - (abs(steering_angle) / config.max_steering_angle) * 0.4
        target_speed = np.clip(base_speed * speed_factor * steer_limit_factor, 0.0, config.max_speed)
        target_steer = np.clip(steering_angle, -config.max_steering_angle, config.max_steering_angle)

        # ---------------------------------------------------------
        # Publish correctly formatted message based on mode
        # ---------------------------------------------------------
        if self.use_sim_mode:
            msg = Twist()
            msg.linear.x = float(target_speed)
            msg.angular.z = float(target_steer)
            self.cmd_pub.publish(msg)
        else:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg() # <--- ADD THIS
            msg.header.frame_id = 'base_link'                  # <--- CHANGE TO 'base_link' (unless 'go' is strictly required by your CAN node)
            msg.twist.linear.x = float(target_speed)
            msg.twist.angular.z = float(target_steer)
            self.cmd_pub.publish(msg)

        # Log details to RViz
        telemetry_text = (
            f"Target V:  {target_speed:.2f} m/s\n"
            f"Curr V:    {self.curr_vel:.2f} m/s\n"
            f"Dist End:  {dist_final:.2f} m\n"
            f"CTE:       {cte:.2f} m\n"
            f"Next WP:   {self.current_wp_idx+1}"
        )
        telemetry_msg = String()
        telemetry_msg.data = telemetry_text
        self.telemetry_pub.publish(telemetry_msg)

    #================================================================#
    #                       HELPER FUNCTIONS                         #
    #================================================================#
    def _stop_robot(self):
        if self.use_sim_mode:
            self.cmd_pub.publish(Twist())
        else:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg() # <--- ADD THIS
            msg.header.frame_id = 'base_link'                  # <--- ADD THIS
            self.cmd_pub.publish(msg)

    def _get_robot_pose(self):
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

    def _publish_marker(self, x, y):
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