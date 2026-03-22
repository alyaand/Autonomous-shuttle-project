import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import math
import numpy as np
from geometry_msgs.msg import TwistStamped, PolygonStamped
from nift_interfaces.msg import LocalTrajectory, TrajectoryPoint

# Constants
NAV_GOAL_TOLERANCE = 1.0        # [m]
NAV_BASE_SPEED = 2.0            # [m/s]
NAV_DECEL_DISTANCE = 6.0        # [m]
NAV_MIN_CRAWL_SPEED = 0.5       # [m/s]
LOCAL_PATH_HORIZON = 20         # How many waypoints ahead to send to the controller
SEARCH_WINDOW = 4               # How many waypoints ahead to check for our current position

class PlannerNode(Node):
    def __init__(self):
        super().__init__('planner_node')

        # Sub/Pub
        # TODO: Lidar logic double check
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.gps_vel_callback, qos_profile_sensor_data)
        # self.sub_vel = self.create_subscription(PolygonStamped, 'obstacles_topic', self.lidar_callback, 50)
        self.publisher_plan = self.create_publisher(LocalTrajectory, '/control', 10)

        # TF2 SETUP
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # TODO: Waypoints setup
        self.declare_parameter('waypoints', [0.0, 0.0])
        waypoints_flat = self.get_parameter('waypoints').value
        self.waypoints = [waypoints_flat[i:i + 2] for i in range(0, len(waypoints_flat), 2)]

        # State Variables
        self.current_wp_idx = 0
        self.curr_x = 0.0
        self.curr_y = 0.0
        self.curr_yaw = 0.0
        self.current_speed = 0.0
        
        self.timer = self.create_timer(0.1, self.plan_loop)
        self.get_logger().info("Planner Node has started. Generating Local Trajectories.")

    # ===========================================#
    # =========== CALLBACK FUNCTIONS ============#
    # ===========================================#
    def gps_vel_callback(self, msg: TwistStamped):
        self.current_speed = msg.twist.linear.x

    def lidar_callback(self, msg:PolygonStamped):
        # TODO: add lidar logic
        pass

    # ===========================================#
    # ============ HELPER FUNCTIONS =============#
    # ===========================================#
    def _get_robot_pose(self):
        try:
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform('map', 'base_link', now)
            
            self.curr_x = trans.transform.translation.x
            self.curr_y = trans.transform.translation.y
            
            # TODO: need to double check
            q = trans.transform.rotation
            # Euler from Quaternion formula for Yaw (Z-axis rotation)
            siny_cosp = 2 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
            self.curr_yaw = math.atan2(siny_cosp, cosy_cosp)
            return True
            
        except TransformException as ex:
            self.get_logger().info(f'Could not transform map to base_link: {ex}')
            return False    

    def _update_current_waypoint_index(self):
        """
        Finds the closest waypoint to the robot to track progress.
        Searches a small window ahead to avoid skipping large sections of the track.
        """
        search_end = min(self.current_wp_idx + SEARCH_WINDOW, len(self.waypoints))
        min_dist = float('inf')
        best_idx = self.current_wp_idx

        for i in range(self.current_wp_idx, search_end):
            wp = self.waypoints[i]
            dist = math.hypot(wp[0] - self.curr_x, wp[1] - self.curr_y)
            if dist < min_dist:
                min_dist = dist
                best_idx = i
                
        self.current_wp_idx = best_idx

    def _stop_robot(self):
        """Sends an empty trajectory (Controller interpret as 'stop')"""
        traj_msg = LocalTrajectory()
        traj_msg.header.stamp = self.get_clock().now().to_msg()
        traj_msg.header.frame_id = 'stop'
        
        # Add a single point at our current location with 0 speed
        stop_pt = TrajectoryPoint()
        stop_pt.x = self.curr_x
        stop_pt.y = self.curr_y
        stop_pt.target_speed = 0.0
        traj_msg.points.append(stop_pt)
        
        self.publisher_plan.publish(traj_msg)

    # ===========================================#
    # =========== MAIN PLANNER LOGIC ============#
    # ===========================================#
    def plan_loop(self):
        if not self._get_robot_pose():
            return
            
        self._update_current_waypoint_index()
        
        # Check if the shuttle arrive at final destination
        # TODO: fix with waypoint logic later on
        last_wp = self.waypoints[-1]
        dist_final = math.hypot(last_wp[0] - self.curr_x, last_wp[1] - self.curr_y)
        
        if self.current_wp_idx >= len(self.waypoints) - 2 and dist_final < NAV_GOAL_TOLERANCE:
            self._stop_robot()
            self.get_logger().info("Arrived at Final Destination.")
            self.timer.cancel()
            return
            
        # Build the Local Trajectory Message
        traj_msg = LocalTrajectory()
        traj_msg.header.stamp = self.get_clock().now().to_msg()
        traj_msg.header.frame_id = 'map'

        # Slice the upcoming waypoints
        end_idx = min(self.current_wp_idx + LOCAL_PATH_HORIZON, len(self.waypoints))
        local_waypoints = self.waypoints[self.current_wp_idx : end_idx]

        # Assign Target Speeds
        for i, wp in enumerate(local_waypoints):
            point = TrajectoryPoint()
            point.x = wp[0]
            point.y = wp[1]
            point.yaw = 0.0     # Currently waypoint has no yaw setting
            
            # Distance from this specific waypoint to the ultimate end of the map
            dist_to_end = math.hypot(last_wp[0] - wp[0], last_wp[1] - wp[1])
            
            # Smooth Deceleration logic
            # TODO: come up with different cases
            if dist_to_end < NAV_DECEL_DISTANCE:
                decel_ratio = max(0.0, (dist_to_end - NAV_GOAL_TOLERANCE) / (NAV_DECEL_DISTANCE - NAV_GOAL_TOLERANCE))
                point.target_speed = NAV_MIN_CRAWL_SPEED + (NAV_BASE_SPEED - NAV_MIN_CRAWL_SPEED) * decel_ratio
            else:
                point.target_speed = NAV_BASE_SPEED
                
            traj_msg.points.append(point)

        # Publish
        self.publisher_plan.publish(traj_msg)

def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()