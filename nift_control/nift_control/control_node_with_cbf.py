#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import math
import numpy as np

from can_msgs.msg import Frame
from geometry_msgs.msg import TwistStamped, Vector3, PolygonStamped
from nift_interfaces.msg import LocalTrajectory
from nift_control.utils.can_node import Gear, set_command, set_estop
from nift_control.utils.implementations import *
from nift_control.utils.kinematic_bicycle2D import KinematicBicycle2D
from nift_control.utils.cbf_qp import CBFQP
from nift_integration.shuttle_config import ShuttleConfig

# Instantiate ShuttleConfig globally
shuttle = ShuttleConfig()

# Constants
CONTROL_FREQUENCY = 20              # [Hz]
WATCHDOG_TIMEOUT = 0.5              # [s]
NAV_CTE_TOLERANCE = 1.5             # [m]

class ControlNode(Node):
    def __init__(self):
        super().__init__('ControlNode')
        
        # --- Controller Setup ---
        self.long_controller = ADRCController(delta=1.0/CONTROL_FREQUENCY, b0=0.5, w_cl=2.0, k_eso=5.0)
        self.lat_controller = PurePursuitController()   # Default param in implementations.py
        self.bridge = NiftVehicleBridge()

        # --- Dynamic Model Setup ---
        robot_spec = {
            'model': 'KinematicBicycle2D',
            'wheel_base': shuttle.wheel_base,  
            'front_ax_dist': shuttle.wheel_base/2,       # Distance from base_link to front axle
            'rear_ax_dist': shuttle.wheel_base/2,        # Distance from base_link to rear axle
            'v_max': shuttle.max_speed,
            'v_min': 0.0,
            'a_max': shuttle.max_decel,    # Set to max deceleration to allow the solver to brake hard
            'delta_max': shuttle.max_steering_angle
        }
        # Calculate an approximate bounding radius for the shuttle (using hypotenuse of L/W halves)
        self.shuttle_radius = math.hypot(shuttle.length / 2.0, shuttle.width / 2.0)
        
        self.cbf_robot = KinematicBicycle2D(dt=1.0/CONTROL_FREQUENCY, robot_spec=robot_spec)
        self.safety_filter = CBFQP(self.cbf_robot, cbf_param={'alpha1': 1.0, 'alpha2': 1.0})

        # --- TF2 SETUP ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- Timestamps ---
        self.last_loop_time = self.get_clock().now()
        self.last_control_time = self.get_clock().now()
        
        # --- Subs/Pubs ---
        self.subscription_pos = self.create_subscription(LocalTrajectory, '/control', self.control_callback, 10)
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.gps_vel_callback, qos_profile_sensor_data)
        self.sub_tune = self.create_subscription(Vector3, '/tune_adrc', self.tune_callback, 10)
        self.pub = self.create_publisher(Frame, 'to_can_bus', 10)
        self.sub_obstacles = self.create_subscription(PolygonStamped, '/perception/obstacles', self.obstacle_callback, 10)

        # --- State Variables ---
        self.state = "idle"
        self.current_speed = 0.0
        self.desired_speed = 0.0
        self.desired_steer = 0.0
        self.local_path = []
        self.current_obstacles = []
        
        # Pose
        self.curr_x = 0.0
        self.curr_y = 0.0
        self.curr_yaw = 0.0

        # Control loop (20Hz)
        self.timer = self.create_timer(1.0/CONTROL_FREQUENCY, self.control_loop)
        self.get_logger().info("Control Node has started. Waiting for trajectories...")

    # ===========================================#
    #             CALLBACK FUNCTIONS             #
    # ===========================================#
    def gps_vel_callback(self, msg: TwistStamped):
        speed = msg.twist.linear.x
        if self.bridge.state == VehicleState.REVERSE:
            self.current_speed = -abs(speed)
        else:
            self.current_speed = abs(speed)

    def control_callback(self, msg_in: LocalTrajectory):
        self.last_control_time = self.get_clock().now()
        self.state = msg_in.header.frame_id
        
        # TODO: planner didn't estop logic, so simply for testing mode ?
        if self.state == 'estop':
            self.trigger_estop()
            return
            
        # Parse custom message into a clean Python list [x, y, yaw, target_speed]
        self.local_path = [
            [pt.x, pt.y, pt.yaw, pt.target_speed] for pt in msg_in.points
        ]

    def obstacle_callback(self, msg: PolygonStamped):
        """Converts a Polygon into a bounding circle for the CBF constraint."""
        pts = msg.polygon.points
        if not pts:
            self.current_obstacles = []
            return
            
        # 1. Find the centroid of the polygon
        cx = sum(p.x for p in pts) / len(pts)
        cy = sum(p.y for p in pts) / len(pts)
        
        # 2. Find the max distance from centroid to any point to get the bounding radius
        r = max(math.hypot(p.x - cx, p.y - cy) for p in pts)
        
        # 3. Store as [x, y, total_safety_radius]
        # We add the shuttle's bounding radius so the CBF mathematically treats the shuttle as a single point
        self.current_obstacles = [[cx, cy, r + self.shuttle_radius]]

    def tune_callback(self, msg: Vector3):
        self.get_logger().info(f"Live Tuning Received -> b0: {msg.x:.2f}, w_cl: {msg.y:.2f}, k_eso: {msg.z:.2f}")
        old_u_prev = self.long_controller.u_prev
        old_xhat = self.long_controller.xhat
        
        self.long_controller = ADRCController(delta=1.0/CONTROL_FREQUENCY, b0=msg.x, w_cl=msg.y, k_eso=msg.z)
        self.long_controller.u_prev = old_u_prev
        self.long_controller.xhat = old_xhat

    # ===========================================#
    #               HELPER FUNCTIONS             #
    # ===========================================#
    def _get_robot_pose(self):
        try:
            now = rclpy.time.Time()
            trans = self.tf_buffer.lookup_transform('map', 'base_link', now)
            
            self.curr_x = trans.transform.translation.x
            self.curr_y = trans.transform.translation.y
            
            q = trans.transform.rotation
            siny_cosp = 2 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
            self.curr_yaw = math.atan2(siny_cosp, cosy_cosp)
            return True
        except TransformException:
            return False
        
    def get_current_obstacles(self):
        return self.current_obstacles

    # ===========================================#
    #             MAIN CONTROL LOGIC             #
    # ===========================================#
    def control_loop(self):
        now = self.get_clock().now()
        dt = (now - self.last_loop_time).nanoseconds / 1e9
        self.last_loop_time = now

        # 1. Watchdog Check
        dt_watchdog = (now - self.last_control_time).nanoseconds / 1e9
        if dt_watchdog > WATCHDOG_TIMEOUT:
            if self.state != "inactive":
                self.get_logger().warn("Watchdog Timeout: Silencing ControlNode.")
                self.trigger_stop_and_silence()
                self.state = "inactive"
            return

        # 2. Get Current Pose
        if not self._get_robot_pose():
            return

        # 3. Path & Steering Math
        if self.state == 'stop' or len(self.local_path) == 0:
            self.desired_steer = 0.0
            self.desired_speed = 0.0
        else:
            # A. Get Nominal Commands (u_ref) using your Pure Pursuit
            nominal_steer, cte = self.lat_controller.compute(
                self.curr_x, self.curr_y, self.curr_yaw, self.current_speed, self.local_path
            )
            
            # Keep your smooth slow-down logic for the nominal speed
            base_target_speed = self.local_path[0][3]
            speed_factor = np.clip(1.0 - (cte / NAV_CTE_TOLERANCE), 0.5, 1.0)
            steer_limit_factor = 1.0 - (abs(nominal_steer) / shuttle.max_steering_angle) * 0.4
            nominal_target_speed = np.clip(
                base_target_speed * speed_factor * steer_limit_factor, 0.0, shuttle.max_speed
            )

            # B. Convert to the format safe_control expects: [acceleration, slip_angle]
            nominal_accel = (nominal_target_speed - self.current_speed) / dt 
            nominal_slip_angle = self.cbf_robot.beta(nominal_steer)
            u_ref = {'u_ref': np.array([[nominal_accel], [nominal_slip_angle]])}

            # C. Package the current state
            robot_state = np.array([[self.curr_x], [self.curr_y], [self.curr_yaw], [self.current_speed]])

            # D. The Gatekeeper Step (Safety Filter)
            obs_list = self.get_current_obstacles() 
            
            try:
                # The solver will return safe_accel and safe_slip
                u_safe = self.safety_filter.solve_control_problem(robot_state, u_ref, obs_list)
                safe_accel = u_safe[0, 0]
                safe_slip = u_safe[1, 0]
            except Exception as e:
                self.get_logger().error(f"CBF Solver Failed! Error: {e}. Triggering Estop.")
                self.trigger_estop()
                return

            # E. Convert back to Hardware Commands
            self.desired_steer = self.cbf_robot.beta_to_delta(safe_slip)
            
            # Calculate next speed using the physically safe acceleration
            next_speed = self.current_speed + (safe_accel * dt)
            self.desired_speed = np.clip(next_speed, 0.0, shuttle.max_speed)

        # 4. Longitudinal Control (ADRC)
        u = self.long_controller.compute(self.current_speed, self.desired_speed, dt)

        # 5. Hardware Mapping
        gear, brake, throttle = self.bridge.map_signals(u, self.desired_speed, self.current_speed)
        self.publish_can_frame(gear, brake, throttle)

    #==================== PUBLISH CAN FRAME ========================#
    def publish_can_frame(self, gear, brake, throttle):
        cmd = set_command(gear, brake, throttle, self.desired_steer,
                          self.state, time=self.get_clock().now().to_msg())
        self.pub.publish(cmd)

    def trigger_estop(self):
        cmd = set_estop(time=self.get_clock().now().to_msg())
        self.pub.publish(cmd)
        self.long_controller.reset()
        self.lat_controller.reset()
        self.bridge.reset()
    
    def trigger_stop_and_silence(self):
        cmd = set_command(Gear.NEUTRAL, 255, 0, self.desired_steer, "watchdog_silence",
                          time=self.get_clock().now().to_msg())
        self.pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()