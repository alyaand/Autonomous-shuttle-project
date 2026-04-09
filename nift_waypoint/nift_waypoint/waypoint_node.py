#!/usr/bin/env python3
import heapq
import math

import rclpy
import rclpy.duration
import rclpy.time
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from tf2_ros import Buffer, TransformListener

import lanelet2
from lanelet2.projection import UtmProjector
from lanelet2.traffic_rules import Locations, Participants
from lanelet2.routing import RoutingGraph

from sensor_msgs.msg import NavSatFix

from geometry_msgs.msg import PoseStamped, Point, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA, Bool

# --- DIAGNOSTICS IMPORTS ---
import diagnostic_updater
import diagnostic_msgs.msg

class WaypointNode(Node):
    def __init__(self):
        super().__init__('waypoint_node')

        self.declare_parameter('map_file', '')
        self.declare_parameter('map_origin_lat', 42.3005)
        self.declare_parameter('map_origin_lon', -83.6987)
        self.declare_parameter('fix_topic', '/gnss/fix')
        self.declare_parameter('odom_topic', '/ackermann_like_controller/odom')
        self.declare_parameter('map_publish_period_s', 1.0)
        self.declare_parameter('auto_align_to_first_fix', True)
        self.declare_parameter('path_downsample_stride', 5)
        self.declare_parameter('vehicle_wheelbase_m', 2.082)
        self.declare_parameter('vehicle_max_steering_angle_rad', 0.2618)
        self.declare_parameter('planning_min_turn_radius_margin', 1.10)
        self.declare_parameter('relaxed_turn_radius_margin', 0.85)
        self.declare_parameter('curvature_check_point_step', 3)
        self.declare_parameter('max_candidate_routes', 40)
        self.declare_parameter('max_search_expansions', 3000)
        self.declare_parameter('allow_lane_changes_in_search', False)
        self.declare_parameter('offroad_distance_threshold_m', 15.0)
        self.declare_parameter('bridge_bezier_pts', 8)

        self.map_file = self.get_parameter('map_file').value
        self.map_origin_lat = self.get_parameter('map_origin_lat').value
        self.map_origin_lon = self.get_parameter('map_origin_lon').value
        self.fix_topic = self.get_parameter('fix_topic').value
        self.odom_topic = self.get_parameter('odom_topic').value
        self.map_publish_period_s = self.get_parameter('map_publish_period_s').value
        self.auto_align_to_first_fix = self.get_parameter('auto_align_to_first_fix').value
        self.path_downsample_stride = max(1, int(self.get_parameter('path_downsample_stride').value))
        self.vehicle_wheelbase_m = float(self.get_parameter('vehicle_wheelbase_m').value)
        self.vehicle_max_steering_angle_rad = float(
            self.get_parameter('vehicle_max_steering_angle_rad').value
        )
        self.planning_min_turn_radius_margin = float(
            self.get_parameter('planning_min_turn_radius_margin').value
        )
        self.relaxed_turn_radius_margin = float(
            self.get_parameter('relaxed_turn_radius_margin').value
        )
        self.curvature_check_point_step = max(
            1, int(self.get_parameter('curvature_check_point_step').value)
        )
        self.max_candidate_routes = max(1, int(self.get_parameter('max_candidate_routes').value))
        self.max_search_expansions = max(1, int(self.get_parameter('max_search_expansions').value))
        self.allow_lane_changes_in_search = bool(
            self.get_parameter('allow_lane_changes_in_search').value
        )
        self.offroad_distance_threshold_m = float(
            self.get_parameter('offroad_distance_threshold_m').value
        )
        self.bridge_bezier_pts = max(4, int(self.get_parameter('bridge_bezier_pts').value))

        if not self.map_file:
            self.get_logger().error('map_file parameter is empty')
            raise RuntimeError('map_file parameter is empty')
        if abs(math.tan(self.vehicle_max_steering_angle_rad)) < 1e-6:
            self.get_logger().error('vehicle_max_steering_angle_rad is too small')
            raise RuntimeError('vehicle_max_steering_angle_rad is too small')

        self.fix_count = 0
        self.odom_count = 0
        self.latest_goal = None
        self.latest_map_point_local = None
        self.latest_start_lanelet = None
        self.latest_start_point_abs = None
        self.latest_goal_point_local = None
        self.latest_goal_point_abs = None
        self.display_offset_x = 0.0
        self.display_offset_y = 0.0
        self.display_alignment_initialized = True
        self.pending_goal_until_start = False
        self.manual_start_selected = False
        self.vehicle_min_turn_radius_m = (
            self.vehicle_wheelbase_m / math.tan(self.vehicle_max_steering_angle_rad)
        )
        self.planning_min_turn_radius_m = (
            self.vehicle_min_turn_radius_m * self.planning_min_turn_radius_margin
        )
        self.relaxed_turn_radius_m = (
            self.vehicle_min_turn_radius_m * self.relaxed_turn_radius_margin
        )
        self._lanelet_length_cache = {}
        self._lanelet_center_cache = {}
        self.vehicle_heading_rad = 0.0
        self.force_offroad = False

        # TF lookup: used to get vehicle position in the map frame,
        # correctly accounting for the map→odom offset managed by initialpose_teleport.py
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.get_logger().info(f'Loading map from: {self.map_file}')
        self.get_logger().info(
            f'Using origin lat={self.map_origin_lat}, lon={self.map_origin_lon}'
        )

        origin = lanelet2.io.Origin(self.map_origin_lat, self.map_origin_lon)
        self.projector = UtmProjector(origin)

        self.lanelet_map = lanelet2.io.load(self.map_file, self.projector)
        origin_point = lanelet2.core.GPSPoint(self.map_origin_lat, self.map_origin_lon, 0.0)
        projected_origin = self.projector.forward(origin_point)
        self.map_origin_x = projected_origin.x
        self.map_origin_y = projected_origin.y
        self._initialize_display_offset_from_map()

        self.traffic_rules = lanelet2.traffic_rules.create(
            Locations.Germany,
            Participants.Vehicle
        )

        self.routing_graph = RoutingGraph(self.lanelet_map, self.traffic_rules)

        num_lanelets = len(self.lanelet_map.laneletLayer)
        self.get_logger().info(f'Map loaded successfully. lanelet count = {num_lanelets}')

        self.sub_fix = self.create_subscription(
            NavSatFix,
            self.fix_topic,
            self.fix_callback,
            qos_profile_sensor_data
        )
        self.sub_odom = self.create_subscription(
            Odometry,
            self.odom_topic,
            self.odom_callback,
            10
        )

        self.sub_goal = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_callback,
            10
        )
        self.sub_initial_pose = self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self.initial_pose_callback,
            10
        )

        self.path_pub = self.create_publisher(
            Path,
            '/planned_path',
            latched_qos
        )
        self.map_marker_pub = self.create_publisher(
            MarkerArray,
            '/lanelet_map_markers',
            latched_qos
        )

        self.start_goal_marker_pub = self.create_publisher(
            MarkerArray,
            '/start_goal_markers',
            10
        )

        self.route_marker_pub = self.create_publisher(
            MarkerArray,
            '/navigation_waypoints',
            10
        )

        # Subscribe to /force_offroad (std_msgs/Bool) to manually override routing mode.
        # Publish True to force direct bezier path; False to return to threshold-based auto mode.
        # Example: ros2 topic pub --once /force_offroad std_msgs/msg/Bool '{data: true}'
        self.sub_force_offroad = self.create_subscription(
            Bool,
            '/force_offroad',
            self._force_offroad_callback,
            10,
        )

        self.get_logger().info(
            f'Subscribing to GNSS on {self.fix_topic} and odom on {self.odom_topic}; '
            f'publishing map-centered markers; use /initialpose to override the auto start; '
            f'path downsample stride={self.path_downsample_stride}; '
            'route mode=lanelet shortest_path'
        )

        # --- DIAGNOSTICS SETUP ---
        self.diag_updater = diagnostic_updater.Updater(self)
        self.diag_updater.setHardwareID("nav_stack")
        self.diag_updater.add("Lanelet2 Router", self._diagnostics_callback)

        self.publish_map_markers()
        self.map_timer = self.create_timer(self.map_publish_period_s, self.publish_map_markers)

    def _diagnostics_callback(self, stat):
        stat.add("Map File", self.map_file)
        stat.add("GNSS Fix Count", str(self.fix_count))
        stat.add("Force Offroad Enabled", str(self.force_offroad))
        
        if not hasattr(self, 'lanelet_map') or len(self.lanelet_map.laneletLayer) == 0:
            stat.summary(diagnostic_msgs.msg.DiagnosticStatus.ERROR, "Lanelet2 Map is EMPTY or failed to load!")
        elif self.latest_start_lanelet is None:
            stat.summary(diagnostic_msgs.msg.DiagnosticStatus.WARN, "Waiting for valid start location (GPS or 2D Pose Estimate)...")
        else:
            stat.summary(diagnostic_msgs.msg.DiagnosticStatus.OK, "Map loaded and localized to Lanelet network")
        return stat
    
    def fix_callback(self, msg: NavSatFix):
        if self.manual_start_selected:
            return

        if self.fix_count == 0:
            self.get_logger().info(
                f'Received first GPS fix on {self.fix_topic}: '
                f'lat={msg.latitude:.8f}, lon={msg.longitude:.8f}, alt={msg.altitude:.3f}'
            )

        map_point_abs = self.projector.forward(
            lanelet2.core.GPSPoint(msg.latitude, msg.longitude, msg.altitude)
        )
        display_x, display_y = self._to_display_xy(map_point_abs.x, map_point_abs.y)
        self.latest_map_point_local = lanelet2.core.BasicPoint2d(display_x, display_y)

        query_pt = lanelet2.core.BasicPoint2d(map_point_abs.x, map_point_abs.y)
        self.latest_start_point_abs = query_pt
        nearest = lanelet2.geometry.findNearest(self.lanelet_map.laneletLayer, query_pt, 1)

        if len(nearest) == 0:
            self.latest_start_lanelet = None
            self.get_logger().warn('No nearest start lanelet found')
            return

        nearest_dist, nearest_lanelet = nearest[0]
        self.latest_start_lanelet = nearest_lanelet

        self.publish_start_goal_markers()
        if self.pending_goal_until_start and self.latest_goal is not None:
            self.pending_goal_until_start = False
            self.get_logger().info('Re-processing queued goal_pose after GPS start update')
            self._handle_goal(self.latest_goal)

        self.fix_count += 1
        if self.fix_count % 10 == 0:
            self.get_logger().info(
                f'GNSS lat={msg.latitude:.8f}, lon={msg.longitude:.8f} -> '
                f'local map x={self.latest_map_point_local.x:.3f}, '
                f'y={self.latest_map_point_local.y:.3f} | '
                f'start lanelet id={nearest_lanelet.id}, dist={nearest_dist:.3f}'
            )

    def odom_callback(self, msg: Odometry):
        self.vehicle_heading_rad = self._heading_from_quaternion(msg.pose.pose.orientation)
        if self.manual_start_selected:
            return

        # When GPS fix data is available, fix_callback owns the position update.
        # odom_callback only provides a fallback for simulation startup (before the
        # first GPS fix arrives) and for heading tracking via TF.
        # This avoids overwriting fix_callback's correct lat/lon-derived position with
        # TF coordinates from shuttle_tf_node, which uses a different origin
        # (first GPS fix) than the display frame that _display_to_lanelet_xy expects.
        if self.fix_count > 0:
            # Still try to refine heading from TF if available (more accurate than raw odom).
            try:
                tf_stamped = self.tf_buffer.lookup_transform(
                    'map',
                    'base_link',
                    rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.05),
                )
                self.vehicle_heading_rad = self._heading_from_quaternion(
                    tf_stamped.transform.rotation
                )
            except Exception:
                pass
            return

        # No GPS fix yet: use TF or raw odom for initial position.
        # Prefer TF-based position (map frame) over raw odom (odom frame).
        # This is essential after "2D Pose Estimate": initialpose_teleport.py rebases
        # map→odom so the model appears at the clicked position, but the raw odom
        # coordinate is still in the old odom frame. The TF lookup gives the correct
        # map-frame position of the vehicle after any map→odom rebase.
        try:
            tf_stamped = self.tf_buffer.lookup_transform(
                'map',
                'base_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.05),
            )
            start_x = tf_stamped.transform.translation.x
            start_y = tf_stamped.transform.translation.y
            self.vehicle_heading_rad = self._heading_from_quaternion(
                tf_stamped.transform.rotation
            )
        except Exception:
            # TF not ready yet (e.g. controller not loaded): fall back to raw odom.
            # This is only correct when map→odom is identity (startup / real vehicle).
            start_x = msg.pose.pose.position.x
            start_y = msg.pose.pose.position.y

        self.latest_map_point_local = lanelet2.core.BasicPoint2d(start_x, start_y)

        start_x_abs, start_y_abs = self._display_to_lanelet_xy(start_x, start_y)
        start_pt = lanelet2.core.BasicPoint2d(start_x_abs, start_y_abs)
        self.latest_start_point_abs = start_pt
        nearest = lanelet2.geometry.findNearest(
            self.lanelet_map.laneletLayer,
            start_pt,
            1
        )

        if len(nearest) == 0:
            self.latest_start_lanelet = None
            self.publish_start_goal_markers()
            self.get_logger().warn('No nearest start lanelet found for vehicle odometry')
            return

        start_dist, start_lanelet = nearest[0]
        self.latest_start_lanelet = start_lanelet
        self.publish_start_goal_markers()

        if self.odom_count == 0:
            self.get_logger().info(
                f'Received first vehicle odom on {self.odom_topic}: '
                f'x={start_x:.3f}, y={start_y:.3f} | '
                f'start lanelet id={start_lanelet.id}, dist={start_dist:.3f}'
            )

        self.odom_count += 1

        if self.pending_goal_until_start and self.latest_goal is not None:
            self.pending_goal_until_start = False
            self.get_logger().info('Re-processing queued goal_pose after vehicle odom start update')
            self._handle_goal(self.latest_goal)

    def initial_pose_callback(self, msg: PoseWithCovarianceStamped):
        start_x = msg.pose.pose.position.x
        start_y = msg.pose.pose.position.y

        # NOTE: manual_start_selected is intentionally NOT set here.
        # In simulation, initialpose_teleport.py handles teleporting the Gazebo model and
        # rebasing map→odom. After the teleport, odom naturally reflects the new position,
        # so we let odom_callback continue updating the start point.
        # Setting manual_start_selected=True here would freeze the green dot at the clicked
        # position and prevent odom from tracking the vehicle after teleport.
        self.latest_map_point_local = lanelet2.core.BasicPoint2d(start_x, start_y)

        start_x_abs, start_y_abs = self._display_to_lanelet_xy(start_x, start_y)
        start_pt = lanelet2.core.BasicPoint2d(start_x_abs, start_y_abs)
        self.latest_start_point_abs = start_pt
        nearest = lanelet2.geometry.findNearest(
            self.lanelet_map.laneletLayer,
            start_pt,
            1
        )

        if len(nearest) == 0:
            self.latest_start_lanelet = None
            self.publish_start_goal_markers()
            self.get_logger().warn('No nearest start lanelet found for /initialpose')
            return

        start_dist, start_lanelet = nearest[0]
        self.latest_start_lanelet = start_lanelet
        self.publish_start_goal_markers()

        self.get_logger().info(
            f'Received manual start /initialpose: x={start_x:.3f}, y={start_y:.3f} | '
            f'start lanelet id={start_lanelet.id}, dist={start_dist:.3f}'
        )

        if self.pending_goal_until_start and self.latest_goal is not None:
            self.pending_goal_until_start = False
            self.get_logger().info('Re-processing queued goal_pose after /initialpose')
            self._handle_goal(self.latest_goal)

    def _force_offroad_callback(self, msg: Bool):
        self.force_offroad = msg.data
        self.get_logger().info(
            f'Force-offroad mode {"ENABLED" if msg.data else "DISABLED"}: '
            f'{"direct bezier path regardless of lanelets" if msg.data else "back to threshold-based auto mode"}'
        )

    def goal_callback(self, msg: PoseStamped):
        self.latest_goal = msg
        self._handle_goal(msg)

    def _handle_goal(self, msg: PoseStamped):
        if self.latest_start_lanelet is None:
            self.pending_goal_until_start = True
            self.get_logger().warn(
                'Queued goal_pose until a valid start point is available from /initialpose or GPS'
            )
            return

        self.clear_route_markers()

        goal_x_abs, goal_y_abs = self._display_to_lanelet_xy(
            msg.pose.position.x,
            msg.pose.position.y
        )
        goal_pt = lanelet2.core.BasicPoint2d(goal_x_abs, goal_y_abs)
        self.latest_goal_point_abs = goal_pt
        self.latest_goal_point_local = lanelet2.core.BasicPoint2d(
            msg.pose.position.x,
            msg.pose.position.y,
        )

        nearest = lanelet2.geometry.findNearest(
            self.lanelet_map.laneletLayer,
            goal_pt,
            1
        )

        if len(nearest) == 0:
            self.get_logger().warn('No nearest goal lanelet found')
            return

        goal_dist, goal_lanelet = nearest[0]
        self.publish_start_goal_markers()

        self.get_logger().info(
            f'Received local goal_pose: x={msg.pose.position.x:.3f}, '
            f'y={msg.pose.position.y:.3f}, z={msg.pose.position.z:.3f} | '
            f'goal lanelet id={goal_lanelet.id}, dist={goal_dist:.3f}'
        )

        if self.latest_start_lanelet is None:
            self.get_logger().warn('Cannot plan route yet: no valid GNSS/start lanelet')
            return

        if self.force_offroad or goal_dist > self.offroad_distance_threshold_m:
            self.get_logger().info(
                f'Goal is {goal_dist:.1f} m from nearest lanelet '
                f'(threshold {self.offroad_distance_threshold_m:.1f} m); '
                'planning direct offroad path'
            )
            if self.latest_start_point_abs is not None:
                path_msg, pts_abs = self._build_offroad_path_msg(
                    self.latest_start_point_abs,
                    self.vehicle_heading_rad,
                    goal_pt,
                )
                if len(path_msg.poses) >= 2:
                    self.path_pub.publish(path_msg)
                    self.publish_route_markers_3phase(pts_abs, [], [])
                    return
            self.publish_empty_path()
            self.clear_route_markers()
            return

        self.plan_and_publish(self.latest_start_lanelet, goal_lanelet)

    def plan_and_publish(self, start_lanelet, goal_lanelet):
        lanelets, route_search_summary = self.find_feasible_lanelet_path(start_lanelet, goal_lanelet)

        if not lanelets:
            # Offroad fallback: direct bezier from vehicle position to goal
            if self.latest_start_point_abs is not None and self.latest_goal_point_abs is not None:
                path_msg, pts_abs = self._build_offroad_path_msg(
                    self.latest_start_point_abs,
                    self.vehicle_heading_rad,
                    self.latest_goal_point_abs,
                )
                if len(path_msg.poses) >= 2:
                    self.path_pub.publish(path_msg)
                    self.publish_route_markers_3phase(pts_abs, [], [])
                    self.get_logger().warn(
                        f'No lanelet route found; published direct offroad path '
                        f'({len(pts_abs)} pts). {route_search_summary}'
                    )
                    return
            self.publish_empty_path()
            self.clear_route_markers()
            self.get_logger().warn(
                f'No feasible route found from lanelet {start_lanelet.id} to {goal_lanelet.id}. '
                f'{route_search_summary}'
            )
            return

        # Phase 2: lanelet centerline points in abs frame
        lanelet_pts_abs = self.build_path_points_abs(
            lanelets,
            start_point_abs=self.latest_start_point_abs,
            goal_point_abs=self.latest_goal_point_abs,
        )

        # Phase 1: entry leg — bezier from vehicle position to first lanelet point
        entry_pts_abs = self._build_entry_leg_abs(
            self.latest_start_point_abs,
            self.vehicle_heading_rad,
            lanelet_pts_abs,
        )

        # Phase 3: exit leg — bezier from last lanelet point to actual goal
        exit_pts_abs = self._build_exit_leg_abs(
            lanelet_pts_abs,
            self.latest_goal_point_abs,
        )

        # Stitch all three phases and downsample
        all_pts_abs = entry_pts_abs + lanelet_pts_abs + exit_pts_abs
        sampled_pts = self._downsample_path_points(all_pts_abs)

        if len(sampled_pts) < 2:
            self.publish_empty_path()
            self.clear_route_markers()
            self.get_logger().warn(
                'Trimmed/downsampled 3-phase route produced fewer than 2 poses; '
                f'not publishing a drivable path. {route_search_summary}'
            )
            return

        path_msg = self._abs_pts_to_path_msg(sampled_pts)
        self.path_pub.publish(path_msg)
        self.publish_route_markers_3phase(entry_pts_abs, lanelet_pts_abs, exit_pts_abs)
        self.get_logger().info(
            f'Published 3-phase path: {len(entry_pts_abs)} entry + '
            f'{len(lanelet_pts_abs)} lanelet + {len(exit_pts_abs)} exit '
            f'= {len(sampled_pts)} sampled poses. {route_search_summary}'
        )

    def find_feasible_lanelet_path(self, start_lanelet, goal_lanelet):
        if start_lanelet.id == goal_lanelet.id:
            return [start_lanelet], 'Using same-lanelet route'

        route = self.routing_graph.getRoute(start_lanelet, goal_lanelet, 0)
        if route is None:
            return None, 'lanelet2 shortest-path lookup returned no route'

        shortest_path = route.shortestPath()
        if shortest_path is None or len(shortest_path) == 0:
            return None, 'lanelet2 shortestPath() returned no lanelets'

        shortest_lanelets = list(shortest_path)
        return shortest_lanelets, f'Using shortest route with {len(shortest_lanelets)} lanelets'

    def search_alternative_feasible_path(
        self,
        start_lanelet,
        goal_lanelet,
        min_turn_radius_threshold,
        search_label,
    ):
        queue = []
        search_counter = 0
        candidate_count = 0
        expansions = 0

        start_cost = self._lanelet_length(start_lanelet)
        start_estimate = start_cost + self._heuristic_lanelet_cost(start_lanelet, goal_lanelet)
        heapq.heappush(
            queue,
            (start_estimate, start_cost, search_counter, [start_lanelet], {start_lanelet.id}),
        )
        search_counter += 1

        while queue and expansions < self.max_search_expansions:
            _, path_cost, _, lanelet_path, visited_ids = heapq.heappop(queue)
            expansions += 1
            current_lanelet = lanelet_path[-1]

            if current_lanelet.id == goal_lanelet.id:
                candidate_count += 1
                feasible, min_radius = self.is_lanelet_path_feasible(
                    lanelet_path,
                    min_turn_radius_threshold,
                )
                if feasible:
                    return lanelet_path, (
                        f'Using {search_label} candidate route #{candidate_count} after '
                        f'{expansions} expansions; '
                        f'{len(lanelet_path)} lanelets; '
                        f'min radius {self._format_radius(min_radius)} '
                        f'(threshold {min_turn_radius_threshold:.2f} m)'
                    )

                self.get_logger().warn(
                    f'Rejected {search_label} candidate route #{candidate_count}: '
                    f'min radius {self._format_radius(min_radius)} < '
                    f'{min_turn_radius_threshold:.2f} m'
                )
                if candidate_count >= self.max_candidate_routes:
                    break
                continue

            for next_lanelet in self.routing_graph.following(
                current_lanelet,
                self.allow_lane_changes_in_search,
            ):
                if next_lanelet.id in visited_ids:
                    continue

                next_path = lanelet_path + [next_lanelet]
                next_visited = set(visited_ids)
                next_visited.add(next_lanelet.id)
                next_cost = path_cost + self._lanelet_length(next_lanelet)
                next_estimate = next_cost + self._heuristic_lanelet_cost(next_lanelet, goal_lanelet)
                heapq.heappush(
                    queue,
                    (next_estimate, next_cost, search_counter, next_path, next_visited),
                )
                search_counter += 1

        return None, (
            f'Exhausted {search_label} alternative search after {expansions} expansions and '
            f'{candidate_count} candidate routes (threshold {min_turn_radius_threshold:.2f} m)'
        )

    def build_path_from_lanelets(self, lanelets, start_point_abs=None, goal_point_abs=None):
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'

        path_points_abs = self.build_path_points_abs(
            lanelets,
            start_point_abs=start_point_abs,
            goal_point_abs=goal_point_abs,
        )

        path_points = []
        for x_abs, y_abs in path_points_abs:
            local_x, local_y = self._to_display_xy(x_abs, y_abs)
            self._append_unique_xy(path_points, local_x, local_y)

        sampled_points = self._downsample_path_points(path_points)
        if len(sampled_points) < 2 and len(path_points) >= 2:
            sampled_points = [path_points[0], path_points[-1]]

        for x, y in sampled_points:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)

        return path_msg

    def build_path_points_abs(self, lanelets, start_point_abs=None, goal_point_abs=None):
        path_points_abs = []

        for idx, ll in enumerate(lanelets):
            centerline = [(pt.x, pt.y) for pt in ll.centerline]

            if len(centerline) == 0:
                continue

            if len(lanelets) == 1 and start_point_abs is not None and goal_point_abs is not None:
                centerline = self._trim_polyline_between_points(
                    centerline,
                    start_point_abs,
                    goal_point_abs,
                )
            elif idx == 0 and start_point_abs is not None:
                centerline = self._trim_polyline_from_point(centerline, start_point_abs)
            elif idx == len(lanelets) - 1 and goal_point_abs is not None:
                centerline = self._trim_polyline_to_point(centerline, goal_point_abs)

            for x_abs, y_abs in centerline:
                self._append_unique_xy(path_points_abs, x_abs, y_abs)

        return path_points_abs

    def publish_empty_path(self):
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'
        self.path_pub.publish(path_msg)

    def publish_map_markers(self):
        marker_array = MarkerArray()

        delete_marker = Marker()
        delete_marker.header.frame_id = 'map'
        delete_marker.header.stamp = self.get_clock().now().to_msg()
        delete_marker.ns = 'lanelet_map'
        delete_marker.id = 0
        delete_marker.action = Marker.DELETEALL
        marker_array.markers.append(delete_marker)

        boundary_marker = Marker()
        boundary_marker.header.frame_id = 'map'
        boundary_marker.header.stamp = self.get_clock().now().to_msg()
        boundary_marker.ns = 'lanelet_map'
        boundary_marker.id = 1
        boundary_marker.type = Marker.LINE_LIST
        boundary_marker.action = Marker.ADD
        boundary_marker.pose.orientation.w = 1.0
        boundary_marker.scale.x = 0.12
        boundary_marker.color = ColorRGBA(r=0.92, g=0.92, b=0.92, a=1.0)

        direction_marker = Marker()
        direction_marker.header.frame_id = 'map'
        direction_marker.header.stamp = self.get_clock().now().to_msg()
        direction_marker.ns = 'lanelet_map'
        direction_marker.id = 2
        direction_marker.type = Marker.LINE_LIST
        direction_marker.action = Marker.ADD
        direction_marker.pose.orientation.w = 1.0
        direction_marker.scale.x = 0.08
        direction_marker.color = ColorRGBA(r=0.38, g=0.56, b=0.74, a=0.70)

        for ll in self.lanelet_map.laneletLayer:
            self._append_linestring_segments(boundary_marker, ll.leftBound)
            self._append_linestring_segments(boundary_marker, ll.rightBound)
            self._append_lane_direction_chevron(direction_marker, ll)

        marker_array.markers.append(boundary_marker)
        marker_array.markers.append(direction_marker)
        self.map_marker_pub.publish(marker_array)
        self.get_logger().info(
            'Published lanelet_map_markers with '
            f'{len(boundary_marker.points) // 2} boundary segments and '
            f'{len(direction_marker.points) // 4} direction chevrons'
        )
    def publish_start_goal_markers(self):
        marker_array = MarkerArray()

        # 刪除舊 marker
        delete_marker = Marker()
        delete_marker.header.frame_id = 'map'
        delete_marker.header.stamp = self.get_clock().now().to_msg()
        delete_marker.ns = 'start_goal'
        delete_marker.id = 0
        delete_marker.action = Marker.DELETEALL
        marker_array.markers.append(delete_marker)

        marker_id = 1

        # Start marker
        if self.latest_map_point_local is not None:
            start_marker = Marker()
            start_marker.header.frame_id = 'map'
            start_marker.header.stamp = self.get_clock().now().to_msg()
            start_marker.ns = 'start_goal'
            start_marker.id = marker_id
            start_marker.type = Marker.SPHERE
            start_marker.action = Marker.ADD
            start_marker.pose.position.x = self.latest_map_point_local.x
            start_marker.pose.position.y = self.latest_map_point_local.y
            start_marker.pose.position.z = 0.5
            start_marker.pose.orientation.w = 1.0
            start_marker.scale.x = 1.2
            start_marker.scale.y = 1.2
            start_marker.scale.z = 1.2
            start_marker.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
            marker_array.markers.append(start_marker)
            marker_id += 1

        # Goal marker
        if self.latest_goal_point_local is not None:
            goal_marker = Marker()
            goal_marker.header.frame_id = 'map'
            goal_marker.header.stamp = self.get_clock().now().to_msg()
            goal_marker.ns = 'start_goal'
            goal_marker.id = marker_id
            goal_marker.type = Marker.SPHERE
            goal_marker.action = Marker.ADD
            goal_marker.pose.position.x = self.latest_goal_point_local.x
            goal_marker.pose.position.y = self.latest_goal_point_local.y
            goal_marker.pose.position.z = 0.5
            goal_marker.pose.orientation.w = 1.0
            goal_marker.scale.x = 1.2
            goal_marker.scale.y = 1.2
            goal_marker.scale.z = 1.2
            goal_marker.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)
            marker_array.markers.append(goal_marker)

        self.start_goal_marker_pub.publish(marker_array)

    def publish_route_markers(self, path_msg):
        marker_array = MarkerArray()

        # 清掉舊 route marker
        delete_marker = Marker()
        delete_marker.header.frame_id = 'map'
        delete_marker.header.stamp = self.get_clock().now().to_msg()
        delete_marker.ns = 'route'
        delete_marker.id = 0
        delete_marker.action = Marker.DELETEALL
        marker_array.markers.append(delete_marker)

        # 路線折線
        line_marker = Marker()
        line_marker.header.frame_id = 'map'
        line_marker.header.stamp = self.get_clock().now().to_msg()
        line_marker.ns = 'lanelet_route_path'
        line_marker.id = 1
        line_marker.type = Marker.LINE_STRIP
        line_marker.action = Marker.ADD
        line_marker.pose.orientation.w = 1.0
        line_marker.scale.x = 0.4
        line_marker.color = ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0)

        for pose in path_msg.poses:
            p = Point()
            p.x = pose.pose.position.x
            p.y = pose.pose.position.y
            p.z = 0.2
            line_marker.points.append(p)

        marker_array.markers.append(line_marker)

        # 路線點
        point_marker = Marker()
        point_marker.header.frame_id = 'map'
        point_marker.header.stamp = self.get_clock().now().to_msg()
        point_marker.ns = 'lanelet_route_nodes'
        point_marker.id = 2
        point_marker.type = Marker.SPHERE_LIST
        point_marker.action = Marker.ADD
        point_marker.pose.orientation.w = 1.0
        point_marker.scale.x = 0.6
        point_marker.scale.y = 0.6
        point_marker.scale.z = 0.6
        point_marker.color = ColorRGBA(r=0.0, g=0.5, b=1.0, a=1.0)

        for pose in path_msg.poses:
            p = Point()
            p.x = pose.pose.position.x
            p.y = pose.pose.position.y
            p.z = 0.2
            point_marker.points.append(p)

        marker_array.markers.append(point_marker)

        self.route_marker_pub.publish(marker_array)

    def clear_route_markers(self):
        marker_array = MarkerArray()

        delete_marker = Marker()
        delete_marker.header.frame_id = 'map'
        delete_marker.header.stamp = self.get_clock().now().to_msg()
        delete_marker.ns = 'route'
        delete_marker.id = 0
        delete_marker.action = Marker.DELETEALL

        marker_array.markers.append(delete_marker)
        self.route_marker_pub.publish(marker_array)

    def _initialize_display_offset_from_map(self):
        min_x = None
        min_y = None
        max_x = None
        max_y = None

        for ll in self.lanelet_map.laneletLayer:
            for pt in ll.centerline:
                local_x, local_y = self._to_local_xy(pt.x, pt.y)
                min_x = local_x if min_x is None else min(min_x, local_x)
                min_y = local_y if min_y is None else min(min_y, local_y)
                max_x = local_x if max_x is None else max(max_x, local_x)
                max_y = local_y if max_y is None else max(max_y, local_y)

        if min_x is None or min_y is None or max_x is None or max_y is None:
            self.get_logger().warn('Lanelet map center could not be computed; using zero display offset')
            return

        self.display_offset_x = 0.5 * (min_x + max_x)
        self.display_offset_y = 0.5 * (min_y + max_y)
        self.get_logger().info(
            'Centered lanelet map in RViz display frame: '
            f'offset_x={self.display_offset_x:.3f}, '
            f'offset_y={self.display_offset_y:.3f}'
        )

    def _downsample_path_points(self, path_points):
        if len(path_points) <= 2 or self.path_downsample_stride <= 1:
            return path_points

        sampled_points = [path_points[0]]

        for idx in range(self.path_downsample_stride, len(path_points) - 1, self.path_downsample_stride):
            sampled_points.append(path_points[idx])

        last_point = path_points[-1]
        if sampled_points[-1] != last_point:
            sampled_points.append(last_point)

        return sampled_points

    def _append_unique_xy(self, points, x, y):
        if points:
            last_x, last_y = points[-1]
            if abs(last_x - x) < 1e-6 and abs(last_y - y) < 1e-6:
                return
        points.append((x, y))

    def _lanelet_length(self, lanelet_obj):
        lanelet_id = lanelet_obj.id
        if lanelet_id in self._lanelet_length_cache:
            return self._lanelet_length_cache[lanelet_id]

        pts = [(pt.x, pt.y) for pt in lanelet_obj.centerline]
        length = 0.0
        for idx in range(len(pts) - 1):
            dx = pts[idx + 1][0] - pts[idx][0]
            dy = pts[idx + 1][1] - pts[idx][1]
            length += math.hypot(dx, dy)

        self._lanelet_length_cache[lanelet_id] = length
        return length

    def _lanelet_center_xy(self, lanelet_obj):
        lanelet_id = lanelet_obj.id
        if lanelet_id in self._lanelet_center_cache:
            return self._lanelet_center_cache[lanelet_id]

        pts = [(pt.x, pt.y) for pt in lanelet_obj.centerline]
        if not pts:
            center = (0.0, 0.0)
        else:
            center = pts[len(pts) // 2]

        self._lanelet_center_cache[lanelet_id] = center
        return center

    def _heuristic_lanelet_cost(self, lanelet_obj, goal_lanelet):
        cx, cy = self._lanelet_center_xy(lanelet_obj)
        gx, gy = self._lanelet_center_xy(goal_lanelet)
        return math.hypot(gx - cx, gy - cy)

    def is_lanelet_path_feasible(self, lanelets, min_turn_radius_threshold=None):
        path_points_abs = self.build_path_points_abs(
            lanelets,
            start_point_abs=self.latest_start_point_abs,
            goal_point_abs=self.latest_goal_point_abs,
        )
        return self.evaluate_path_feasibility(path_points_abs, min_turn_radius_threshold)

    def evaluate_path_feasibility(self, path_points_abs, min_turn_radius_threshold=None):
        if min_turn_radius_threshold is None:
            min_turn_radius_threshold = self.planning_min_turn_radius_m

        min_radius = float('inf')
        step = self.curvature_check_point_step

        if len(path_points_abs) < 3 or len(path_points_abs) < (2 * step + 1):
            return True, min_radius

        for idx in range(step, len(path_points_abs) - step):
            p1 = path_points_abs[idx - step]
            p2 = path_points_abs[idx]
            p3 = path_points_abs[idx + step]
            radius = self._circumradius(p1, p2, p3)
            if radius is None:
                continue
            min_radius = min(min_radius, radius)

        if math.isinf(min_radius):
            return True, min_radius

        return min_radius >= min_turn_radius_threshold, min_radius

    def _circumradius(self, p1, p2, p3):
        a = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
        b = math.hypot(p3[0] - p2[0], p3[1] - p2[1])
        c = math.hypot(p3[0] - p1[0], p3[1] - p1[1])

        if a < 1e-3 or b < 1e-3 or c < 1e-3:
            return None

        area_twice = abs(
            (p2[0] - p1[0]) * (p3[1] - p1[1]) -
            (p2[1] - p1[1]) * (p3[0] - p1[0])
        )
        if area_twice < 1e-6:
            return float('inf')

        area = 0.5 * area_twice
        return (a * b * c) / (4.0 * area)

    def _format_radius(self, radius):
        if math.isinf(radius):
            return 'inf'
        return f'{radius:.2f} m'

    def _append_linestring_segments(self, marker, linestring):
        pts = list(linestring)
        for idx in range(len(pts) - 1):
            p1 = Point()
            p1.x, p1.y = self._to_display_xy(pts[idx].x, pts[idx].y)
            p1.z = 0.0

            p2 = Point()
            p2.x, p2.y = self._to_display_xy(pts[idx + 1].x, pts[idx + 1].y)
            p2.z = 0.0

            marker.points.append(p1)
            marker.points.append(p2)

    def _append_lane_direction_chevron(self, marker, lanelet_obj):
        centerline = list(lanelet_obj.centerline)
        if len(centerline) < 2:
            return

        segment_index = max(0, (len(centerline) - 1) // 2)
        start_pt = centerline[segment_index]
        end_pt = centerline[segment_index + 1]
        x1, y1 = self._to_display_xy(start_pt.x, start_pt.y)
        x2, y2 = self._to_display_xy(end_pt.x, end_pt.y)
        dx = x2 - x1
        dy = y2 - y1
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-3:
            return

        tx = dx / seg_len
        ty = dy / seg_len
        nx = -ty
        ny = tx

        cx = 0.5 * (x1 + x2)
        cy = 0.5 * (y1 + y2)

        chevron_length = min(1.1, max(0.55, 0.45 * seg_len))
        chevron_width = 0.35 * chevron_length

        apex = Point()
        apex.x = cx + 0.5 * chevron_length * tx
        apex.y = cy + 0.5 * chevron_length * ty
        apex.z = 0.05

        left_tail = Point()
        left_tail.x = cx - 0.5 * chevron_length * tx + 0.5 * chevron_width * nx
        left_tail.y = cy - 0.5 * chevron_length * ty + 0.5 * chevron_width * ny
        left_tail.z = 0.05

        right_tail = Point()
        right_tail.x = cx - 0.5 * chevron_length * tx - 0.5 * chevron_width * nx
        right_tail.y = cy - 0.5 * chevron_length * ty - 0.5 * chevron_width * ny
        right_tail.z = 0.05

        marker.points.append(left_tail)
        marker.points.append(apex)
        marker.points.append(right_tail)
        marker.points.append(apex)

    def _project_point_to_polyline(self, polyline, query_point_abs):
        if len(polyline) == 1:
            return {
                'seg_index': 0,
                'point': polyline[0],
                'arc_length': 0.0,
            }

        qx = query_point_abs.x
        qy = query_point_abs.y

        best = None
        cumulative_length = 0.0

        for idx in range(len(polyline) - 1):
            x1, y1 = polyline[idx]
            x2, y2 = polyline[idx + 1]
            dx = x2 - x1
            dy = y2 - y1
            seg_len_sq = dx * dx + dy * dy
            seg_len = math.sqrt(seg_len_sq)

            if seg_len_sq <= 1e-12:
                proj_x, proj_y = x1, y1
                t = 0.0
                arc_length = cumulative_length
            else:
                t = ((qx - x1) * dx + (qy - y1) * dy) / seg_len_sq
                t = max(0.0, min(1.0, t))
                proj_x = x1 + t * dx
                proj_y = y1 + t * dy
                arc_length = cumulative_length + t * seg_len

            dist_sq = (qx - proj_x) ** 2 + (qy - proj_y) ** 2

            if best is None or dist_sq < best['dist_sq']:
                best = {
                    'seg_index': idx,
                    'point': (proj_x, proj_y),
                    'arc_length': arc_length,
                    'dist_sq': dist_sq,
                }

            cumulative_length += seg_len

        return best

    def _trim_polyline_from_point(self, polyline, query_point_abs):
        projection = self._project_point_to_polyline(polyline, query_point_abs)
        trimmed = []
        self._append_unique_xy(trimmed, *projection['point'])
        for point in polyline[projection['seg_index'] + 1:]:
            self._append_unique_xy(trimmed, *point)
        return trimmed

    def _trim_polyline_to_point(self, polyline, query_point_abs):
        projection = self._project_point_to_polyline(polyline, query_point_abs)
        trimmed = []
        for point in polyline[:projection['seg_index'] + 1]:
            self._append_unique_xy(trimmed, *point)
        self._append_unique_xy(trimmed, *projection['point'])
        return trimmed

    def _trim_polyline_between_points(self, polyline, start_point_abs, goal_point_abs):
        start_projection = self._project_point_to_polyline(polyline, start_point_abs)
        goal_projection = self._project_point_to_polyline(polyline, goal_point_abs)

        if goal_projection['arc_length'] < start_projection['arc_length']:
            self.get_logger().warn(
                'Goal projects behind start on the same lanelet; using direct clipped segment'
            )
            return [start_projection['point'], goal_projection['point']]

        trimmed = []
        self._append_unique_xy(trimmed, *start_projection['point'])

        for point in polyline[start_projection['seg_index'] + 1:goal_projection['seg_index'] + 1]:
            self._append_unique_xy(trimmed, *point)

        self._append_unique_xy(trimmed, *goal_projection['point'])
        return trimmed

    def _nearest_lanelet_point_local(self, lanelet_obj, query_point_abs):
        nearest_pt = None
        nearest_dist_sq = None

        for pt in lanelet_obj.centerline:
            dx = pt.x - query_point_abs.x
            dy = pt.y - query_point_abs.y
            dist_sq = dx * dx + dy * dy

            if nearest_dist_sq is None or dist_sq < nearest_dist_sq:
                nearest_dist_sq = dist_sq
                nearest_pt = pt

        local_x, local_y = self._to_local_xy(nearest_pt.x, nearest_pt.y)
        return lanelet2.core.BasicPoint2d(local_x, local_y)

    def _to_lanelet_xy(self, local_x, local_y):
        return local_x + self.map_origin_x, local_y + self.map_origin_y

    def _display_to_lanelet_xy(self, display_x, display_y):
        local_x = display_x + self.display_offset_x
        local_y = display_y + self.display_offset_y
        return self._to_lanelet_xy(local_x, local_y)

    def _to_display_xy(self, lanelet_x, lanelet_y):
        local_x, local_y = self._to_local_xy(lanelet_x, lanelet_y)
        return local_x - self.display_offset_x, local_y - self.display_offset_y

    def _to_local_xy(self, lanelet_x, lanelet_y):
        return lanelet_x - self.map_origin_x, lanelet_y - self.map_origin_y

    # ------------------------------------------------------------------ #
    #  3-phase navigation helpers                                          #
    # ------------------------------------------------------------------ #

    def _heading_from_quaternion(self, q):
        """Extract yaw (radians) from a ROS quaternion message."""
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _segment_heading(self, x1, y1, x2, y2):
        """Heading angle (radians) of the vector from (x1,y1) to (x2,y2)."""
        dx, dy = x2 - x1, y2 - y1
        if math.hypot(dx, dy) < 1e-6:
            return self.vehicle_heading_rad
        return math.atan2(dy, dx)

    def _cubic_bezier_abs(self, p0, h0, p3, h3, n_pts):
        """Cubic Bezier from p0 (tangent heading h0) to p3 (tangent heading h3).
        Returns n_pts+1 abs-coord (x, y) tuples including both endpoints.
        Tangent length is scaled to 45 % of the chord distance.
        """
        dx = p3[0] - p0[0]
        dy = p3[1] - p0[1]
        dist = math.hypot(dx, dy)
        if dist < 0.1:
            return [p0, p3]
        tangent_scale = dist * 0.70
        c1 = (p0[0] + tangent_scale * math.cos(h0),
              p0[1] + tangent_scale * math.sin(h0))
        c2 = (p3[0] - tangent_scale * math.cos(h3),
              p3[1] - tangent_scale * math.sin(h3))
        pts = []
        for i in range(n_pts + 1):
            t = i / n_pts
            mt = 1.0 - t
            x = mt**3*p0[0] + 3*mt**2*t*c1[0] + 3*mt*t**2*c2[0] + t**3*p3[0]
            y = mt**3*p0[1] + 3*mt**2*t*c1[1] + 3*mt*t**2*c2[1] + t**3*p3[1]
            pts.append((x, y))
        return pts

    def _build_entry_leg_abs(self, vehicle_pos_abs, vehicle_heading_rad, lanelet_pts_abs):
        """Phase 1: bezier bridge from vehicle position to the first lanelet path point.
        Uses the vehicle's current heading as the departure tangent and the lanelet's
        entry segment direction as the arrival tangent.
        Returns abs-coord points *excluding* the last one (which equals lanelet_pts_abs[0])
        to avoid duplication when the three phases are concatenated.
        """
        if not lanelet_pts_abs:
            return []
        p0 = (vehicle_pos_abs.x, vehicle_pos_abs.y)
        p3 = lanelet_pts_abs[0]
        dist = math.hypot(p3[0] - p0[0], p3[1] - p0[1])
        if dist < 0.5:
            return []
        if len(lanelet_pts_abs) >= 2:
            entry_heading = self._segment_heading(*lanelet_pts_abs[0], *lanelet_pts_abs[1])
        else:
            entry_heading = vehicle_heading_rad
        pts = self._cubic_bezier_abs(p0, vehicle_heading_rad, p3, entry_heading,
                                     self.bridge_bezier_pts)
        return pts[:-1]

    def _build_exit_leg_abs(self, lanelet_pts_abs, goal_abs):
        """Phase 3: bezier bridge from the last lanelet path point to the actual goal.
        Uses the lanelet's exit segment direction as the departure tangent and the
        chord direction toward the goal as the arrival tangent.
        Returns abs-coord points *excluding* the first one (which equals lanelet_pts_abs[-1])
        to avoid duplication when the three phases are concatenated.
        """
        if not lanelet_pts_abs:
            return []
        p0 = lanelet_pts_abs[-1]
        p3 = (goal_abs.x, goal_abs.y)
        dist = math.hypot(p3[0] - p0[0], p3[1] - p0[1])
        if dist < 0.5:
            return []
        if len(lanelet_pts_abs) >= 2:
            exit_heading = self._segment_heading(*lanelet_pts_abs[-2], *lanelet_pts_abs[-1])
        else:
            exit_heading = math.atan2(p3[1] - p0[1], p3[0] - p0[0])
        goal_heading = math.atan2(p3[1] - p0[1], p3[0] - p0[0])
        pts = self._cubic_bezier_abs(p0, exit_heading, p3, goal_heading, self.bridge_bezier_pts)
        return pts[1:]

    def _build_offroad_path_msg(self, start_abs, heading_rad, goal_abs):
        """Off-road fallback: direct bezier path ignoring lanelets entirely.
        Used when the goal is beyond offroad_distance_threshold_m from any lanelet,
        or when lanelet routing fails completely.
        Returns (nav_msgs/Path, list of abs-coord points).
        """
        p0 = (start_abs.x, start_abs.y)
        p3 = (goal_abs.x, goal_abs.y)
        goal_heading = math.atan2(p3[1] - p0[1], p3[0] - p0[0])
        pts_abs = self._cubic_bezier_abs(p0, heading_rad, p3, goal_heading,
                                         self.bridge_bezier_pts)
        return self._abs_pts_to_path_msg(pts_abs), pts_abs

    def _abs_pts_to_path_msg(self, pts_abs):
        """Convert a list of (x_abs, y_abs) points into a nav_msgs/Path in display frame."""
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'
        for x_abs, y_abs in pts_abs:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x, pose.pose.position.y = self._to_display_xy(x_abs, y_abs)
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
        return path_msg

    def publish_route_markers_3phase(self, entry_pts_abs, lanelet_pts_abs, exit_pts_abs):
        """Publish route markers for all three phases with distinct colours:
        - Phase 1 entry leg  : orange  (ns='entry_leg')
        - Phase 2 lanelet    : yellow  (ns='lanelet_route_path' / 'lanelet_route_nodes')
        - Phase 3 exit leg   : purple  (ns='exit_leg')
        All published on the existing /navigation_waypoints topic so existing RViz
        configs continue to work without modification.
        """
        marker_array = MarkerArray()
        delete_marker = Marker()
        delete_marker.header.frame_id = 'map'
        delete_marker.header.stamp = self.get_clock().now().to_msg()
        delete_marker.ns = 'route'
        delete_marker.id = 0
        delete_marker.action = Marker.DELETEALL
        marker_array.markers.append(delete_marker)

        if lanelet_pts_abs:
            marker_array.markers.append(self._make_phase_line_marker(
                'lanelet_route_path', 1, lanelet_pts_abs,
                ColorRGBA(r=1.0, g=1.0, b=0.0, a=1.0)))
            marker_array.markers.append(self._make_phase_node_marker(
                'lanelet_route_nodes', 2, lanelet_pts_abs,
                ColorRGBA(r=0.0, g=0.5, b=1.0, a=1.0)))
        if entry_pts_abs:
            marker_array.markers.append(self._make_phase_line_marker(
                'entry_leg', 3, entry_pts_abs,
                ColorRGBA(r=1.0, g=0.55, b=0.0, a=1.0), line_width=0.35))
            marker_array.markers.append(self._make_phase_node_marker(
                'entry_leg_nodes', 5, entry_pts_abs,
                ColorRGBA(r=1.0, g=0.55, b=0.0, a=1.0)))
        if exit_pts_abs:
            marker_array.markers.append(self._make_phase_line_marker(
                'exit_leg', 4, exit_pts_abs,
                ColorRGBA(r=0.75, g=0.0, b=1.0, a=1.0), line_width=0.35))
            marker_array.markers.append(self._make_phase_node_marker(
                'exit_leg_nodes', 6, exit_pts_abs,
                ColorRGBA(r=0.75, g=0.0, b=1.0, a=1.0)))

        self.route_marker_pub.publish(marker_array)

    def _make_phase_line_marker(self, ns, marker_id, pts_abs, color, line_width=0.4):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = ns
        m.id = marker_id
        m.type = Marker.LINE_STRIP
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = line_width
        m.color = color
        for x_abs, y_abs in pts_abs:
            p = Point()
            p.x, p.y = self._to_display_xy(x_abs, y_abs)
            p.z = 0.25
            m.points.append(p)
        return m

    def _make_phase_node_marker(self, ns, marker_id, pts_abs, color):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = ns
        m.id = marker_id
        m.type = Marker.SPHERE_LIST
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.6
        m.scale.y = 0.6
        m.scale.z = 0.6
        m.color = color
        for x_abs, y_abs in pts_abs:
            p = Point()
            p.x, p.y = self._to_display_xy(x_abs, y_abs)
            p.z = 0.25
            m.points.append(p)
        return m


def main(args=None):
    rclpy.init(args=args)
    node = WaypointNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
