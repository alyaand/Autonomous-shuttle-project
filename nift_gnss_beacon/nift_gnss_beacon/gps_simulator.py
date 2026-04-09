#!/usr/bin/env python3
"""
gps_simulator.py

Simulates GNSS output (gnss/fix, gnss/vel, gnss/heading_deg) by deriving
vehicle position from the TF tree (base_link in map frame) and converting to
lat/lon using the same lanelet2 coordinate system as waypoint_node.

This ensures the simulated GPS position is always consistent with the vehicle
model shown in RViz, including after "2D Pose Estimate" teleportation.

Parameters (match waypoint_node's parameters exactly):
  map_origin_lat  : latitude of the lanelet map origin  (default 42.3005)
  map_origin_lon  : longitude of the lanelet map origin (default -83.6987)
  map_file        : path to the .osm lanelet2 map file  (strongly recommended)
  odom_topic      : odometry topic for speed/timing     (default /ackermann_like_controller/odom)
  publish_rate_hz : GPS output rate in Hz               (default 10.0)
"""
import math

import rclpy
import rclpy.duration
import rclpy.time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener

import lanelet2
from lanelet2.projection import UtmProjector

from sensor_msgs.msg import NavSatFix, NavSatStatus
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64

import diagnostic_updater
import diagnostic_msgs.msg


class GPSSimulator(Node):
    def __init__(self):
        super().__init__('gps_simulator_node')

        # --- Parameters (match waypoint_node exactly) ---
        self.declare_parameter('map_origin_lat', 42.3005)
        self.declare_parameter('map_origin_lon', -83.6987)
        self.declare_parameter('map_file', '')
        self.declare_parameter('odom_topic', '/ackermann_like_controller/odom')
        self.declare_parameter('publish_rate_hz', 10.0)

        self.map_origin_lat = float(self.get_parameter('map_origin_lat').value)
        self.map_origin_lon = float(self.get_parameter('map_origin_lon').value)
        map_file = str(self.get_parameter('map_file').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)

        # --- Lanelet2 projector (same as waypoint_node) ---
        origin = lanelet2.io.Origin(self.map_origin_lat, self.map_origin_lon)
        self.projector = UtmProjector(origin)

        # Compute map origin in UTM
        ref_pt = self.projector.forward(
            lanelet2.core.GPSPoint(self.map_origin_lat, self.map_origin_lon, 0.0)
        )
        self.map_origin_x = ref_pt.x
        self.map_origin_y = ref_pt.y

        # Compute display_offset from lanelet map center (exactly as waypoint_node does)
        self.display_offset_x = 0.0
        self.display_offset_y = 0.0

        if map_file:
            try:
                traffic_rules = lanelet2.traffic_rules.create(
                    lanelet2.traffic_rules.Locations.Germany,
                    lanelet2.traffic_rules.Participants.Vehicle,
                )
                lanelet_map = lanelet2.io.load(map_file, self.projector)
                min_x = min_y = max_x = max_y = None
                for ll in lanelet_map.laneletLayer:
                    for pt in ll.centerline:
                        lx = pt.x - self.map_origin_x
                        ly = pt.y - self.map_origin_y
                        min_x = lx if min_x is None else min(min_x, lx)
                        min_y = ly if min_y is None else min(min_y, ly)
                        max_x = lx if max_x is None else max(max_x, lx)
                        max_y = ly if max_y is None else max(max_y, ly)
                if min_x is not None:
                    self.display_offset_x = 0.5 * (min_x + max_x)
                    self.display_offset_y = 0.5 * (min_y + max_y)
                self.get_logger().info(
                    f'Lanelet map loaded. display_offset=('
                    f'{self.display_offset_x:.3f}, {self.display_offset_y:.3f})'
                )
            except Exception as ex:
                self.get_logger().warn(
                    f'Could not load lanelet map ({ex}). '
                    'display_offset=(0,0) — position accuracy may be reduced.'
                )
        else:
            self.get_logger().warn(
                'map_file not set. display_offset=(0,0). '
                'Provide map_file for accurate GPS simulation.'
            )

        # --- TF listener (to get vehicle position in map frame) ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Latest odom data (for speed only; position comes from TF)
        self.latest_speed_mps = 0.0

        # --- Publishers ---
        self.pub_fix = self.create_publisher(
            NavSatFix, '/gnss/fix', qos_profile_sensor_data)
        self.pub_vel = self.create_publisher(
            TwistStamped, '/gnss/vel', qos_profile_sensor_data)
        self.pub_heading = self.create_publisher(
            Float64, '/gnss/heading_deg', qos_profile_sensor_data)

        # --- Odom subscriber (speed only) ---
        self.sub_odom = self.create_subscription(
            Odometry,
            self.odom_topic,
            self._odom_callback,
            qos_profile_sensor_data,
        )

        # --- Timer: publish GPS at configured rate ---
        self.timer = self.create_timer(1.0 / publish_rate_hz, self._publish_gnss)

        self.get_logger().info(
            f'GPS Simulator started. origin=({self.map_origin_lat}, {self.map_origin_lon}), '
            f'rate={publish_rate_hz:.1f} Hz, odom_topic={self.odom_topic}'
        )

        # Setup the Diagnostic Updater
        self.diagnostic_updater = diagnostic_updater.Updater(self)
        self.diagnostic_updater.setHardwareID("gps_sim")
        
        # Add a "Task" (Give it the display name for your RViz Panel, and the function to call)
        self.diagnostic_updater.add("GPS Simulator", self._diagnostics_callback)

    def _diagnostics_callback(self, stat):
        # You can add logic here! For example, check if TF is failing.
        # For now, we will just report OK.
        stat.summary(diagnostic_msgs.msg.DiagnosticStatus.OK, "Simulating GPS")
        
        # You can even add custom data points that don't show up in the colored light, 
        # but are attached to the message
        stat.add("Simulated Speed (mps)", str(self.latest_speed_mps))
        return stat
    
    def _odom_callback(self, msg: Odometry):
        """Store speed from odom twist (position comes from TF, not raw odom)."""
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self.latest_speed_mps = math.hypot(vx, vy)

    def _publish_gnss(self):
        """Look up vehicle position via TF and publish synthetic GPS data."""
        # --- Get vehicle position in map frame via TF ---
        try:
            tf_stamped = self.tf_buffer.lookup_transform(
                'map',
                'base_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.05),
            )
        except Exception:
            # TF not ready yet (e.g. controllers still loading) — skip this cycle
            return

        map_x = tf_stamped.transform.translation.x  # display/map frame
        map_y = tf_stamped.transform.translation.y

        # --- Convert map (display) → lanelet abs (UTM) → lat/lon ---
        # display → local
        local_x = map_x + self.display_offset_x
        local_y = map_y + self.display_offset_y
        # local → lanelet abs (UTM)
        abs_x = local_x + self.map_origin_x
        abs_y = local_y + self.map_origin_y

        try:
            gps_pt = self.projector.reverse(
                lanelet2.core.BasicPoint3d(abs_x, abs_y, 0.0)
            )
        except Exception as ex:
            self.get_logger().warn(f'Projector reverse failed: {ex}')
            return

        now = self.get_clock().now().to_msg()

        # --- Publish gnss/fix ---
        fix = NavSatFix()
        fix.header.stamp = now
        fix.header.frame_id = 'gps_frame_1'
        fix.latitude = gps_pt.lat
        fix.longitude = gps_pt.lon
        fix.altitude = 0.0
        fix.status.status = NavSatStatus.STATUS_FIX
        fix.status.service = NavSatStatus.SERVICE_GPS
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self.pub_fix.publish(fix)

        # --- Publish /gnss/vel (speed from odom twist) ---
        vel = TwistStamped()
        vel.header.stamp = now
        vel.header.frame_id = 'gps_frame_1'
        vel.twist.linear.x = self.latest_speed_mps
        self.pub_vel.publish(vel)

        # --- Publish /gnss/heading_deg ---
        # TF quaternion → yaw (ROS: 0=East, CCW positive)
        q = tf_stamped.transform.rotation
        yaw_rad = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        # Convert ROS yaw to compass heading (0=North, CW positive)
        heading_deg = (90.0 - math.degrees(yaw_rad)) % 360.0
        hdg = Float64()
        hdg.data = heading_deg
        self.pub_heading.publish(hdg)

        # Updater broadcast at the end of main loop
        self.diagnostic_updater.update()


def main(args=None):
    rclpy.init(args=args)
    node = GPSSimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
