"""
File: shuttle_tf_node.py
Author: Kane Weng
Date: Feb 21, 2026

Description:
  The primary localization bridge for the NiFT shuttle. This node is responsible 
  for translating raw GNSS data (latitude, longitude, and compass heading) into 
  a local Cartesian coordinate system ('map' frame) and broadcasting the 
  dynamic transform to the vehicle's center ('base_link' frame).

  It uses Lanelet2's UTM projection to align incoming GPS coordinates with the 
  loaded map. Crucially, it mathematically corrects for the physical placement 
  of the GNSS antenna (which is mounted offset from the vehicle's true center) 
  using a rotation matrix, ensuring accurate vehicle bounding box placement 
  in RViz and the planner.

  Key Features:
  - UTM Map Projection: Anchors the dynamic coordinate frame to the static 
    Mcity Lanelet2 map origin to ensure the planner and real world align.
  - Antenna Offset Compensation: Dynamically rotates the static GNSS offset 
    (e.g., 1.3m forward of base_link) based on the vehicle's current yaw 
    to calculate the true base_link position.
  - GNSS Watchdog: Publishes hardware diagnostics and throws an error state 
    if a GPS fix is lost or goes stale for more than 2.0 seconds.

Usage:
  ros2 run nift_integration shuttle_tf_node
"""

import math
import os
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster

import lanelet2
from lanelet2.projection import UtmProjector
from ament_index_python.packages import get_package_share_directory

# --- DIAGNOSTICS IMPORTS ---
import diagnostic_updater
import diagnostic_msgs.msg

class ShuttleDynamicBroadcaster(Node):
    def __init__(self):
        super().__init__('shuttle_dynamic_broadcaster')
        self.tf_broadcaster = TransformBroadcaster(self)

        self.current_yaw_enu = 0.0  # Radians, East = 0

        # Offsets: GNSS relative to base_link (in meters)
        self.gnss_offset_x = 1.3        # front beacon is 1.3 meter away from the center (base_link)
        self.gnss_offset_y = 0.0

        # --- Same values as waypoint_node (hardcoded) ---
        map_origin_lat = 42.3005
        map_origin_lon = -83.6987
        map_file = os.path.join(
            get_package_share_directory('nift_waypoint'),
            'maps',
            'lanelet2_mcity.osm'
        )

        # --- UTM projector with fixed map_origin (same as waypoint_node) ---
        origin = lanelet2.io.Origin(map_origin_lat, map_origin_lon)
        self.projector = UtmProjector(origin)

        ref = self.projector.forward(
            lanelet2.core.GPSPoint(map_origin_lat, map_origin_lon, 0.0)
        )
        self.map_origin_x = ref.x
        self.map_origin_y = ref.y

        # --- display_offset from lanelet map center (same as waypoint_node) ---
        self.display_offset_x = 0.0
        self.display_offset_y = 0.0

        if map_file:
            try:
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
                    f'Could not load lanelet map ({ex}). display_offset=(0,0)'
                )
        else:
            self.get_logger().warn('map_file not set. display_offset=(0,0)')

        self.get_logger().info(
            f'Projector initialised at map_origin=({map_origin_lat}, {map_origin_lon})'
        )

        # Subscribers
        self.sub_fix = self.create_subscription(
            NavSatFix, '/gnss/fix', self.gps_fix_callback, rclpy.qos.qos_profile_sensor_data)
        self.sub_heading = self.create_subscription(
            Float64, '/gnss/heading_deg', self.heading_callback, rclpy.qos.qos_profile_sensor_data)
        
        # --- DIAGNOSTICS SETUP ---
        self.last_fix_time = None
        self.diag_updater = diagnostic_updater.Updater(self)
        self.diag_updater.setHardwareID("tf_broadcaster")
        self.diag_updater.add("Real-World TF Bridge", self._diagnostics_callback)

    def _diagnostics_callback(self, stat):
        if self.last_fix_time is None:
            stat.summary(diagnostic_msgs.msg.DiagnosticStatus.WARN, "Waiting for initial /gnss/fix...")
        else:
            time_diff = (self.get_clock().now() - self.last_fix_time).nanoseconds / 1e9
            if time_diff > 2.0:
                stat.summary(diagnostic_msgs.msg.DiagnosticStatus.ERROR, f"Hardware GNSS STALE (No fix for {time_diff:.1f}s)")
            else:
                stat.summary(diagnostic_msgs.msg.DiagnosticStatus.OK, "Publishing Map -> Base Link active")
        return stat
    
    def heading_callback(self, msg: Float64):
        # Convert Compass (North=0, CW) to ROS ENU (East=0, CCW)
        self.current_yaw_enu = math.radians(90.0 - msg.data)

    def gps_fix_callback(self, msg: NavSatFix):
        self.last_fix_time = self.get_clock().now() # Update diagnostics
        
        # 1. lat/lon → UTM → display coordinates (same as waypoint_node._to_display_xy)
        utm = self.projector.forward(
            lanelet2.core.GPSPoint(msg.latitude, msg.longitude, msg.altitude)
        )
        local_x = utm.x - self.map_origin_x
        local_y = utm.y - self.map_origin_y
        sensor_x = local_x - self.display_offset_x
        sensor_y = local_y - self.display_offset_y

        # 2. Rotate the static GNSS offset into the map frame
        cos_y = math.cos(self.current_yaw_enu)
        sin_y = math.sin(self.current_yaw_enu)
        rotated_offset_x = self.gnss_offset_x * cos_y - self.gnss_offset_y * sin_y
        rotated_offset_y = self.gnss_offset_x * sin_y + self.gnss_offset_y * cos_y

        # 3. Compute base_link position
        base_x = sensor_x - rotated_offset_x
        base_y = sensor_y - rotated_offset_y

        # 4. Publish TF
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = float(base_x)
        t.transform.translation.y = float(base_y)
        t.transform.translation.z = 0.0
        t.transform.rotation.z = math.sin(self.current_yaw_enu / 2.0)   # Quaternion here
        t.transform.rotation.w = math.cos(self.current_yaw_enu / 2.0)   # Quaternion here

        self.tf_broadcaster.sendTransform(t)


def main():
    rclpy.init()
    node = ShuttleDynamicBroadcaster()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == '__main__':
    main()
