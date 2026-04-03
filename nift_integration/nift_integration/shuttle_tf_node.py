import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster

import lanelet2
from lanelet2.projection import UtmProjector


class ShuttleDynamicBroadcaster(Node):
    def __init__(self):
        super().__init__('shuttle_dynamic_broadcaster')
        self.tf_broadcaster = TransformBroadcaster(self)

        self.projector = None        # set on first GPS fix
        self.origin_utm_x = None
        self.origin_utm_y = None
        self.current_yaw_enu = 0.0  # Radians, East = 0

        # Offsets: GNSS relative to base_link (in meters)
        self.gnss_offset_x = 0.0        # tbd, 1.3
        self.gnss_offset_y = 0.0
        self.gnss_offset_z = 2.5

        # Subscribers
        self.sub_fix = self.create_subscription(NavSatFix, '/gnss/fix', self.gps_fix_callback, rclpy.qos.qos_profile_sensor_data)
        self.sub_heading = self.create_subscription(Float64, '/gnss/heading_deg', self.heading_callback, rclpy.qos.qos_profile_sensor_data)

    def heading_callback(self, msg: Float64):
        # Convert Compass (North=0, CW) to ROS ENU (East=0, CCW)
        self.current_yaw_enu = math.radians(90.0 - msg.data)

    def gps_fix_callback(self, msg: NavSatFix):
        # 1. First fix: initialise UTM projector and record origin
        if self.projector is None:
            origin = lanelet2.io.Origin(msg.latitude, msg.longitude)
            self.projector = UtmProjector(origin)
            ref = self.projector.forward(
                lanelet2.core.GPSPoint(msg.latitude, msg.longitude, 0.0)
            )
            self.origin_utm_x = ref.x
            self.origin_utm_y = ref.y
            self.get_logger().info(
                f'UTM projector initialised at '
                f'lat={msg.latitude:.8f}, lon={msg.longitude:.8f}'
            )
            return

        # 2. Project lat/lon → UTM, then subtract origin → local XY
        utm = self.projector.forward(
            lanelet2.core.GPSPoint(msg.latitude, msg.longitude, msg.altitude)
        )
        sensor_x_map = utm.x - self.origin_utm_x
        sensor_y_map = utm.y - self.origin_utm_y

        # 3. Rotate the static GNSS offset into the map frame
        cos_y = math.cos(self.current_yaw_enu)
        sin_y = math.sin(self.current_yaw_enu)
        rotated_offset_x = self.gnss_offset_x * cos_y - self.gnss_offset_y * sin_y
        rotated_offset_y = self.gnss_offset_x * sin_y + self.gnss_offset_y * cos_y

        # 4. Compute base_link position
        base_x_map = sensor_x_map - rotated_offset_x
        base_y_map = sensor_y_map - rotated_offset_y

        # 5. Publish TF
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = float(base_x_map)
        t.transform.translation.y = float(base_y_map)
        t.transform.translation.z = msg.altitude - self.gnss_offset_z
        t.transform.rotation.z = math.sin(self.current_yaw_enu / 2.0)
        t.transform.rotation.w = math.cos(self.current_yaw_enu / 2.0)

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