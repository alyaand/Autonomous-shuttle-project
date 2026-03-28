import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster
from std_msgs.msg import Float64

class ShuttleDynamicBroadcaster(Node):
    def __init__(self):
        super().__init__('shuttle_dynamic_broadcaster')
        self.tf_broadcaster = TransformBroadcaster(self)

        self.origin_lat = None
        self.origin_lon = None
        self.current_yaw_enu = 0.0  # Radians, East = 0

        # Offsets: GNSS relative to base_link (in meters)
        self.gnss_offset_x = -0.5 
        self.gnss_offset_y = 0.0
        self.gnss_offset_z = 2.5
        
        # Subscribers
        self.sub_fix = self.create_subscription(NavSatFix, '/gnss/fix', self.gps_fix_callback, rclpy.qos.qos_profile_sensor_data)
        self.sub_heading = self.create_subscription(Float64, '/gnss/heading_deg', self.heading_callback, rclpy.qos.qos_profile_sensor_data)

    def heading_callback(self, msg: Float64):
        # Convert Compass (North=0, CW) to ROS ENU (East=0, CCW)
        # yaw_enu = (90 - heading) * pi / 180
        self.current_yaw_enu = math.radians(90.0 - msg.data)

    def gps_fix_callback(self, msg: NavSatFix):
        if self.origin_lat is None:
            self.origin_lat = msg.latitude
            self.origin_lon = msg.longitude
            return
        
        # 1. Convert Earth coordinates to local X/Y (Unrotated Map frame)
        sensor_y_map = (msg.latitude - self.origin_lat) * 111111.0
        sensor_x_map = (msg.longitude - self.origin_lon) * 111111.0 * math.cos(math.radians(self.origin_lat))
        
        # 2. Rotate the static GNSS offset into the Map frame
        # Since base_link is rotated by self.current_yaw_enu, the offset vector 
        # from base_link to sensor must be rotated too.
        cos_y = math.cos(self.current_yaw_enu)
        sin_y = math.sin(self.current_yaw_enu)
        
        # Rotated offset = RotationMatrix * [offset_x, offset_y]
        rotated_offset_x = (self.gnss_offset_x * cos_y) - (self.gnss_offset_y * sin_y)
        rotated_offset_y = (self.gnss_offset_x * sin_y) + (self.gnss_offset_y * cos_y)

        # 3. Compute base_link position
        # base_link = sensor_position - rotated_offset
        base_x_map = sensor_x_map - rotated_offset_x
        base_y_map = sensor_y_map - rotated_offset_y

        # 4. Create Transform
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'map'        
        t.child_frame_id = 'base_link'   
        
        t.transform.translation.x = float(base_x_map)
        t.transform.translation.y = float(base_y_map)
        t.transform.translation.z = msg.altitude - self.gnss_offset_z

        # 5. Set Rotation (Quaternion for Z-axis rotation)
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