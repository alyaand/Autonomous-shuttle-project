import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import NavSatFix
from tf2_ros import TransformBroadcaster

# --- COORDINATE CONSTANTS ---
ORIGIN_LAT = 42.29892  # Latitude in degrees    (Grabbed from GMap, need to reset)
ORIGIN_LON = -83.69943 # Longitude in degrees
EARTH_RADIUS = 6378137.0 # WGS84 Radius in meters

class ShuttleDynamicBroadcaster(Node):
    def __init__(self):
        super().__init__('shuttle_dynamic_broadcaster')
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Subscribe to the GNSS topic
        self.sub_fix = self.create_subscription(NavSatFix, '/gnss/fix', self.gps_fix_callback,
                                                rclpy.qos.qos_profile_sensor_data)

    def gps_fix_callback(self, msg: NavSatFix):
        """
        Triggered every time a new GNSS fix arrives. Converts coordinates 
        and immediately publishes the new TF.
        """
        # Convert Earth coordinates to local X/Y in meters
        lat_rad, lon_rad = math.radians(msg.latitude), math.radians(msg.longitude)
        ref_lat_rad, ref_lon_rad = math.radians(ORIGIN_LAT), math.radians(ORIGIN_LON)
        x = (lon_rad - ref_lon_rad) * EARTH_RADIUS * math.cos(ref_lat_rad)
        y = (lat_rad - ref_lat_rad) * EARTH_RADIUS
        
        t = TransformStamped()
        
        # Keep the TF tree synchronized with the exact sensor timestamp
        t.header.stamp = msg.header.stamp
        t.header.frame_id = 'map'        
        t.child_frame_id = 'base_link'   
        
        # --- TRANSLATION ---
        t.transform.translation.x = float(x)
        t.transform.translation.y = float(y)
        t.transform.translation.z = float(msg.altitude) if not math.isnan(msg.altitude) else 0.0  

        # --- ROTATION ---
        # Assuming yaw is 0.0 for now.
        # TODO: figure out how to deal with this
        yaw = 0.0 
        
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(yaw / 2.0)
        t.transform.rotation.w = math.cos(yaw / 2.0)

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