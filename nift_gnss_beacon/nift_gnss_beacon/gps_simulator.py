import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import TwistStamped
from rclpy.qos import qos_profile_sensor_data
import math

# --- MATCHING PLANNER CONSTANTS ---
ORIGIN_LAT = 42.29892  
ORIGIN_LON = -83.69943 
EARTH_RADIUS = 6378137.0

class GPSSimulator(Node):
    def __init__(self):
        super().__init__('gps_simulator_node')
        
        # Publishers with Best Effort QoS to match your subscribers
        self.pub_fix = self.create_publisher(NavSatFix, '/gnss/fix', qos_profile_sensor_data)
        self.pub_vel = self.create_publisher(TwistStamped, '/gnss/vel', qos_profile_sensor_data)
        
        # Simulation Settings
        self.frequency = 10.0  # 10Hz for smoother testing
        self.timer = self.create_timer(1.0 / self.frequency, self.timer_callback)
        
        # Initial State (Starting in London for example)
        self.lat = ORIGIN_LAT
        self.lon = ORIGIN_LON
        self.speed_mps = 3.0  # 3 meters per second
        self.heading_rad = math.pi / 2 # Radians (0 is North, pi/2 is East)

        self.get_logger().info(f'M-City Simulator started at {ORIGIN_LAT}, {ORIGIN_LON}')
        self.get_logger().info(f'Moving at {self.speed_mps} m/s towards heading {math.degrees(self.heading_rad)}°')

    def timer_callback(self):
        now = self.get_clock().now().to_msg()
        dt = 1.0 / self.frequency

        # 1. Update Position (Dead Reckoning)
        # North-South change (delta Latitude)
        # Cosine because Heading 0 = North
        dy = self.speed_mps * math.cos(self.heading_rad) * dt
        # East-West change (delta Longitude)
        dx = self.speed_mps * math.sin(self.heading_rad) * dt

        # Convert meters back to Degrees for GPS simulation
        d_lat = dy / EARTH_RADIUS
        d_lon = dx / (EARTH_RADIUS * math.cos(math.radians(self.lat)))
        
        self.lat += math.degrees(d_lat)
        self.lon += math.degrees(d_lon)

        # 2. Publish NavSatFix
        fix_msg = NavSatFix()
        fix_msg.header.stamp = now
        fix_msg.header.frame_id = 'gps_link'
        fix_msg.status.status = 0 
        fix_msg.latitude = self.lat
        fix_msg.longitude = self.lon
        fix_msg.altitude = 0.0
        fix_msg.position_covariance_type = 2
        
        self.pub_fix.publish(fix_msg)

        # 3. Publish TwistStamped
        # Note: Your beacon_node.py puts the scalar speed into linear.x
        vel_msg = TwistStamped()
        vel_msg.header.stamp = now
        vel_msg.header.frame_id = 'gps_link'
        # The planner expects speed in linear.x to match your beacon_node logic
        vel_msg.twist.linear.x = self.speed_mps 
        
        self.pub_vel.publish(vel_msg)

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