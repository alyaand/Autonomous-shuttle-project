import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import TwistStamped
from rclpy.qos import qos_profile_sensor_data
import math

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
        self.lat = 51.5074
        self.lon = 0.1278
        self.speed_mps = 5.0  # 5 meters per second
        self.heading_rad = 0.0 # Radians (0 is North, pi/2 is East)
        
        # Constants for coordinate math
        self.EARTH_RADIUS = 6378137.0 

        self.get_logger().info(f'Moving GPS Simulator started at {self.speed_mps} m/s...')

    def timer_callback(self):
        now = self.get_clock().now().to_msg()
        dt = 1.0 / self.frequency

        # 1. Update Position (Simple Dead Reckoning)
        # Convert meters to change in lat/lon
        d_lat = (self.speed_mps * math.cos(self.heading_rad) * dt) / self.EARTH_RADIUS
        d_lon = (self.speed_mps * math.sin(self.heading_rad) * dt) / (self.EARTH_RADIUS * math.cos(math.radians(self.lat)))
        
        self.lat += math.degrees(d_lat)
        self.lon += math.degrees(d_lon)

        # 2. Publish NavSatFix
        fix_msg = NavSatFix()
        fix_msg.header.stamp = now
        fix_msg.header.frame_id = 'gps_link'
        fix_msg.status.status = 0 # Fix acquired
        fix_msg.status.service = 1
        fix_msg.latitude = self.lat
        fix_msg.longitude = self.lon
        fix_msg.altitude = 0.0
        # Accuracy indicators (can be modified if your node checks covariance)
        fix_msg.position_covariance = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        fix_msg.position_covariance_type = 2
        
        self.pub_fix.publish(fix_msg)

        # 3. Publish TwistStamped
        vel_msg = TwistStamped()
        vel_msg.header.stamp = now
        vel_msg.header.frame_id = 'gps_link'
        vel_msg.twist.linear.x = self.speed_mps * math.cos(self.heading_rad)
        vel_msg.twist.linear.y = self.speed_mps * math.sin(self.heading_rad)
        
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