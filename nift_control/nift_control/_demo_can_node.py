import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import time
from geometry_msgs.msg import TwistStamped
from can_msgs.msg import Frame

STEERING_FACTOR = 100
STEERING_OFFSET = 1500

def create_vehicle_cmd(speed=0.0, steering=0.0, state=""):
    """
    Helper to quickly generate a TwistStamped message.
    Set state='estop' for estop
    """
    msg = TwistStamped()
    msg.header.frame_id = state 
    msg.twist.linear.x = speed
    msg.twist.angular.z = steering

    return msg

def compute_steering(low_byte, high_byte):
    """
    Generate the steering angle from the data byte using Motorola (Big Endian) bit-swapping logic.
    """
    value = (high_byte << 8) | low_byte
    steering_angle = (value - STEERING_OFFSET) / STEERING_FACTOR
    return steering_angle

class ControlTestPublisher(Node):
    def __init__(self):
        super().__init__('control_test_publisher')

        self.control_pub = self.create_publisher(TwistStamped, '/control', 10)
        self.vel_pub = self.create_publisher(TwistStamped, '/gnss/vel', qos_profile_sensor_data)
        self.subscriber = self.create_subscription(Frame, 'to_can_bus', self.frame_callback, 10)
        
        #===================================================================================#
        # DEFINE THE TEST SEQUENCE HERE !!!: (speed, steering, duration_seconds)
        self.mission = [
            (2.0, 0.0, 3.0),   # Slow crawl forward
            (0.0, 0.0, 2.5),   # Stop & Wait
            (1.0, -5.0, 4.0),  # Faster with slight left turn
            (0.0, 0.0, 2.5),   # Stop & Wait
            (-2.0, 0.0, 2.5),  # Go backward
            (0.0, 0.0, 2.5)    # Final Stop
        ]
        #===================================================================================#
        self.sim_speed = 0.0
        self.last_sim_time = self.get_clock().now()

    def run_mission(self):
        # Wait for the node to fully initialize
        import time
        time.sleep(1)
        
        for speed, steering, duration in self.mission:
            msg = create_vehicle_cmd(speed, steering, "MISSION")
            self.control_pub.publish(msg)
            self.get_logger().info(f"Published: Speed={speed}, Steer={steering} for {duration}s")
            # Pause the loop to simulate the duration
            time.sleep(duration)

        self.get_logger().info("Mission Complete.")

    def frame_callback(self, msg: Frame):
        """
        ACTS AS THE VEHICLE PHYSICS SIMULATOR
        """
        # 1. Decode the CAN Frame
        # Based on your CanNode: [gear, brake, pedal, low_steer, high_steer]
        gear = msg.data[0]
        brake = msg.data[1]
        throttle = msg.data[2]
        steer = compute_steering(msg.data[3], msg.data[4])

        # 2. Simple Physics Model (Simulate acceleration/deceleration)
        now = self.get_clock().now()
        dt = (now - self.last_sim_time).nanoseconds / 1e9
        self.last_sim_time = now

        # Constants for "fake" physics
        accel_constant = 0.02  # How fast throttle affects speed
        friction = 0.01        # Natural slowdown
        brake_constant = 0.05  # How fast brakes affect speed

        if gear == 1: # Forward
            self.sim_speed += (throttle * accel_constant * dt)
        
        self.sim_speed -= (brake * brake_constant * dt)
        self.sim_speed -= (self.sim_speed * friction) # drag
        
        if self.sim_speed < 0: self.sim_speed = 0.0

        # 3. Publish back to GNSS/VEL so the PID loop in CanNode sees it
        vel_msg = TwistStamped()
        vel_msg.header.stamp = now.to_msg()
        vel_msg.twist.linear.x = self.sim_speed
        self.vel_pub.publish(vel_msg)

        self.get_logger().info(
            f"IN: Thr={throttle} Brk={brake} | OUT: SimSpeed={self.sim_speed:.2f} m/s Steer={steer}", 
            throttle_duration_sec=0.5
        )



def main(args=None):
    rclpy.init(args=args)
    node = ControlTestPublisher()
    try:
        node.run_mission()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()