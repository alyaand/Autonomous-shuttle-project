import rclpy
from rclpy.node import Node
import time
from geometry_msgs.msg import TwistStamped

def create_vehicle_cmd(speed=0.0, steering=0.0, state=""):
    """
    Helper to quickly generate a VehicleControl message.
    Set state='estop' for estop
    """
    msg = TwistStamped()
    msg.header.frame_id = state 
    msg.twist.linear.x = speed
    msg.twist.angular.z = steering

    return msg

class ControlTestPublisher(Node):
    def __init__(self):
        super().__init__('control_test_publisher')

        self.publisher_ = self.create_publisher(TwistStamped, '/control', 10)
        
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

    def run_mission(self):
        self.get_logger().info("Starting Test Mission...")
        
        for speed, steering, duration in self.mission:
            msg = create_vehicle_cmd(speed, steering, "MISSION")
            self.publisher_.publish(msg)
            self.get_logger().info(f"Published: Speed={speed}, Steer={steering} for {duration}s")
            # Pause the loop to simulate the duration
            time.sleep(duration)

        self.get_logger().info("Mission Complete.")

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