import rclpy
from rclpy.node import Node
import time
from my_vehicle_msgs.msg import VehicleControl  # Your custom message

def create_vehicle_cmd(gear=0, brake=0, pedal=0, steering=0, state=""):
    """
    Helper to quickly generate a VehicleControl message.
    """
    msg = VehicleControl()
    msg.header.frame_id = state 
    msg.gear = gear
    msg.brake_raw = brake
    msg.pedal_raw = pedal
    msg.steering_deg = steering
    return msg

class ControlTestPublisher(Node):
    def __init__(self):
        super().__init__('control_test_publisher')

        self.publisher_ = self.create_publisher(VehicleControl, 'control', 10)
        
        #===================================================================================#
        # DEFINE THE TEST SEQUENCE HERE !!!: (gear, brake, pedal, steering, duration_seconds)
        self.mission = [
            (VehicleControl.GEAR_FORWARD, 0, 50, 0, 2.0),   # Slow crawl forward
            (VehicleControl.GEAR_NEUTRAL, 255, 0, 0, 1.5),  # Stop & Wait
            (VehicleControl.GEAR_FORWARD, 0, 100, -5, 2.0), # Faster with slight left turn
            (VehicleControl.GEAR_NEUTRAL, 255, 0, 0, 1.0),  # Final Stop
        ]
        #===================================================================================#

    def run_mission(self):
        self.get_logger().info("Starting Test Mission...")
        
        for gear, brake, pedal, steering, duration in self.mission:
            msg = create_vehicle_cmd(gear, brake, pedal, steering, "MISSION")
            self.publisher_.publish(msg)
            self.get_logger().info(f"Published: Gear={gear}, Brake={brake}, Pedal={pedal}, Steer={steering} for {duration}s")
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