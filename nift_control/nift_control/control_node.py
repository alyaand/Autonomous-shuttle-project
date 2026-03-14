#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from can_msgs.msg import Frame   # from the can_msgs package
from geometry_msgs.msg import TwistStamped
from nift_control import can_node as can
import numpy as np

# Constants
CONTROL_FREQUENCY = 20      # [Hz]
WATCHDOG_TIMEOUT = 0.5

class ControlNode(Node):
    def __init__(self):
        super().__init__('ControlNode')

        # --- Timestamps ---
        self.last_control_time = self.get_clock().now()
        
        # --- Subs/Pubs ---
        self.subscription_pos = self.create_subscription(TwistStamped, '/control', self.control_callback, 10)
        self.pub = self.create_publisher(Frame, 'to_can_bus', 10)
        self.sub_vel = self.create_subscription(TwistStamped, '/gnss/vel', self.gps_vel_callback, qos_profile_sensor_data)

        # --- State ---
        self.state = "idle"
        self.current_speed = 0.0
        self.desired_speed = 0.0
        self.desired_steer = 0.0
        
        # --- PID State ---
        self.integral_error = 0.0
        self.previous_error = 0.0
        self.first_run = True

        self.throttle = 0
        self.brake = 0
        self.gear = can.Gear.NEUTRAL

        # Control loop (20Hz, faster rate compared to planner)
        self.timer = self.create_timer(1.0/CONTROL_FREQUENCY, self.control_loop)

    def gps_vel_callback(self, msg: TwistStamped):
        self.current_speed = msg.twist.linear.x

    def control_callback(self, msg_in: TwistStamped):
        # Update heartbeat timestamp
        self.last_control_time = self.get_clock().now()

        self.state = msg_in.header.frame_id
        self.desired_speed = msg_in.twist.linear.x
        self.desired_steer = msg_in.twist.angular.z

        if (self.state == 'estop'):
            cmd = Frame(is_rtr=False, is_error=False, is_extended=False)
            can.set_estop(cmd)
            cmd.header.stamp = self.get_clock().now().to_msg()
            self.pub.publish(cmd)
            self.desired_speed = 0.0
            self.integral_error = 0.0

    def control_loop(self):
        """
        Implement Longitudinal control here
        """
        # Check Watchdog: If last msg was too long ago, force zero speed
        time_since_last_msg = (self.get_clock().now() - self.last_control_time).nanoseconds / 1e9
        
        if time_since_last_msg > WATCHDOG_TIMEOUT:
            # If we were previously active, send one final stop command
            if self.state != "inactive":
                self.get_logger().warn("Watchdog Timeout: Silencing ControlNode to allow Manual Mode or Safety.")
                self.trigger_stop_and_silence()
                self.state = "inactive"
            
            # EXIT the function here. Do not publish anything.
            return

        # PID Constants (Tune is required)
        kp, ki, kd = 40.0, 0.5, 0.1 
        dt = 1.0 / CONTROL_FREQUENCY

        # PID Controller
        e_current = self.desired_speed - self.current_speed
        if self.first_run:      # Handle the first run to avoid a massive derivative jump
            self.previous_error = e_current
            self.first_run = False
        
        Proportional = kp * e_current

        self.integral_error += e_current * dt 
        Integral = ki * self.integral_error
        # Simple Anti-Windup (Don't let integral grow infinitely if robot is stuck)
        self.integral_error = np.clip(self.integral_error, -50, 50)

        Derivative = kd * ((e_current - self.previous_error)/dt)
        self.previous_error = e_current

        u = Proportional + Integral + Derivative

        # Setting throttle, brake, and gear
        if u >= 0:
            self.throttle = int(np.clip(u, 0, 255))
            self.brake = 0
            self.gear = can.Gear.FORWARD if self.desired_speed > 0.1 else can.Gear.NEUTRAL
        else:
            self.throttle = 0
            self.brake = int(np.clip(abs(u), 0, 255))
            self.gear = can.Gear.FORWARD # Keep in gear while slowing down
        
        # Publish frame
        cmd = Frame(is_rtr=False, is_error=False, is_extended=False)
        can.set_command(cmd, self.state, self.gear, self.brake, self.throttle, self.desired_steer)
        cmd.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(cmd)

        data_hex = ' '.join([f'{x:02X}' for x in cmd.data])
        self.get_logger().info(f"Published {cmd.header.frame_id}: ID=0x{cmd.id:X} Data=[{data_hex}]")
    
    def trigger_stop_and_silence(self):
        """Sends a single Neutral/Brake command before going silent."""
        cmd = Frame(is_rtr=False, is_error=False, is_extended=False)
        # Gear: Neutral, Brake: 255, Pedal: 0, Steer: current
        can.set_command(cmd, "watchdog_silence", can.Gear.NEUTRAL, 255, 0, self.desired_steer)
        self.pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()