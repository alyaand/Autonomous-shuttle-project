import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import sys, select, termios, tty

msg = """
Control Your NIFT Shuttle!
---------------------------
Moving around:
   w
a  s  d

w/s : increase/decrease linear velocity
a/d : increase/decrease angular velocity
space/s : force stop

CTRL-C to quit
"""

class TeleopNode(Node):
    def __init__(self):
        super().__init__('teleop_keyboard')
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        self.linear_vel = 0.0
        self.angular_vel = 0.0
        self.status = 0

    def publish_twist(self):
        twist = Twist()
        twist.linear.x = self.linear_vel
        twist.angular.z = self.angular_vel
        self.publisher_.publish(twist)

def get_key(settings):
    tty.setraw(sys.stdin.fileno())
    select.select([sys.stdin], [], [], 0.1)
    key = sys.stdin.read(1)
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def main():
    settings = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = TeleopNode()
    
    print(msg)
    
    try:
        while True:
            key = get_key(settings)
            if key == 'w':
                node.linear_vel += 0.1
            elif key == 's':
                node.linear_vel -= 0.1
            elif key == 'a':
                node.angular_vel += 0.1
            elif key == 'd':
                node.angular_vel -= 0.1
            elif key == ' ':
                node.linear_vel = 0.0
                node.angular_vel = 0.0
            elif key == '\x03': # CTRL-C
                break
            
            node.publish_twist()
            print(f"Linear: {node.linear_vel:.2f} | Angular: {node.angular_vel:.2f}   ", end='\r')

    except Exception as e:
        print(e)

    finally:
        node.publish_twist()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()