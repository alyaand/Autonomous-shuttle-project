import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

class ShuttleDynamicBroadcaster(Node):
    def __init__(self):
        super().__init__('shuttle_dynamic_broadcaster')
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # 10Hz timer. Eventually, we will replace this with a GNSS topic subscriber callback
        self.timer = self.create_timer(0.1, self.broadcast_timer_callback)

    def broadcast_timer_callback(self):
        t = TransformStamped()
        
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'        # Currently no odom frame
        t.child_frame_id = 'base_link'   
        
        # --- TRANSLATION ---
        t.transform.translation.x = 0.0  
        t.transform.translation.y = 0.0  
        t.transform.translation.z = 0.0  

        # --- ROTATION ---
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