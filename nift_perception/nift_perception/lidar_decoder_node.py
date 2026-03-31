import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

class LidarDecoder(Node):

    def __init__(self):
        super().__init__('lidar_decoder')
        self.create_subscription(
            PointCloud2,
            '/velodyne_points',
            self.callback,
            10
        )

    def callback(self, msg):
        # Extract readable points
        for point in point_cloud2.read_points(
                msg,
                field_names=("x", "y", "z", "intensity"),
                skip_nans=True):

            x, y, z, intensity = point

            print(f"x={x:.2f}, y={y:.2f}, z={z:.2f}, intensity={intensity}")

def main():
    rclpy.init()
    node = LidarDecoder()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
