from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. Dynamic Broadcaster (Map -> Shuttle)
        Node(
            package='nift_integration', 
            executable='shuttle_tf_node', 
            name='shuttle_tf_broadcaster'
        ),

        # 2. Static Broadcaster (Shuttle -> LiDAR)
        # Arguments: x y z yaw pitch roll parent_frame child_frame
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_pub_lidar',
            arguments=['1.5', '0.0', '2.0', '0.0', '0.0', '0.0', 'base_link', 'lidar_link']
        ),

        # 3. Static Broadcaster (Shuttle -> GNSS)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_pub_gnss',
            arguments=['-0.5', '0.0', '2.5', '0.0', '0.0', '0.0', 'base_link', 'gnss_link']
        )
    ])