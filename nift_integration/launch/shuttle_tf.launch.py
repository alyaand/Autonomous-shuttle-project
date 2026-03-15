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

        # 2. TODO Static Broadcaster (Shuttle -> LiDAR)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_pub_lidar',
            arguments=[
                '--x', '1.5', '--y', '0.0', '--z', '2.0',
                '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
                '--frame-id', 'base_link', '--child-frame-id', 'lidar_link'
            ]
        ),

        # 3. TODO Static Broadcaster (Shuttle -> GNSS)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_tf_pub_gnss',
            arguments=[
                '--x', '-0.5', '--y', '0.0', '--z', '2.5',
                '--yaw', '0.0', '--pitch', '0.0', '--roll', '0.0',
                '--frame-id', 'base_link', '--child-frame-id', 'gnss_link'
            ]
        )
    ])