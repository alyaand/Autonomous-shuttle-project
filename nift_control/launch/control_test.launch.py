import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_nift = get_package_share_directory('nift_control')
    pkg_socketcan = get_package_share_directory('ros2_socketcan')

    # Include the official SocketCAN bridge launch
    socket_can_bridge = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(pkg_socketcan, 'launch', 'socket_can_bridge.launch.xml')
        )
    )

    return LaunchDescription([
        # 1. Hardware Bridge
        socket_can_bridge,

        # 2. PID Control Node
        Node(
            package='nift_control',
            executable='control_node',
            name='control_node',
            output='screen'
        ),

        # 3. GUI Input (Temporary Planner)
        Node(
            package='nift_control',
            executable='control_gui',
            name='control_gui',
            output='screen'
        ),

        # 4. Logger
        # Node(
        #     package='nift_control',
        #     executable='pid_logger',
        #     name='pid_logger',
        #     output='screen'
        # ),

        # 5. Grapher
        # Node(
        #     package='nift_control',
        #     executable='pid_grapher',
        #     name='pid_grapher',
        #     output='screen'
        # )
    ])