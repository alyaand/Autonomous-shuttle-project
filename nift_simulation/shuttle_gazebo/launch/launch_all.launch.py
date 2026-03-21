import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():

    # 1. Locate the launch files in their respective packages
    localization_launch_path = os.path.join(
        get_package_share_directory('shuttle_bringup'),
        'launch',
        'localization.launch.py'
    )

    simulation_launch_path = os.path.join(
        get_package_share_directory('shuttle_gazebo'),
        'launch',
        'launch_sim.launch.py'
    )

    navigation_launch_path = os.path.join(
        get_package_share_directory('shuttle_navigation'),
        'launch',
        'navigation.launch.py'
    )

    # 2. Prepare the Include actions
    # ros2 launch shuttle_bringup localization.launch.py
    launch_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch_path)
    )

    # ros2 launch shuttle_gazebo launch_sim.launch.py
    launch_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(simulation_launch_path)
    )
    
    # ros2 launch shuttle_navigation navigation.launch.py
    launch_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(navigation_launch_path)
    )

    lidar_node = Node(
        package='shuttle_perception',
        executable='lidar_node',
        name='lidar_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    # 3. Create the LaunchDescription and add the actions
    ld = LaunchDescription()
    ld.add_action(launch_simulation)
    ld.add_action(launch_localization)
    ld.add_action(launch_navigation)
    ld.add_action(lidar_node)

    return ld