import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node

def generate_launch_description():
    enable_lidar = DeclareLaunchArgument(
        'enable_lidar',
        default_value='false',
        description='Launch shuttle_perception lidar node',
    )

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
    waypoint_map_file = os.path.join(
        get_package_share_directory('nift_waypoint'),
        'maps',
        'lanelet2_mcity.osm'
    )

    # 2. Prepare the Include actions
    # This is equivalent to: ros2 launch shuttle_bringup localization.launch.py
    launch_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch_path)
    )

    # This is equivalent to: ros2 launch shuttle_gazebo launch_sim.launch.py
    launch_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(simulation_launch_path)
    )

    lidar_node = Node(
        package='shuttle_perception',
        executable='lidar_node',
        name='lidar_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('enable_lidar'))
    )

    waypoint_node = Node(
        package='nift_waypoint',
        executable='waypoint_node',
        name='waypoint_node',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'map_file': waypoint_map_file},
            {'fix_topic': '/gnss_sim/fix'},
            {'map_origin_lat': 42.3005},
            {'map_origin_lon': -83.6987},
        ]
    )

    gps_simulator_node = Node(
        package='nift_gnss_beacon',
        executable='gps_simulator',
        name='gps_simulator_node',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'map_file': waypoint_map_file},
            {'map_origin_lat': 42.3005},
            {'map_origin_lon': -83.6987},
        ]
    )

    # 3. Create the LaunchDescription and add the actions
    ld = LaunchDescription()
    ld.add_action(enable_lidar)
    ld.add_action(launch_simulation)
    ld.add_action(launch_localization)
    ld.add_action(lidar_node)
    ld.add_action(waypoint_node)
    ld.add_action(gps_simulator_node)

    return ld
