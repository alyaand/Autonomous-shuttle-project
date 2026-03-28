import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # Toggle for Gazebo GUI and RViz
    gui_arg = DeclareLaunchArgument(
        'gui', default_value='false', description='Open the Gazebo client window'
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true', description='Open RViz'
    )

    # Read world file
    world_arg = DeclareLaunchArgument(
        'world', default_value='empty.world', description='Name of the world file to load from shuttle_gazebo/worlds/'
    )
    

    gui_config = LaunchConfiguration('gui')
    rviz_config = LaunchConfiguration('rviz')
    world_config = LaunchConfiguration('world')

    # Launch paths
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

    # Include actions
    launch_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch_path)
    )

    launch_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(simulation_launch_path),
        launch_arguments={
            'gui': gui_config,
            'rviz': rviz_config,
            'world': world_config,
        }.items()
    )
    
    launch_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(navigation_launch_path)
    )

    waypoint_map_file = os.path.join(
        get_package_share_directory('nift_waypoint'),
        'maps',
        'lanelet2_mcity.osm'
    )

    lidar_node = Node(
        package='shuttle_perception',
        executable='lidar_node',
        name='lidar_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    waypoint_node = Node(
        package='nift_waypoint',
        executable='waypoint_node',
        name='waypoint_node',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            {'map_file': waypoint_map_file},
            {'fix_topic': '/gnss/fix'},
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

    # LaunchDescription and add the actions
    ld = LaunchDescription()

    ld.add_action(gui_arg)
    ld.add_action(rviz_arg)
    ld.add_action(world_arg)
    ld.add_action(launch_simulation)
    ld.add_action(launch_localization)
    ld.add_action(launch_navigation)
    ld.add_action(lidar_node)
    ld.add_action(waypoint_node)
    ld.add_action(gps_simulator_node)

    return ld