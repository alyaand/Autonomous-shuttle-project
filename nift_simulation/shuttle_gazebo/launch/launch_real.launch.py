import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # Launch paths
    localization_launch_path = os.path.join(
        get_package_share_directory('nift_integration'),
        'launch',
        'shuttle_tf.launch.py'
    )

    navigation_launch_path = os.path.join(
        get_package_share_directory('shuttle_navigation'),
        'launch',
        'navigation.launch.py'
    )

    # --- THE ONE WE JUST MADE ---
    # Update 'YOUR_PACKAGE_NAME' and the filename to wherever you saved the stripped-down 
    # Robot State Publisher & RViz launch file from the previous step.
    hardware_bringup_launch_path = os.path.join(
        get_package_share_directory('shuttle_gazebo'), 
        'launch',
        'launch_rviz.launch.py' 
    )

    # Include actions
    launch_hardware_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(hardware_bringup_launch_path)
    )

    launch_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch_path)
    )
    
    launch_navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(navigation_launch_path)
    )

    waypoint_map_file = os.path.join(
        get_package_share_directory('nift_waypoint'),
        'maps',
        'lanelet2_mcity.osm'
    )

    waypoint_node = Node(
        package='nift_waypoint',
        executable='waypoint_node',
        name='waypoint_node',
        output='screen',
        parameters=[
            {'use_sim_time': False},
            {'map_file': waypoint_map_file},
            {'fix_topic': '/gnss/fix'},
            {'map_origin_lat': 42.3005},
            {'map_origin_lon': -83.6987},
        ]
    )

    # LaunchDescription and add the actions
    ld = LaunchDescription()
    
    ld.add_action(launch_hardware_bringup)
    ld.add_action(launch_localization)
    ld.add_action(launch_navigation)
    ld.add_action(waypoint_node)

    return ld