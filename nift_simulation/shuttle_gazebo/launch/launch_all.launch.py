import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node

def generate_launch_description():
    # =========================================================================
    # SIMULATION VS. REAL WORLD USAGE GUIDE
    # =========================================================================
    # To run in SIMULATION (Default):
    #   ros2 launch <this_package> <this_file.launch.py>
    #   (Uses Gazebo, listens to /odometry/global, publishes Twist)
    #
    # To run on REAL HARDWARE:
    #   ros2 launch <this_package> <this_file.launch.py> sim_mode:=false rviz:=true
    #   (Listens to real /gnss/vel, publishes TwistStamped to CAN bridge, Skips Gazebo)
    # =========================================================================

    # --- Launch Arguments ---
    sim_mode_arg = DeclareLaunchArgument(
        'sim_mode', default_value='true', 
        description='Toggle between simulation architecture and real-world hardware architecture'
    )
    
    gui_arg = DeclareLaunchArgument(
        'gui', default_value='false', 
        description='Open the Gazebo client window (only applies if sim_mode is true)'
    )
    
    rviz_arg = DeclareLaunchArgument(
        'rviz', default_value='true', 
        description='Open RViz for visualization'
    )

    world_arg = DeclareLaunchArgument(
        'world', default_value='empty.world', 
        description='Name of the world file to load from shuttle_gazebo/worlds/'
    )
    
    # --- Configurations ---
    sim_mode_config = LaunchConfiguration('sim_mode')
    gui_config = LaunchConfiguration('gui')
    rviz_config = LaunchConfiguration('rviz')
    world_config = LaunchConfiguration('world')

    # --- File Paths ---
    sim_localization_launch_path = os.path.join(
        get_package_share_directory('shuttle_bringup'),
        'launch',
        'localization.launch.py'
    )

    real_localization_launch_path = os.path.join(
        get_package_share_directory('nift_integration'),
        'launch',
        'shuttle_tf.launch.py'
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

    # --- UPDATED: Path to RViz config ---
    rviz_config_path = os.path.join(
        get_package_share_directory('shuttle_description'),
        'rviz',
        'navigation.rviz'
    )

    # --- Included Launch Files ---
    # --- Localization / TF Tree Toggles ---
    # SIMULATION: Uses EKF fusion
    launch_sim_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_localization_launch_path),
        condition=IfCondition(sim_mode_config)
    )

    # REAL WORLD: Uses direct dual-beacon map->base_link transform
    launch_real_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(real_localization_launch_path),
        condition=UnlessCondition(sim_mode_config)
    )

    # --- UPDATED: Conditionally launch Gazebo ---
    launch_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(simulation_launch_path),
        launch_arguments={
            'gui': gui_config,
            'world': world_config,
            # 'rviz': rviz_config  <-- Removed, RViz is handled locally now
        }.items(),
        condition=IfCondition(sim_mode_config)  # <-- ONLY launch if sim_mode:=true
    )

    # --- Nodes ---
    lidar_node = Node(
        package='nift_perception',
        executable='lidar_node',
        name='lidar_node',
        output='screen',
        parameters=[{
            'use_sim_time': sim_mode_config,
            'lidar_frame': 'velodyne' 
        }]
    )

    planner_node = Node(
        package='nift_planner',
        executable='waypoint_follower', 
        name='waypoint_follower',
        output='screen',
        parameters=[{
            'use_sim_time': sim_mode_config,
            'use_sim_mode': sim_mode_config 
        }]
    )

    waypoint_node = Node(
        package='nift_waypoint',
        executable='waypoint_node',
        name='waypoint_node',
        output='screen',
        parameters=[
            {'use_sim_time': sim_mode_config},
            {'map_file': waypoint_map_file},
            {'fix_topic': '/gnss/fix'},
            {'map_origin_lat': 42.3005},
            {'map_origin_lon': -83.6987},
        ]
    )

    # --- Conditionally launch the fake GPS ---
    gps_simulator_node = Node(
        package='nift_gnss_beacon',
        executable='gps_simulator',
        name='gps_simulator_node',
        output='screen',
        condition=IfCondition(sim_mode_config), # <-- ONLY launch if sim_mode:=true
        parameters=[
            {'use_sim_time': sim_mode_config},
            {'map_file': waypoint_map_file},
            {'map_origin_lat': 42.3005},
            {'map_origin_lon': -83.6987},
        ]
    )

    # --- UPDATED: RViz Node ---
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        output='screen',
        parameters=[{'use_sim_time': sim_mode_config}],
        condition=IfCondition(rviz_config) # Runs in real OR sim, as long as rviz:=true
    )

    # --- Launch Description Assembly ---
    ld = LaunchDescription()

    # Add arguments
    ld.add_action(sim_mode_arg)
    ld.add_action(gui_arg)
    ld.add_action(rviz_arg)
    ld.add_action(world_arg)

    # Add core systems
    ld.add_action(launch_simulation)
    ld.add_action(launch_sim_localization)   # EKF tree (if sim_mode:=true)
    ld.add_action(launch_real_localization)  # Beacon tree (if sim_mode:=false)
    ld.add_action(rviz_node)                 # RViz (if rviz:=true)

    # Add NiFT custom nodes
    ld.add_action(lidar_node)
    ld.add_action(planner_node)       
    ld.add_action(waypoint_node)
    ld.add_action(gps_simulator_node)

    return ld