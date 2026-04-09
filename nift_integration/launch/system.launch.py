"""
File: system.launch.py
Author: Kane Weng
Date: April 7, 2026

Description:
  The master bringup file for the entire NiFT shuttle system. 
  It cleanly separates the architecture into a 'Base Layer' (Hardware/Sim interfaces)
  and an 'Autonomy Layer' (Perception, Planning, Control).

  - In SIMULATION (sim_mode:=true): 
    Bypasses hardware, launches Gazebo, sets static map->odom TFs, starts the 
    GPS simulator, and immediately boots the full autonomy stack.
  
  - In REAL WORLD (sim_mode:=false): 
    Launches the CAN bridge, RTK GNSS beacon, and real TF trees. 
    It utilizes a "Smart Checkpoint" to strictly withhold the Autonomy Layer 
    until the GNSS beacon successfully authenticates (auth_ok), ensuring the 
    shuttle never sends garbage control commands before it knows where it is.
    It also includes a global hardware watchdog that instantly shuts down the 
    system if the CAN interface is down.

Usage:
  ros2 launch nift_integration system.launch.py [sim_mode:=true/false] [gui:=true/false] [world:=<world_file>]
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, LogInfo, RegisterEventHandler, EmitEvent
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource, AnyLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessIO
from launch.events import Shutdown
from launch_ros.actions import Node

from launch.actions import ExecuteProcess
from datetime import datetime

def generate_launch_description():
    # =========================================================================
    # 1. ARGUMENTS & CONFIGURATIONS
    # =========================================================================
    sim_mode_arg = DeclareLaunchArgument('sim_mode', default_value='true', description='Toggle sim vs real-world')
    gui_arg = DeclareLaunchArgument('gui', default_value='false', description='Open Gazebo UI')
    world_arg = DeclareLaunchArgument('world', default_value='empty.world', description='Gazebo world file')
    
    sim_mode_config = LaunchConfiguration('sim_mode')
    gui_config = LaunchConfiguration('gui')
    world_config = LaunchConfiguration('world')

    # --- File Paths ---
    pkg_integration = get_package_share_directory('nift_integration')
    pkg_gazebo = get_package_share_directory('shuttle_gazebo')
    pkg_waypoint = get_package_share_directory('nift_waypoint')
    pkg_socketcan = get_package_share_directory('ros2_socketcan')
    
    waypoint_map_file = os.path.join(pkg_waypoint, 'maps', 'lanelet2_mcity.osm')
    rviz_config_path = os.path.join(get_package_share_directory('shuttle_description'), 'rviz', 'navigation.rviz')


    # =========================================================================
    # 2. BASE LAYER: SIMULATION (sim_mode:=true)
    # =========================================================================
    launch_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_gazebo, 'launch', 'launch_sim.launch.py')),
        launch_arguments={'gui': gui_config, 'world': world_config}.items(),
        condition=IfCondition(sim_mode_config)
    )

    sim_static_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        condition=IfCondition(sim_mode_config)
    )

    gps_simulator_node = Node(
        package='nift_gnss_beacon',
        executable='gps_simulator',
        name='gps_simulator_node',
        output='screen',
        parameters=[
            {'use_sim_time': sim_mode_config},
            {'map_file': waypoint_map_file},
            {'map_origin_lat': 42.3005},
            {'map_origin_lon': -83.6987},
        ],
        condition=IfCondition(sim_mode_config)
    )


    # =========================================================================
    # 3. BASE LAYER: REAL WORLD (sim_mode:=false)
    # =========================================================================
    launch_real_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_integration, 'launch', 'shuttle_tf.launch.py')),
        condition=UnlessCondition(sim_mode_config)
    )

    socket_can_bridge = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(pkg_socketcan, 'launch', 'socket_can_bridge.launch.xml')),
        condition=UnlessCondition(sim_mode_config)
    )

    beacon_node = Node(
        package='nift_gnss_beacon',
        executable='beacon_node',
        name='beacon_node',
        output='screen',
        emulate_tty=True, # FORCE immediate flushing to ProcessIO for the Checkpoint handler
        condition=UnlessCondition(sim_mode_config)
    )


    # =========================================================================
    # 4. THE AUTONOMY STACK (Shared between Sim and Real)
    # =========================================================================
    def get_autonomy_stack(condition=None):
        """Helper to generate the autonomy nodes, applying a launch condition if provided."""
        return [
            Node(package='nift_perception', executable='lidar_node', name='lidar_node', output='screen', 
                 parameters=[{'use_sim_time': sim_mode_config, 'lidar_frame': 'velodyne'}], condition=condition),
                 
            Node(package='nift_planner', executable='waypoint_follower', name='waypoint_follower', output='screen', 
                 parameters=[{'use_sim_time': sim_mode_config, 'use_sim_mode': sim_mode_config}], condition=condition),
                 
            Node(package='nift_waypoint', executable='waypoint_node', name='waypoint_node', output='screen', 
                 parameters=[{'use_sim_time': sim_mode_config}, {'map_file': waypoint_map_file}, 
                             {'fix_topic': '/gnss/fix'}, {'map_origin_lat': 42.3005}, {'map_origin_lon': -83.6987}], condition=condition)
        ]

    # For SIMULATION: We launch the autonomy stack immediately.
    sim_autonomy_stack = get_autonomy_stack(condition=IfCondition(sim_mode_config))


    # =========================================================================
    # 5. SMART CHECKPOINTS & ERROR TRAPS (For Real World Only)
    # =========================================================================
    has_triggered = [False]

    def trigger_control_stack(event):
        if has_triggered[0]:
            return None 
            
        text = event.text.decode(errors='replace') 
        if 'auth_ok' in text:
            has_triggered[0] = True

            # The hardware control node is only needed in real-world to map to CAN
            real_world_control_node = Node(
                package='nift_control', 
                executable='control_node', 
                name='control_node', 
                output='screen'
            )

            return [
                LogInfo(msg="[CHECKPOINT CLEARED] Beacon authenticated! Launching Autonomy Stack & Hardware Control..."),
                real_world_control_node
            ] + get_autonomy_stack()
        
        return None

    smart_checkpoint = RegisterEventHandler(
        OnProcessIO(
            target_action=beacon_node,
            on_stdout=trigger_control_stack,
            on_stderr=trigger_control_stack 
        ),
        condition=UnlessCondition(sim_mode_config) 
    )

    # --- GLOBAL HARDWARE ERROR CATCHER ---
    def check_hardware_errors(event):
        text = event.text.decode(errors='replace')
        if 'Failed to set CAN socket name via ioctl()' in text:
            return [
                LogInfo(msg="============================================================="),
                LogInfo(msg="❌ FATAL ERROR: CAN INTERFACE 'can0' IS DOWN OR UNCONFIGURED!"),
                LogInfo(msg="   Please run the following command in a new terminal:"),
                LogInfo(msg="   sudo ip link set can0 up type can bitrate 500000"),
                LogInfo(msg="============================================================="),
                EmitEvent(event=Shutdown(reason="Hardware CAN interface down"))
            ]
        return None

    # Listen to stderr of ALL processes managed by this launch file
    hardware_error_catcher = RegisterEventHandler(
        OnProcessIO(
            on_stderr=check_hardware_errors
        ),
        condition=UnlessCondition(sim_mode_config)
    )


    # =========================================================================
    # 6. UNIVERSAL TOOLS
    # =========================================================================
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        output='screen',
        parameters=[{'use_sim_time': sim_mode_config}],
    )

    # =========================================================================
    # ASSEMBLE LAUNCH DESCRIPTION
    # =========================================================================
    ld = LaunchDescription()

    # Generate a timestamped folder name
    bag_name = datetime.now().strftime("nift_bag_%Y_%m_%d-%H_%M_%S")
    
    record_bag = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-o', bag_name,
             '/tf', '/tf_static', '/gnss/fix', '/gnss/vel', '/gnss/heading_deg',
             '/control', '/to_can_bus', '/diagnostics', '/planned_path', '/scan'],
        output='screen',
        condition=UnlessCondition(sim_mode_config) # Only auto-record in the real world
    )
    
    # Args
    ld.add_action(sim_mode_arg)
    ld.add_action(gui_arg)
    ld.add_action(world_arg)

    # Universal Tools
    ld.add_action(rviz_node)

    # Sim Base Layer & Immediate Autonomy Stack
    ld.add_action(launch_simulation)
    ld.add_action(sim_static_tf_node)
    ld.add_action(gps_simulator_node)
    for node in sim_autonomy_stack:
        ld.add_action(node)

    # Real Base Layer & Smart Checkpoints
    ld.add_action(launch_real_localization)
    ld.add_action(socket_can_bridge)
    ld.add_action(beacon_node)
    ld.add_action(smart_checkpoint)
    ld.add_action(hardware_error_catcher)

    # ld.add_action(record_bag)       # rosbag2 recording

    return ld