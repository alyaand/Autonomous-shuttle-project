"""
File: launch_sim.launch.py
Author: Kane Weng
Date: April 7, 2026

Description:
  This launch file initializes the Gazebo simulation environment for the NiFT shuttle.
  It handles spawning the vehicle model (URDF/Xacro), starting the robot_state_publisher,
  loading the joint_state_broadcaster and ackermann_like_controller via ros2_control,
  and launching the initial pose teleportation node.

Usage:
  ros2 launch shuttle_gazebo launch_sim.launch.py [arguments]

Arguments:
  gui:=<true|false>             (Default: false) Open the Gazebo client window.
  world:=<world_file>           (Default: empty.world) Load a specific world from shuttle_gazebo/worlds/.
  use_sim_time:=<true|false>    (Default: true) Use simulation time.
"""
import os

from launch_ros.actions import Node
from launch import LaunchDescription
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution, LaunchConfiguration
from launch.actions import ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # --- Launch Arguments ---
    use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation time')
    use_gazebo_gui = DeclareLaunchArgument('gui', default_value='false', description='Open the Gazebo client window')   # Toggle for the Gazebo UI window
    world_arg = DeclareLaunchArgument('world', default_value='empty.world', description='Name of the world file to load from shuttle_gazebo/worlds/')

    use_sim_time_config = LaunchConfiguration('use_sim_time')
    gui_config = LaunchConfiguration('gui')
    world_config = LaunchConfiguration('world')

    world_file = PathJoinSubstitution([FindPackageShare("shuttle_gazebo"), 'worlds', world_config])
    gazebo_params_file = os.path.join(get_package_share_directory("shuttle_gazebo"), 'config', 'gazebo_params.yaml')

    # --- Gazebo ---
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')]),
        launch_arguments={
            'world': world_file,
            'extra_gazebo_args': '--ros-args --params-file ' + gazebo_params_file,
            'gui': gui_config # Passes the gui argument down to Gazebo
        }.items()
    )

    # --- Robot State & Spawning ---
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name="xacro")]), " ",
        PathJoinSubstitution([FindPackageShare("shuttle_description"), "description", 'vehicle.urdf.xacro']),
    ])
    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': use_sim_time_config}]
    )

    initialpose_teleport = Node(
        package='shuttle_gazebo',
        executable='initialpose_teleport.py',
        name='initialpose_teleport',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time_config,
            'odom_topic': '/ackermann_like_controller/odom',
        }]
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'nift_shuttle'],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time_config}]
    )

    # --- Controllers ---
    load_joint_state_broadcaster = ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'joint_state_broadcaster'],
        output='screen'
    )

    load_tricycle_controller = ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'ackermann_like_controller'],
        output='screen'
    )

    return LaunchDescription([
        use_sim_time,
        use_gazebo_gui,
        world_arg,
        RegisterEventHandler(
            event_handler=OnProcessExit(target_action=spawn_entity, on_exit=[load_joint_state_broadcaster])
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(target_action=load_joint_state_broadcaster, on_exit=[load_tricycle_controller])
        ),
        gazebo,
        node_robot_state_publisher,
        initialpose_teleport,
        spawn_entity,
    ])