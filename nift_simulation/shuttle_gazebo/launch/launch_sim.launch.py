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
    use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='Use simulation time'
    )
    
    # Toggle for the Gazebo UI window
    use_gazebo_gui = DeclareLaunchArgument(
        'gui', default_value='false', description='Open the Gazebo client window'
    )
    
    # Toggle for RViz
    use_rviz = DeclareLaunchArgument(
        'rviz', default_value='true', description='Open RViz'
    )

    # Read world file
    world_arg = DeclareLaunchArgument(
        'world', default_value='empty.world', description='Name of the world file to load from shuttle_gazebo/worlds/'
    )

    use_sim_time_config = LaunchConfiguration('use_sim_time')
    gui_config = LaunchConfiguration('gui')
    rviz_config = LaunchConfiguration('rviz')
    world_config = LaunchConfiguration('world')

    world_file = PathJoinSubstitution([FindPackageShare("shuttle_gazebo"), 'worlds', world_config])
    gazebo_params_file = os.path.join(get_package_share_directory("shuttle_gazebo"), 'config', 'gazebo_params.yaml')
    waypoint_file = os.path.join(get_package_share_directory('shuttle_navigation'), 'config', 'waypoints.yaml')
    shuttle_description_path = os.path.join(get_package_share_directory('shuttle_description'))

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

    # --- Visualization ---
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(shuttle_description_path, 'rviz/navigation.rviz')],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time_config}],
        condition=IfCondition(rviz_config)
    )

    waypoint_visualizer = Node(
        package='shuttle_gazebo',
        executable='waypoint_visualizer.py',
        name='waypoint_visualizer',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time_config}, waypoint_file],
        condition=IfCondition(rviz_config)
    )


    return LaunchDescription([
        use_sim_time,
        use_gazebo_gui,
        use_rviz,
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
        rviz,
        waypoint_visualizer,
    ])
