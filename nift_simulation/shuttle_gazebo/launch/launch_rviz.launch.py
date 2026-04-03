import os

from launch_ros.actions import Node
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution, LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # --- Launch Arguments ---
    # Default set to false for real-world testing!
    use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='false', description='Use simulation time'
    )
    
    # Toggle for RViz
    use_rviz = DeclareLaunchArgument(
        'rviz', default_value='true', description='Open RViz'
    )

    use_sim_time_config = LaunchConfiguration('use_sim_time')
    rviz_config = LaunchConfiguration('rviz')

    shuttle_description_path = os.path.join(get_package_share_directory('shuttle_description'))

    # --- Robot State ---
    # You MUST keep this so RViz knows where your wheels, lidars, and base_link are relative to each other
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

    # --- Visualization ---
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', os.path.join(shuttle_description_path, 'rviz/navigation.rviz')],
        output='screen',
        parameters=[{'use_sim_time': use_sim_time_config}],
        condition=IfCondition(rviz_config)
    )

    return LaunchDescription([
        use_sim_time,
        use_rviz,
        node_robot_state_publisher,
        rviz,
    ])