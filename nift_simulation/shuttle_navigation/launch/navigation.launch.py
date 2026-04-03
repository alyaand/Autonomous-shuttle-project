from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    waypoint_follower_node = Node(
        package='shuttle_navigation',       
        executable='waypoint_follower_copy',   
        name='waypoint_follower_node',
        output='screen',
        parameters=[
            {'use_sim_time': False},    
        ]
    )

    return LaunchDescription([
        waypoint_follower_node
    ])