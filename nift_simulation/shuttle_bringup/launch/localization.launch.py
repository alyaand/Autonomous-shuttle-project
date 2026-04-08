import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('shuttle_bringup')
    
    # Paths to your config files
    # Note: Ensure these filenames match exactly what you named them in your config folder
    local_ekf_config = os.path.join(pkg_share, 'config', 'ekf_local.yaml')
    global_ekf_config = os.path.join(pkg_share, 'config', 'ekf_global.yaml')

    # 1. LOCAL EKF (Continuous, no GPS)
    # Provides the odom -> base_link transform
    local_ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_odom',
        output='screen',
        parameters=[local_ekf_config],
        remappings=[
            ('odometry/filtered', '/odometry/local')
        ]
    )

    # 2. GLOBAL EKF (Fuses GPS)
    # Provides the map -> odom transform
    global_ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node_map',
        output='screen',
        parameters=[global_ekf_config],
        remappings=[
            ('odometry/filtered', '/odometry/global')
        ]
    )

    # 3. NAVSAT TRANSFORM (GPS -> Odometry)
    navsat_node = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform',
        output='screen',
        parameters=[global_ekf_config], # Uses the navsat params in the global yaml
        remappings=[
            ('imu', '/imu/data'),
            ('gps/fix', '/gnss/fix'),
            # Feed navsat_transform from the local EKF to avoid a feedback loop.
            # navsat_transform -> /odometry/gps -> global EKF -> map->odom TF
            ('odometry/filtered', '/odometry/local'),
            ('gps/filtered', '/gps/filtered'),
            ('odometry/gps', '/odometry/gps')
        ]
    )

    return LaunchDescription([
        local_ekf_node,
        # global_ekf_node,
        # navsat_node
    ])
