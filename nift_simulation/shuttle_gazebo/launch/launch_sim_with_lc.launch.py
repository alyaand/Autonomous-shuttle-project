import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():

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

    # 2. Prepare the Include actions
    # This is equivalent to: ros2 launch shuttle_bringup localization.launch.py
    launch_localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(localization_launch_path)
    )

    # This is equivalent to: ros2 launch shuttle_gazebo launch_sim.launch.py
    launch_simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(simulation_launch_path)
    )

    # 3. Create the LaunchDescription and add the actions
    ld = LaunchDescription()
    ld.add_action(launch_simulation)
    ld.add_action(launch_localization)

    return ld