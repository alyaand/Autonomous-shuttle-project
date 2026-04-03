import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessIO
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_socketcan = get_package_share_directory('ros2_socketcan')

    # 1. Hardware Bridge (CAN)
    socket_can_bridge = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(pkg_socketcan, 'launch', 'socket_can_bridge.launch.xml')
        )
    )

    # 2. GNSS Beacon Node
    beacon_node = Node(
        package='nift_gnss_beacon',
        executable='beacon_node',
        name='beacon_node',
        output='screen',
        emulate_tty=True  # FORCE immediate flushing to ProcessIO
    )

    # 3. The Control Stack (Grouped into a list, NOT launched immediately)
    control_nodes = [
        LogInfo(msg="[CHECKPOINT CLEARED] Beacon authenticated! Launching Control Stack..."),
        Node(
            package='nift_control',
            executable='control_node',
            name='control_node',
            output='screen'
        ),
        Node(
            package='nift_control',
            executable='control_gui',
            name='control_gui',
            output='screen'
        ),
        Node(
            package='nift_control',
            executable='pid_grapher',
            name='pid_grapher',
            output='screen'
        )
    ]

    # 4. The Smart Checkpoint Event Handler
    # We use a mutable list to act as a simple state tracker. 
    # This prevents the handler from trying to launch the stack twice.
    has_triggered = [False]

    def trigger_control_stack(event):
        if has_triggered[0]:
            return None # Already launched, do nothing
            
        text = event.text.decode(errors='replace') # 'replace' prevents crashes from weird ANSI colors
        if 'auth_ok' in text:
            has_triggered[0] = True
            return control_nodes
            
        return None

    # Listen to both stdout and stderr!
    smart_checkpoint = RegisterEventHandler(
        OnProcessIO(
            target_action=beacon_node,
            on_stdout=trigger_control_stack,
            on_stderr=trigger_control_stack 
        )
    )

    return LaunchDescription([
        socket_can_bridge,
        beacon_node,
        smart_checkpoint
    ])