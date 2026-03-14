# NiFT Control (ROS2 Humble)

This package contains three main ROS2 Humble nodes.
- `can_node`: Initial script containing CAN interface functions; currently serves as manual testing node
- `control_node`: Receives desired speed and steering angle from planner node, then output CAN frame to socketCAN.
- `planner_node`: Receives data from localization and segmentation nodes, then does path planning

Other nodes for testing and maintenance
- `control_gui`: GUI for PID control testing
- `pid_logger`: A script collecting desired speed vs current speed; used for tuning PID constants

## Commands to Run
To start the CAN mapping and planner nodes, use these commands in separate terminals:
```bash
ros2 run nift_control can_node
ros2 run nift_control planner_node
```

## Testing Scripts
Testing messages on topic `/control`:
```bash
# Start the CAN mapping in a terminal first
# Then run this command in another terminal
ros2 run nift_control test_can_node
```

## Node topic output
**can_node**: `ros2 topic echo /to_can_bus`
```
---
header:
  stamp:
    sec: 0
    nanosec: 0
  frame_id: MISSION
id: 257
is_rtr: false
is_extended: false
is_error: false
dlc: 5
data:
- 1
- 0
- 100
- 232
- 3
- 0
- 0
- 0
---
```

## TODO:
Write control_node.py that converts a geometry_msgs.TwistStamped to can_msgs.Frame

Source:
- [Carla ackermann control node](https://github.com/carla-simulator/ros-bridge/blob/master/carla_ackermann_control/src/carla_ackermann_control/carla_ackermann_control_node.py)
- [Self driving vehicle control](https://github.com/ahmedmoawad124/Self-Driving-Vehicle-Control/tree/master)