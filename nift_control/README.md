# NiFT Control (ROS2 Humble)

This package contains three main ROS2 Humble nodes.
- `can_node`: Initial script containing CAN interface functions; currently serves as manual testing node
- `control_node`: Receives desired speed and steering angle from planner node, then output CAN frame to socketCAN.
- `planner_node`: Receives data from localization and segmentation nodes, then does path planning

Other nodes for testing and maintenance
- `control_gui`: GUI for PID control testing
- `pid_logger`: A script collecting desired speed vs current speed; used for tuning PID constants
- `pid_grapher`: A script graphing [desired speed & current speed] v.s [time]; used for tuning PID constants

## Commands to Run
Nodes:
```bash
ros2 run nift_control can_node
ros2 run nift_control control_node
ros2 run nift_control planner_node
ros2 run nift_control control_gui
ros2 run nift_control pid_logger
ros2 run nift_control pid_grapher
```

Launch:
```bash
# Launch ros2_socketCAN + control_node + control_gui + pid_logger + pid_grapher
ros2 launch nift_control control_test.launch.py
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



Source:
- [Carla ackermann control node](https://github.com/carla-simulator/ros-bridge/blob/master/carla_ackermann_control/src/carla_ackermann_control/carla_ackermann_control_node.py)
- [Self driving vehicle control](https://github.com/ahmedmoawad124/Self-Driving-Vehicle-Control/tree/master)
- [ADRC Python Implementation](https://github.com/onguntoglu/pyadrc)