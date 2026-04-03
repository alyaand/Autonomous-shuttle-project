# NiFT Control (ROS 2 Humble)

This package handles the control layer for the NiFT autonomous shuttle, providing nodes for vehicle control, safety filtering, and hardware interfacing.

## Package Structure & Modules

### Main ROS 2 Nodes
- `control_node`: The primary controller. Receives desired speed and steering angle, computes the control effort, and outputs CAN frames to socketCAN.
- `control_gui`: A graphical interface for manual control testing and controller tuning.

### Core Utilities (`nift_control/utils/`)
Control logic and hardware interfaces are modularized within the `utils` directory:
- `can_node.py`: Contains CAN interface functions and serves as a manual testing utility.
- `cbf_qp.py`: Implements Control Barrier Functions (CBF) and Quadratic Programming (QP) for safety-critical control limits.
- `kinematic_bicycle2D.py`: 2D kinematic bicycle model used for predictive control and vehicle state estimation.
- `interfaces.py` & `implementations.py`: Object-oriented interfaces and concrete implementations for various control strategies (e.g., PID, ADRC).
- `_pid_grapher.py`: Utility script for graphing [desired speed & current speed] v.s [time] to assist in tuning.

## Commands to Run

**Run Individual Nodes:**
```bash
ros2 run nift_control control_node
ros2 run nift_control control_gui
```
*(Note: can_node and tuning graphers are now accessed as utilities or via launch files rather than standalone executable nodes).*

**Launch Testing Environment:**
```bash
# Launch beacon -> ros2_socketCAN + control_node + control_gui + tuning utils
ros2 launch nift_control control_test.launch.py
```


## Node topic output
**CAN Message Output**: `ros2 topic echo /to_can_bus`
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



## Source:
- [Carla ackermann control node](https://github.com/carla-simulator/ros-bridge/blob/master/carla_ackermann_control/src/carla_ackermann_control/carla_ackermann_control_node.py)
- [Self driving vehicle control](https://github.com/ahmedmoawad124/Self-Driving-Vehicle-Control/tree/master)
- [ADRC Python Implementation](https://github.com/onguntoglu/pyadrc)