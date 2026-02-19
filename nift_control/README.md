# NiFT Control (ROS2 Humble)

This package contains two ROS2 Humble nodes.
- `can_node`: Handles the CAN interface
- `planner_node`: Receives data from localization and segmentation nodes, then does path planning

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