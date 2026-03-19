# NiFT Shuttle ROS 2 Simulation
## Overview
A high-fidelity ROS 2 simulation for the NiFT autonomous shuttle. This folder contains 4 packages to simulate a custom 500kg vehicle chassis using **Ackermann steering** geometry.

## Repository Structure
- [shuttle_description](./shuttle_description/)
- [shuttle_gazebo](./shuttle_gazebo/)
- [shuttle_bringup](./shuttle_bringup/)
- [shuttle_navigation](./shuttle_navigation/)
- [shuttle_perception](./shuttle_perception/)

## Usage

**Simulation**<br>
- Start the simulation with the localization stack (Both RViz and Gazebo should be launched as well):
  ```bash
  ros2 launch shuttle_gazebo launch_sim_with_lc.launch.py
  ```
<p align="center">
  <img src="__doc/demo_rviz.png" alt="ROS2 RViz" width="35%">
  <img src="__doc/demo_gazebo.png" alt="ROS2 Gazebo" width="35%">
</p>

- Run the Pure Pursuit follower:
  ```bash
  ros2 launch shuttle_navigation navigation.launch.py
  ```

**Testing Purpose**<br>
Ignore the commands here, just for testing:
```bash
ros2 launch shuttle_description robot_view.launch.py
```
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=/ackermann_like_controller/cmd_vel
```

## Result
<p align="center">
  <img src="/nift_simulation/__doc/simulation_preview.gif" alt="ROS2 Simulation Demo" width="70%">
</p>

## References
The code base is inspired from this repo: [hunter_robot](https://github.com/LCAS/hunter_robot)