# NiFT Shuttle ROS 2 Simulation
## Overview
A high-fidelity ROS 2 simulation for the NiFT autonomous shuttle. This folder contains 4 packages to simulate a custom 500kg vehicle chassis using **Ackermann steering** geometry.

## Repository Structure
- [shuttle_description](./shuttle_description/)
- [shuttle_gazebo](./shuttle_gazebo/)
- [shuttle_bringup](./shuttle_bringup/)
- [shuttle_navigation](./shuttle_navigation/)

## Usage
1. **Visualize in RViz**
```bash
ros2 launch shuttle_description robot_view.launch.py
```
![demo_rviz](doc/demo_rviz.png)

2. **Launch both Gazebo Simulation & RViz**
```bash
ros2 launch shuttle_gazebo launch_sim.launch.py
```
To start the simulation with the localization stack:
```bash
ros2 launch shuttle_gazebo launch_sim_with_lc.launch.py
```
![demo_gazebo](doc/demo_gazebo.png)

3. **Drive the Shuttle (Teleop; used for testing)**
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=/ackermann_like_controller/cmd_vel
```

4. **Run the Follower**
- Simple Proportional control:
    ```bash
    ros2 run shuttle_navigation waypoint_follower --ros-args -p algo_type:='simple'
    ```

- Pure Pursuit (Recommended for Ackermann):
    ```bash
    ros2 run shuttle_navigation waypoint_follower --ros-args -p algo_type:='pure_pursuit'
    ```

## Result
<p align="center">
  <img src="/nift_simulation/doc/simulation_preview.gif" alt="ROS2 Simulation Demo" width="100%">
</p>

## References
The code base is inspired from this repo: [hunter_robot](https://github.com/LCAS/hunter_robot)