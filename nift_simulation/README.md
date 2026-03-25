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

### Simulation
The simulation can be launched on both RViz and Gazebo. Gazebo handles the simulation environment, physics, spawning the robot, loading controllers, and publishing the robot's state. RViz handles purely the visualization aspects.

**Start the simulation (Turn off Gazebo GUI, empty world by default):**
```bash
ros2 launch shuttle_gazebo launch_all.launch.py
```

<p align="center">
  <img src="__doc/RViz_simulation.png" alt="ROS2 RViz" width="65%">
</p>

- To run the Pure Pursuit follower, click the "Start Navigation" button in the bottom-left panel. 
- To see what the lidar detects (point cloud, polygon shape of the obstacle, and lidar range), click the checkboxes in the left "Display" panel.

**To run a different world file:**
```bash
ros2 launch shuttle_gazebo launch_all.launch.py world:=obstacle_test.world
```

**To turn on Gazebo GUI:**
```bash
ros2 launch shuttle_gazebo launch_all.launch.py gui:=true

# Combine the arguments to see the new world file
ros2 launch shuttle_gazebo launch_all.launch.py gui:=true world:=obstacle_test.world
```
<p align="center">
  <img src="__doc/Gazebo_simulation.png" alt="ROS2 RViz" width="45%">
  <img src="__doc/RViz_objectDetection.png" alt="ROS2 RViz" width="45%">
</p>


### Testing Purpose
Ignore the commands here, just for testing:
```bash
ros2 launch shuttle_description robot_view.launch.py
```
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=/ackermann_like_controller/cmd_vel
```

## References
The code base is inspired from this repo: [hunter_robot](https://github.com/LCAS/hunter_robot)