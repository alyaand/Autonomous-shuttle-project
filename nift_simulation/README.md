# NiFT Shuttle ROS 2 Simulation
## Overview
A high-fidelity ROS 2 simulation for the NiFT autonomous shuttle. This folder contains the URDF descriptions, Gazebo physics configurations, and control parameters to simulate a custom 500kg vehicle chassis. To handle the vehicle's **Ackermann steering** geometry, the simulation utilizes a `tricycle_controller` coupled with URDF joint mimics to accurately mirror physical steering and traction dynamics.$\\$
![Ackermann_steering_diagram](doc/ackermann_steering.jpg)

## Repository Structure
This workspace is divided into two primary packages:

- `shuttle_description`: Contains the visual, collision, and inertial properties of the vehicle. Includes the Xacro macros, meshes (STL/FBX), and RViz configurations.

- `shuttle_gazebo`: Houses the Gazebo simulation environments, physics parameters, and the main launch files to spawn the robot into the physics engine.

## Core Dependencies
This simulation relies on standard ROS 2 control and Gazebo packages. Core dependencies include:

- `gazebo_ros2_control`
- `tricycle_controller`
- `joint_state_broadcaster`
- `robot_state_publisher`
- `xacro` & `rviz2`

One can use `rosdep` to automatically install all required dependencies listed in the package.xml files:
```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

## Usage
1. **Launch the Gazebo Simulation**
To launch the empty Gazebo world, load the ros2_control parameters, and spawn the NiFT shuttle with active physics:
```bash
ros2 launch shuttle_gazebo launch_sim.launch.py
```
![demo_gazebo](doc/demo_gazebo.png)

2. **Drive the Shuttle (Teleop)**
Once the simulation is running and the `ackermann_like_controller` is active, you can drive the vehicle using your keyboard. Open a new terminal, source the workspace, and run:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=/ackermann_like_controller/cmd_vel
```

3. **Visualize in RViz Only (No Physics)**
If you only want to inspect the URDF, check tf trees, or verify joint mimics without spinning up the Gazebo physics engine, run:
```bash
ros2 launch shuttle_description robot_view.launch.py
```
![demo_rviz](doc/demo_rviz.png)

## References

The code base is inspired from this repo: [hunter_robot](https://github.com/LCAS/hunter_robot)