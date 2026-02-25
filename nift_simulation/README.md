# NiFT Simulation Package

This package provides the simulation environment and robot description for the NiFT autonomous depot shuttle platform. It utilizes Xacro for modular URDF modeling, Gazebo for physics simulation, and Python-based launch scripts for system orchestration.

## Package Structure

* **config/**: RViz visualization settings and default YAML parameters.
* **description/**: Xacro files for the robot core, Lidar sensors, and Gazebo controller plugins.
* **launch/**: Scripts for starting the simulation and the robot state publisher.
* **meshes/**: 3D FBX models for the NiFT shuttle visual representation.
* **worlds/**: Gazebo environment files, including the empty world setup.

## Prerequisites

Before running the commands below, ensure you have built the workspace using colcon and sourced your environment variables:
```bash
colcon build --symlink-install
source install/setup.bash
```

## Usage

### Launching the Full Simulation
To fire up the Gazebo environment and spawn the shuttle model:
```bash
ros2 launch nift_simulation launch_sim.launch.py
```

### Visualizing the Robot State
To broadcast the transform tree (TF) and visualize the model in RViz without physics:
```bash
ros2 launch nift_simulation rsp.launch.py
```