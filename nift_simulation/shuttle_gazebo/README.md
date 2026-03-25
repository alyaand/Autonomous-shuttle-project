# NiFT Simulation - shuttle_gazebo
This package provides the simulation environment for the NiFT autonomous shuttle. It handles the physics engine (Gazebo Classic), world configuration, and the spawning of the shuttle model into the virtual environment.

## 🌍 Overview
The simulation is designed to test autonomy and navigation algorithms in a controlled, repeatable environment. It bridges the `shuttle_description` (URDF) with the ROS 2 control system to provide realistic vehicle dynamics.

## 📂 Key Components
- `worlds/`: Contains Gazebo world files.
    - `empty.world`: A basic plane for initial control and localization tuning.
- `launch/`:
    - `launch_sim.launch.py`: The main entry point. It launches the Gazebo server/client, spawns the shuttle, and triggers the robot_state_publisher.
- `config/`:
    - `gazebo_params.yaml`: Configuration for the Gazebo ROS factory and physics plugins.
- `src/`:
    - `waypoint_visualizer.py`: A helper node to render target waypoints as visual markers (e.g., spheres or arrows) within the Gazebo environment.

## Reference

World files: [link](https://github.com/leonhartyao/gazebo_models_worlds_collection/tree/master)