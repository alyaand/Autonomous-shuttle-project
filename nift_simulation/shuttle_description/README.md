# NiFT Simulation - shuttle_description
This package contains the robot description (URDF/Xacro), 3D meshes, and visualization configurations for the NiFT autonomous shuttle. It serves as the single source of truth for the vehicle's physical dimensions, sensor placements, and joint kinematics.

## 🚌 Vehicle Overview
The shuttle utilizes an **Ackermann steering** geometry. In this simulation, this is modeled using a `tricycle_controller` from ros2_control, with the following characteristics:

- **Active Joints**: A virtual traction joint and a steering joint.
- **Mimic Joints**: Passive wheel joints that mirror the steering angle to maintain visual and physical consistency with Ackermann dynamics.
- **Meshes**: High-fidelity CAD models (STL/FBX) of the NIFT QB 2.0 platform.

<p align="center">
  <img src="../__doc/ackermann_steering.jpg" alt="Ackermann_steering_diagram">
</p>

## 📂 Directory Structure
- `description/`: Xacro files defining the robot model, including:
    - `vehicle.urdf.xacro`: The main entry point
    - `vehicle.xacro`: Shuttle model definition
    - `lidar.xacro` / `imu.xacro` / `gps.xacro`: Sensor macro definitions
    - `ros2_control.xacro`: Hardware interface configuration for simulation
- `meshes/`: 3D geometry for the shuttle body and components.
- `config/`: Controller and vehicle parameter files
- `rviz/`: Pre-configured RViz2 displays for debugging the model.