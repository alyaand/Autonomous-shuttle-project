# NiFT Simulation - shuttle_bringup
This package serves as the integration layer for the NiFT shuttle. It manages the localization stack and high-level system launches, consolidating sensor data into a coherent state estimate.

## 📍 Localization Stack
The package utilizes the `robot_localization` package to run two Extended Kalman Filter (EKF) instances and a coordinate transformation node:
1. **Local EKF** (`ekf_local.yaml`):
    - **Frame**: `odom` → `base_link`
    - **Inputs**: Fuses wheel odometry (`/ackermann_like_controller/odom`) and IMU data (`/imu/data`)
    - **Goal**: Provides a continuous, smooth state estimate for local navigation and control
2. **Global EKF** (`ekf_global.yaml`):
    - **Frame**: `map` → `odom`
    - **Inputs**: Fuses the local estimate with GPS data from NavSat node (`/odometry/gps`)
    - **Goal**: Corrects long-term drift and aligns the shuttle with global map coordinates
3. **NavSat Transform** (`navsat_transform_node`):
    - **Inputs**: Raw GPS (`/gps/data_1`), IMU orientation (`/imu/data`), and Global EKF output (`/odometry/global`)
    - **Output**: GPS data converted to Cartesian XY coordinates (`/odometry/gps`)
    - **Goal**: Acts as the bridge between Geographic coordinates (Latitude/Longitude) and the Robot's Local coordinate system

> Note: **EKF Configuration** (The 15-Value Vector)

The robot_localization EKF nodes use a 15-value boolean array (a selection matrix) to determine which specific variables from a sensor's data stream should be fused into the final state estimate.
- Pose (Position & Orientation): $[X, Y, Z, \text{roll}, \text{pitch}, \text{yaw}]$ (Indices 0–5)
- Velocities (Linear & Angular): $[\dot{X}, \dot{Y}, \dot{Z}, \dot{\text{roll}}, \dot{\text{pitch}}, \dot{\text{yaw}}]$ (Indices 6–11)
- Accelerations (Linear): $[\ddot{X}, \ddot{Y}, \ddot{Z}]$ (Indices 12–14)

> (See example in ekf_global.yaml)

## 📂 Directory Structure
- `config/`: Contains parameters for the EKF nodes.
    - `ekf_local.yaml`: Configuration for the local (continuous) odometry
    - `ekf_global.yaml`: Configuration for global (absolute) positioning and NavSat transform parameters
- `launch/`:
    - `localization.launch.py`: Starts the EKF nodes, the NavSat transform node, and prepares the coordinate frames for navigation.

## System Integration
This package is intended to be the primary entry point for "real-world" or "full-stack" testing. It ensures that all coordinate transforms ($TF$) are correctly broadcasted so that the shuttle_navigation nodes can interpret lidar and waypoint data in the correct frame.

<div align="center">
  <div style="background-color: white; 
              padding: 20px; 
              display: inline-block; 
              width: 1500px; 
              border: 1px solid #ddd; 
              border-radius: 8px;">
    <img src="../__doc/tf2_frame.svg" style="width: 100%; height: auto;">
  </div>
</div>

## 📡 Future Sensors
Future updates will include lidar filtering and processing nodes in this package to assist with obstacle detection and potentially SLAM-based localization.

## Reference

[robot_localization](https://docs.ros.org/en/melodic/api/robot_localization/html/index.html)
[REP 105}](https://www.ros.org/reps/rep-0105.html)