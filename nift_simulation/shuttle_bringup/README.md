# NiFT Simulation - shuttle_bringup
This package serves as the integration layer for the NiFT shuttle. It manages the localization stack and high-level system launches, consolidating sensor data into a coherent state estimate.

## 📍 Localization Stack
The package utilizes the `robot_localization` package to run two Extended Kalman Filter (EKF) instances:
1. **Local EKF** (`ekf_local.yaml`):
    - **Frame**: `odom` → `base_link`
    - **Inputs**: Fuses wheel odometry (from the tricycle controller) and IMU data
    - **Goal**: Provides a continuous, smooth state estimate for local navigation and control
2. **Global EKF** (`ekf_global.yaml`):
    - **Frame**: `map` → `odom`
    - **Inputs**: Fuses the local estimate with GPS data
    - **Goal**: Corrects long-term drift and aligns the shuttle with global map coordinates

## 📂 Directory Structure
- `config/`: Contains parameters for the EKF nodes.
    - `ekf_local.yaml`: Configuration for the local (continuous) odometry
    - `ekf_global.yaml`: Configuration for global (absolute) positioning
- `launch/`:
    - `localization.launch.py`: Starts the EKF nodes and prepares the coordinate frames for navigation.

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