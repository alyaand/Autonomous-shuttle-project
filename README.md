# NiFT Autonomous Shuttle - Software Workspace

Welcome to the central repository for the **NiFT autonomous shuttle platform**. This workspace contains the complete ROS 2 software stack required to operate the vehicle, encompassing high-level trajectory planning, active disturbance rejection control (ADRC), GNSS-RTK localization, hardware CAN integration, and a comprehensive simulation environment.

## 📂 System Architecture & Packages

### Core Hardware & Control Stack
* [**nift_control**](./nift_control/): High-frequency (20Hz) lateral/longitudinal execution, ADRC controllers, Tkinter GUI dashboard, and the ROS-to-CAN state machine bridge.
* [**nift_planner**](./nift_planner/): Adaptive pure pursuit, cross-track error monitoring, and global waypoint trajectory following.
* [**nift_gnss_beacon**](./nift_gnss_beacon/): Hardware interfaces and serial parsers for the RTK GNSS localization beacons.
* [**nift_perception**](./nift_perception/): LiDAR and camera processing pipelines for obstacle detection.
* [**nift_integration**](./nift_integration/): System-wide configurations (`ShuttleConfig`), master bringup scripts, and dynamic TF broadcasters (Map -> Base Link).
* [**ros2_socketcan**](./ros2_socketcan/): Low-level Linux SocketCAN drivers for direct hardware communication.

### Simulation Stack ([`nift_simulation`](./nift_simulation/))
* [**shuttle_description**](./nift_simulation/shuttle_description/): URDF/Xacro models, 3D CAD meshes, and collision geometries.
* [**shuttle_gazebo**](./nift_simulation/shuttle_gazebo/): Gazebo Classic physics environments and custom RViz 2 control/diagnostic plugins.

---

## 🛠️ Setup and Installation

### 1. Prerequisites
Ensure your development environment meets the following requirements:
* **OS**: Ubuntu 22.04 LTS
* **ROS 2**: Humble Hawksbill (installed at `/opt/ros/humble`)

Install the required ROS 2 dependencies (CAN interfaces, Gazebo, and Lanelet2):
```bash
sudo apt update
sudo apt install ros-humble-can-msgs ros-humble-gazebo-ros-pkgs ros-humble-lanelet2
```

### 2. Build the Workspace
For a clean installation, clone the repository into a new workspace and use the provided bootstrap script to build all packages.

```bash
# 1. Create workspace and clone
mkdir -p ~/nift_ws && cd ~/nift_ws
git clone https://github.com/XAct1HP/NiFTRepoWinter2026.git src

# 2. Build using the automated script
./src/bootstrap.sh

# 3. Source the environment
source /opt/ros/humble/setup.bash
source install/setup.bash
```

---

## 🚀 Usage Guide

The `nift_integration` package provides master launch files to easily spin up the entire system. You can toggle between simulation and physical hardware testing using the `sim_mode` parameter.

### 1. Full System Simulation
Boots the Gazebo physics simulator, loads the Mcity world, and launches the entire autonomy stack (perception, planning, control, and RViz) for end-to-end testing.

```bash
ros2 launch nift_integration system.launch.py
```
*(Note: To run Gazebo GUI, add `gui:=true`; To run specific Gazebo world, add `world:=<world-file>`)*

### 2. Real-World Physical Deployment
Initializes the hardware base layer (SocketCAN, GNSS beacon, TF broadcaster). Implements the "Smart Checkpoint": the autonomy stack and hardware control remain safely withheld until the beacon publishes an `auth_ok` authentication signal. Automatically records a timestamped rosbag.

```bash
# 1. Bring up the Linux CAN interface
sudo ip link set can0 up type can bitrate 500000

# 2. Launch the real-world stack
ros2 launch nift_integration system.launch.py sim_mode:=false
```
*Requires a `.env` file in the `nift_gnss_beacon` directory containing your active `MCITY_OCTANE_KEY`.*

---

## 🛠️ Standalone Testing & Debugging Tools

The workspace includes several utility nodes for isolated testing without launching the full autonomy stack:

**View the Vehicle URDF in RViz (No Simulation):**
```bash
ros2 launch shuttle_description robot_view.launch.py
```

**Launch the Control Dashboard GUI (Live Telemetry & ADRC Tuning):**
```bash
ros2 run nift_control control_gui

# Launch script for ADRC tuning
ros2 launch nift_control control_test.launch.py
```

**Test Planner Visualizations (Render Waypoints in RViz):**
```bash
ros2 run shuttle_gazebo waypoint_visualizer --ros-args -p waypoints:="[0.0, 0.0, 5.0, 0.0, 10.0, 5.0]"
```