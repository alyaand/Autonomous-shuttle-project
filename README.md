# NiFT Autonomous Shuttle - Software Workspace

This repository contains the core software stack for the NiFT autonomous shuttle platform, including vehicle control, GNSS localization, and system integration.

## 📂 Repository Structure

* [**nift_control**](./nift_control/): Core Python nodes for vehicle logic (CAN interface, Path Planning).
* [**nift_gnss_beacon**](./nift_gnss_beacon/): ROS 2 node for processing Mcity OCTANE beacon data.
* [**ros2_socketcan**](./ros2_socketcan/): Driver for CAN-to-ROS communication.
* [**nift_integration**](./nift_integration/): Central hub for coordinate frames (tf2) and system-wide integration
* [**nift_simulation**](./nift_simulation/): Gazebo and RViz2 simulation for waypoint following testing

## 🛠️ Setup and Installation

### 1. Prerequisites
* **OS**: Ubuntu 22.04
* **ROS 2**: Humble (installed at `/opt/ros/humble`)
* **CAN Dependency**: 
```bash
sudo apt update
sudo apt install ros-${ROS_DISTRO}-can-msgs         # CAN
sudo apt install ros-${ROS_DISTRO}-gazebo-ros-pkgs  # Gazebo
```


### 2. Build the Workspace (Teammates)
Create a new ros_ws
```bash
# Clone this repo into a new workspace:
mkdir -p ~/nift_ws && cd $_
git clone https://github.com/XAct1HP/NiFTRepoWinter2026.git
mv NiFTRepoWinter2026 src

# Build with bootstrap.sh
./src/bootstrap.sh

# Source
source /opt/ros/humble/setup.bash
source install/setup.bash
```

## 🚀 Usage

### Running Vehicle Control
To start the CAN mapping and planner nodes, use these commands in separate terminals:
```bash
# Terminal 1: CAN interface
sudo ip link set can0 up type can bitrate 500000            # Bring up Linux CAN interface
ros2 launch ros2_socketcan socket_can_bridge.launch.xml     # ROS2-CAN Bridge
```
```bash
# Terminal 2: Control node
ros2 run nift_control control_node
```
```bash
# Terminal 3: Planner node
ros2 run nift_control planner_node      # The planner node has not publish to /control topic yet
```
*Note:* run `ros2 run nift_control can_node` for manual testing CAN interface

### Running GNSS Localization
Ensure you have a **.env** file located in the **nift_gnss_beacon** directory containing your **MCITY_OCTANE_KEY**.
```bash
ros2 run nift_gnss_beacon beacon_node
```
### Running Integration
Here's a testing launch file that sets up the transformation (tf2):
```bash
ros2 launch nift_integration shuttle_tf.launch.py
```


## 📝 Maintenance
This workspace follows a standardized structure to prevent path errors and unbound variable issues.
* **Branching**: Please use **feature/**, **bugfix/**, or **task/** prefixes for new branches. (Gemini suggestion here 🤖🤖🤖🤖)
* **Development**: Since we use --symlink-install, changes to Python scripts take effect immediately without needing a rebuild.

## 🎯 Git Commit Conventions

Some **Conventional Commits** standard:

` <type>[optional scope]: <description> `

### Commit Types
| Type | Description |
| :--- | :--- |
| **feat** | A new feature for the system |
| **fix** | A bug fix |
| **docs** | Documentation changes only |
| **style** | Formatting, missing semi-colons, etc; no code change |
| **refactor** | Refactoring code that neither fixes a bug nor adds a feature |
| **perf** | A code change that improves performance |
| **test** | Adding missing tests or correcting existing tests |
| **chore** | Changes to the build process or auxiliary tools (e.g., bootstrap scripts) |

Example: `feat(gnss): add serial parser`