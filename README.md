# NiFT Autonomous Shuttle - Software Workspace

This repository contains the core software stack for the NiFT autonomous shuttle platform, including vehicle control, GNSS localization, and system integration.

## 📂 Repository Structure

* **nift_control**: Core Python nodes for vehicle logic (CAN interface, Path Planning).
* **nift_msgs**: Custom ROS 2 message definitions used across the platform.
* **nift_gnss_beacon**: ROS 2 node for processing Mcity OCTANE beacon data.
* **ros2_socketcan**: Driver for CAN-to-ROS communication.


## 🛠️ Setup and Installation

### 1. Prerequisites
* **OS**: Ubuntu 22.04
* **ROS 2**: Humble Hawksbill
* **Python Dependencies**: (Double check with localization; add later as well).
    ```bash
    pip install ...
    ```

### 2. Build the Workspace
From the root of your **ros_ws** folder:
```bash
# Clone this repo into your src folder, then:
colcon build --symlink-install
# Works for both Bash and Zsh
source install/setup.sh
```

## 🚀 Usage

### Running Vehicle Control
To start the CAN mapping and planner nodes, use these commands in separate terminals:
```bash
ros2 run nift_control can_node
ros2 run nift_control planner_node
```

### Running GNSS Localization (!!need to confirm)
Ensure you have a **.env** file located in the **nift_gnss_beacon** directory containing your **MCITY_OCTANE_KEY**.
```bash
ros2 run nift_gnss_beacon beacon_node
```

## 📝 Maintenance
This workspace follows a standardized structure to prevent path errors and unbound variable issues.
* **Branching**: Please use **feature/**, **bugfix/**, or **task/** prefixes for new branches. (Gemini suggestion here 🤖🤖🤖🤖)
* **Development**: Since we use symlink-install, changes to Python scripts take effect immediately without needing a rebuild.