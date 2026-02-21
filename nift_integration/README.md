# NiFT_Integration

The central hub for coordinate frames and system-wide integration for the NIFT project. This package handles the **Transform (TF2)** tree, ensuring the vehicle's position and sensor offsets are correctly localized and broadcasted across the ROS 2 network.
![System TF Tree](doc/2026-02-21_tf2_connection.svg)

## 🏗️ System Architecture & TF Tree

Currently, the transform tree relies on GNSS data for global positioning (translation only; rotation computation pending). 

* **`map` -> `base_link`** (Dynamic)
  * Data Source: GNSS (Translation only). 
  * *Planned:* Integration of dual-antenna Heading/Yaw computation.
* **`base_link` -> `gnss_link`** (Static)
  * Position of the primary antenna relative to vehicle center.
* **`base_link` -> `lidar_link`** (Static)
  * Position of the LiDAR relative to vehicle center.

Question here: how to set base_link given the location obtained from the beacon is actually the location of the gnss_link??

## 📁 Package Structure

* **`doc/`**: Contains system architecture diagrams and TF tree visualizations (e.g., `2026-02-21_tf2_connection.svg`).
* **`launch/`**: Contains the launch files to bring up the system's transform tree.
* **`nift_integration/`**: Core Python logic for the dynamic transform broadcasters.

## 🚀 Nodes & Launch Files

### `shuttle_tf.launch.py`
This is the primary launch file for the coordinate system. It executes the following:
1. The dynamic `shuttle_tf_broadcaster` node to link the `map` and `base_link` frames.
2. The `static_tf_pub_lidar` node to establish the physical LiDAR position relative to the base.
3. The `static_tf_pub_gnss` node to establish the physical GNSS receiver position relative to the base.

## 🛠️ Usage

### Running the Transforms
Bring up the entire coordinate system, including dynamic and static broadcasters, via the launch file.
```bash
ros2 launch nift_integration shuttle_tf.launch.py
```

### Debugging & Verification
To verify the transforms are broadcasting correctly, you can use the `tf2_echo` tool to check the relationship between `map` and `base_link`, or check the static offsets of the sensors.
```bash
# Check the TF Tree
ros2 run tf2_ros tf2_echo map base_link

# View the Node Graph (GUI)
rqt_graph

# Check Transforms
ros2 topic echo /tf
ros2 topic echo /tf_static

# 3D Visualization
rviz2
```