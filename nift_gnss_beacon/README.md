# NiFT GNSS Beacon (ROS2 Humble)

This repository contains a ROS2 Humble node that connects to Mcity Octane (Socket.IO) and publishes GNSS topics locally.

## Workspace Layout
- `ros2_ws/src/nift_gnss_beacon`: ROS2 Python package (node)
- `scripts/bootstrap.sh`: build helper

## Requirements
- Ubuntu 22.04
- ROS2 Humble installed at `/opt/ros/humble`

## Quick Start (Teammates)
```bash
# 1) Clone
mkdir -p ~/Nift_ws/src
cd ~/Nift_ws/src
git clone git@gitlab.eecs.umich.edu:chunhw/nift_gnss.git
cd nift_gnss

# 2) Build
./scripts/bootstrap.sh

# 3) Create .env (DO NOT COMMIT)
cp ros2_ws/src/nift_gnss_beacon/.env.example ros2_ws/src/nift_gnss_beacon/.env
# Edit .env and set MCITY_OCTANE_KEY

# 4) Run
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
ros2 run nift_gnss_beacon beacon_node
```
# Node topic output
- ros2 topci echo gnss/vel
```
---
header:
  stamp:
    sec: 1770319021
    nanosec: 678999900
  frame_id: gps
twist:
  linear:
    x: 0.0
    y: 0.0
    z: 0.0
  angular:
    x: 0.0
    y: 0.0
    z: 0.0
---
```
- ros2 topic echo gnss/vel
```
header:
  stamp:
    sec: 1770319090
    nanosec: 105999946
  frame_id: gps
status:
  status: 0
  service: 1
latitude: 42.2989627
longitude: -83.6993395
altitude: 267.0
position_covariance:
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
- 0.0
position_covariance_type: 0
---
```
