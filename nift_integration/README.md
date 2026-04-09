# nift_integration

Integration package providing centralized configuration, transform management, and system bringup for the NiFT autonomous shuttle.

## Overview

The `nift_integration` package is the central hub for coordinate frame management and system-wide architecture orchestration. It provides immutable vehicle configuration (physical dimensions, kinematic limits), dynamic GNSS-based localization that translates raw GPS coordinates into local Cartesian frames with antenna offset compensation, and a master launch file that cleanly separates hardware/simulation drivers from the autonomy stack. The package ensures that all downstream planners, controllers, and perception modules work with consistent, physically accurate vehicle parameters and properly aligned coordinate frames.

## Nodes & Components

- **shuttle_tf_node**
  The primary localization bridge translating raw GNSS data (latitude, longitude, compass heading) into local Cartesian coordinates ('map' frame) and broadcasting the dynamic transform to the vehicle center ('base_link' frame). Uses Lanelet2's UTM projection aligned with the Mcity map origin. Mathematically compensates for the physical placement of the GNSS antenna (1.3m forward offset from vehicle center) using dynamic rotation matrix transforms. Publishes hardware diagnostics and throws error state if GPS fix is lost or stale for more than 2.0 seconds.

- **ShuttleConfig** (Module)
  A frozen dataclass module that defines all static physical, geometric, and kinematic properties of the shuttle (wheelbase: 2.082 m, max steering angle: 15°, max speed: 4.92 m/s, mass: 500 kg, etc.). Acts as the immutable "single source of truth" across the software stack, preventing accidental runtime modification of critical parameters by other nodes.

- **system.launch.py** (Master Bringup)
  The orchestration layer that cleanly separates Base Layer (Hardware/Sim interfaces) from Autonomy Layer (Perception, Planning, Control). Supports both simulation mode (Gazebo with GPS simulator, immediate autonomy boot) and real-world mode (CAN bridge, RTK GNSS beacon, Smart Checkpoint for authenticated startup). Includes global hardware watchdog for CAN interface detection and automatic rosbag recording in real-world operation.

- **shuttle_tf.launch.py** (Localization Bringup)
  Initialization file for the TF tree in real-world operation. Spawns the dynamic `shuttle_tf_broadcaster` node and static transforms for sensor frames (LiDAR, GNSS) relative to base_link.

## Topics, Services, & Actions

### Subscriptions (shuttle_tf_node)

| Topic | Message Type | Purpose |
|-------|--------------|---------|
| `/gnss/fix` | `sensor_msgs/NavSatFix` | Raw GPS coordinates (lat, lon, alt); triggers transform computation and antenna offset correction |
| `/gnss/heading_deg` | `std_msgs/Float64` | Compass heading in degrees; converted to ENU frame for rotation matrix calculations |

### Publications (shuttle_tf_node)

| Topic | Message Type | Purpose |
|-------|--------------|---------|
| `/tf` | `tf2_msgs/TFMessage` | Dynamic transform: `map` → `base_link` with antenna offset compensation and yaw rotation |

## Parameters

### Vehicle Configuration (ShuttleConfig)

The following immutable parameters are centrally defined and distributed across the system:

**Geometric Parameters [meters]:**
- `wheel_radius`: 0.228
- `wheel_base`: 2.082
- `wheel_tread`: 0.73533
- `height`: 1.905
- `length`: 3.055
- `width`: 1.588

**Kinematic & Dynamic Parameters:**
- `max_steering_angle`: 0.2618 rad (~15°)
- `max_speed`: 4.91744 m/s
- `max_accel`: 0.8 m/s²
- `max_decel`: 7.0 m/s²
- `mass`: 500 kg

### shuttle_tf_node Configuration

- **GNSS Antenna Offset**: 1.3 m forward of base_link (X-axis), compensated dynamically via rotation matrix
- **Map Origin**: Fixed at Mcity test site (42.3005° N, 83.6987° W)
- **Diagnostic Watchdog**: 2.0 seconds (GPS stale threshold)

### system.launch.py Arguments

- `sim_mode` (default: true) – Toggle between simulation and real-world operation
- `gui` (default: false) – Enable Gazebo graphical interface
- `world` (default: empty.world) – Gazebo world file selection

## Usage

### Run TF Broadcaster Only (Real-World Localization)

```bash
ros2 run nift_integration shuttle_tf_node
```

Requires active `/gnss/fix` and `/gnss/heading_deg` topics from the GNSS beacon node.

### Launch TF Tree (Real-World)

```bash
ros2 launch nift_integration shuttle_tf.launch.py
```

Initializes dynamic map→base_link broadcaster and static LiDAR frame transforms.

### Launch Full System (Simulation)

```bash
# By default, sim_mode:=true
ros2 launch nift_integration system.launch.py

# Command for opening gazebo world
ros2 launch nift_integration system.launch.py gui:=true world:=<world-file>
```

Boots Gazebo simulator, GPS simulator, all autonomy nodes (perception, planning, waypoint follower), and RViz visualization. Autonomy stack launches immediately without authentication delays.

### Launch Full System (Real-World)

```bash
ros2 launch nift_integration system.launch.py sim_mode:=false
```

Initializes hardware base layer (SocketCAN bridge, RTK GNSS beacon, transform broadcaster). Implements Smart Checkpoint: autonomy stack and hardware control remain withheld until beacon publishes `auth_ok` signal. Automatically records rosbag of all critical topics (`/tf`, `/gnss/fix`, `/control`, `/to_can_bus`, `/diagnostics`, etc.) with timestamped filename.

---

**Maintainer**: Kane Weng (kaichi@umich.edu)
**License**: Apache-2.0
