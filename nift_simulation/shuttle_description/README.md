# shuttle_description

URDF/Xacro robot model definitions, 3D CAD meshes, and visualization configurations for the NiFT autonomous shuttle. Serves as the single source of truth for vehicle geometry, kinematics, sensor placements, and joint configurations.

## Overview

The `shuttle_description` package encapsulates the complete kinematic and visual representation of the NiFT shuttle platform. It defines the vehicle using xacro macros (parameterized URDF) to enable modular sensor and controller configurations. The package includes high-fidelity 3D meshes derived from CAD, static transform definitions for all sensor frames (LiDAR, GPS, IMU) relative to the vehicle base, and pre-configured RViz layouts for visualization and debugging. This package is consumed by both the simulation stack (via Gazebo/robot_state_publisher) and the real-world stack to ensure consistent kinematic calculations across all autonomy nodes.

## Nodes & Components

This package is primarily a descriptive/static resource package containing configuration files and launch utilities rather than runtime nodes. Key components include:

- **robot_view.launch.py**
  Standalone RViz visualization launch file for viewing the shuttle model in isolation without Gazebo. Loads the vehicle URDF via xacro, starts the robot_state_publisher (broadcasting the transform tree), optionally launches joint_state_publisher_gui for manual joint manipulation, and displays a pre-configured RViz scene with the shuttle model. Useful for rapid URDF debugging and visualization without full simulation overhead.

- **Xacro Modules** (Located in `description/`)
  - `vehicle.urdf.xacro`: Main entry point; assembles all sub-macros into the complete kinematic tree
  - `vehicle.xacro`: Shuttle chassis definition with fixed base, wheels, and structural frames
  - `lidar.xacro`, `imu.xacro`, `gps.xacro`: Sensor mount definitions with fixed frame offsets relative to base_link
  - `ros2_control.xacro`: Hardware interface configuration specifying tricycle controller (steering joint + traction joint) and joint_state_broadcaster for sim

- **3D Meshes** (Located in `meshes/`)
  High-fidelity STL and FBX models of the NiFT QB 2.0 shuttle chassis and structural components, scaled and positioned to match real-world dimensions.

- **Configuration Files** (Located in `config/`)
  Vehicle parameter profiles, controller gains, and simulation-specific tuning parameters (e.g., sensor noise covariance, friction coefficients).

## Topics, Services, & Actions

This package does not publish or subscribe to runtime topics. However, the models it defines are consumed by nodes that generate the following interfaces:

### Publications (robot_state_publisher, spawned from robot_view.launch.py)

| Topic | Message Type | Purpose |
|-------|--------------|---------|
| `/tf_static` | `tf2_msgs/TFMessage` | Static transforms: base_link → lidar_link, base_link → imu_link, base_link → gps_link (published once at startup) |
| `/tf` | `tf2_msgs/TFMessage` | Dynamic joint transforms: base_link → wheel joints (updated at 50 Hz based on URDF) |
| `/joint_states` | `sensor_msgs/JointState` | Joint angle and velocity telemetry for visualization (requires external joint_state_publisher or simulation controller) |

### Services (robot_state_publisher)

| Service | Message Type | Purpose |
|---------|--------------|---------|
| (None) | – | robot_state_publisher does not expose services; it is a passive broadcaster |

## Parameters

### robot_view.launch.py Arguments

- **`description_file`** (string, default: `"vehicle.urdf.xacro"`)
  URDF/Xacro filename to load from the `description/` directory. Allows swapping alternative vehicle models without code changes.

- **`gui`** (bool, default: `true`)
  If `true`, launches joint_state_publisher_gui (interactive joint slider interface) and RViz2 automatically. If `false`, only the robot_state_publisher runs (useful for headless environments).

- **`use_sim_time`** (bool, default: `true`)
  If `true`, nodes subscribe to `/clock` for simulation-synchronized time. If `false`, uses system wall clock.

### Vehicle Geometry (Hard-Coded in Xacro)

Extracted from centralized `ShuttleConfig`:
- **Dimensions**: length=3.055 m, width=1.588 m, height=1.905 m
- **Wheelbase**: 2.082 m
- **Wheel Radius**: 0.228 m
- **Wheel Tread**: 0.73533 m
- **Steering Geometry**: Ackermann steering, 15° max angle
- **Sensor Offsets** (relative to base_link):
  - LiDAR: x=1.5 m, y=0.0 m, z=2.0 m (mounted on roof, forward-facing)
  - GPS/GNSS: x=1.3 m, y=0.0 m, z=0.0 m (mounted forward on chassis)
  - IMU: x=0.0 m, y=0.0 m, z=0.0 m (co-located with base_link)

## Usage

### View Robot Model in RViz (Isolated)

```bash
ros2 launch shuttle_description robot_view.launch.py
```

Displays the shuttle model with interactive joint controls (if `gui:=true`, which is the default). No Gazebo or simulation required. Useful for verifying URDF correctness and sensor frame placement.

### View Robot Model Without GUI

```bash
ros2 launch shuttle_description robot_view.launch.py gui:=false
```

Launches only the robot_state_publisher; no RViz or joint_state_publisher_gui. Useful for headless environments or when consuming the model programmatically via TF2.

### Use Model in Gazebo Simulation

The model is automatically loaded by the main simulation launch:

```bash
ros2 launch shuttle_gazebo launch_sim.launch.py gui:=true world:=mcity.world
```

The simulation system internally calls xacro to process `vehicle.urdf.xacro` and passes the compiled URDF to Gazebo's spawn_entity process.

### Load Custom Xacro File

```bash
ros2 launch shuttle_description robot_view.launch.py description_file:=vehicle_alt.urdf.xacro
```

Allows rapid iteration on alternative URDF variants without code modification.

---

**Maintainer**: Kane Weng (kaichi@umich.edu)
**License**: Apache-2.0
