# shuttle_gazebo

Gazebo Classic simulation environment and utilities for the NiFT autonomous shuttle. Provides physics-based vehicle dynamics, world configurations, and helper nodes for pose initialization and waypoint visualization in the simulation.

## Overview

The `shuttle_gazebo` package encapsulates the complete simulation infrastructure for validating autonomy algorithms before real-world deployment. It manages the Gazebo Classic physics engine, world environment setup (parking lots, roads, obstacles), vehicle spawning, and ros2_control system initialization (joint_state_broadcaster, ackermann_like_controller). The package includes utility nodes that bridge the gap between planning and visualization: initialpose_teleport enables rapid test scenario setup by teleporting the vehicle to arbitrary positions via RViz, while waypoint_visualizer renders the planner's target waypoints as visual markers overlaid on the simulation. Together, these components provide a repeatable, deterministic testing platform for the autonomy stack.

## Nodes & Components

- **launch_sim.launch.py** (Master Simulation Launcher)
  Orchestrates the complete Gazebo simulation stack. Loads the vehicle URDF from shuttle_description via xacro, spawns the Gazebo server (and optionally client GUI), broadcasts the robot_state_publisher to publish dynamic transforms based on joint states, loads the ros2_control controllers (joint_state_broadcaster for joint state publishing, ackermann_like_controller for physics-based tricycle steering), and initiates the initialpose_teleport utility node. Accepts launch arguments for GUI toggling, world file selection, and simulation time configuration. Internally handles sequential controller loading via event handlers (spawn event triggers broadcaster load, which triggers controller load).

- **initialpose_teleport** (Pose Teleportation & TF Rebasing Node)
  Listens to RViz's `/initialpose` topic (Publish Point / Set 2D Pose tool) and teleports the Gazebo model to the specified location via the `/gazebo/set_entity_state` service. Simultaneously rebases the `map` → `odom` transform to maintain consistency between the world frame and odometry, ensuring planners receive coherent localization after teleportation. Subscribes to odometry from the ackermann_like_controller and publishes the corrected map → odom transform at 20 Hz (default). Critical for rapid iteration in simulation without restarting launches.

- **waypoint_visualizer** (Waypoint Visualization Node)
  Renders a sequence of 2D waypoints (x, y coordinates) as RViz markers. Accepts a flat 1D parameter array (e.g., [0, 0, 5, 0, 10, 5]) automatically groups pairs into waypoint coordinates, and publishes a MarkerArray containing green spheres at each waypoint and a yellow line strip connecting them. Updates at 1 Hz. Useful for validating planner output or testing trajectory tracking without running the full autonomy stack.

## Topics, Services, & Actions

### Publications (Managed by launch_sim.launch.py and utilities)

| Topic | Message Type | Purpose |
|-------|--------------|---------|
| `/tf` | `tf2_msgs/TFMessage` | Dynamic transforms: base_link → wheel joints, odom → base_link (updated at ros2_control loop rate, typically 50 Hz) |
| `/tf_static` | `tf2_msgs/TFMessage` | Static transforms: base_link → lidar_link, base_link → imu_link, base_link → gps_link (published once at startup by robot_state_publisher) |
| `/joint_states` | `sensor_msgs/JointState` | Joint positions and velocities for all joints (steering, traction, wheels); published by joint_state_broadcaster at 50 Hz |
| `/ackermann_like_controller/odom` | `nav_msgs/Odometry` | Simulated odometry: vehicle pose and twist in the odom frame, integrated from wheel encoders; consumed by initialpose_teleport to maintain map → odom consistency |
| `/navigation_waypoints` | `visualization_msgs/MarkerArray` | **waypoint_visualizer output**: Green sphere markers (waypoint nodes) and yellow line strip (trajectory path); published at 1 Hz if node is active |

### Subscriptions (Managed by launch_sim.launch.py and utilities)

| Topic | Message Type | Purpose |
|-------|-------|---------|
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | RViz 2D Pose Estimate tool input; triggers vehicle teleportation and map → odom rebasing (initialpose_teleport node) |
| `/ackermann_like_controller/odom` | `nav_msgs/Odometry` | **initialpose_teleport only**: Reads latest odometry to rebase map → odom transform when pose is updated |

### Services (Gazebo)

| Service | Message Type | Purpose |
|---------|--------------|---------|
| `/gazebo/set_entity_state` | `gazebo_msgs/SetEntityState` | **Used by initialpose_teleport**: Teleports the vehicle model (nift_shuttle entity) to a target pose and orientation |
| `controller_manager/load_controller` | – | **Used by launch_sim.launch.py**: Loads and activates ros2_control controllers (joint_state_broadcaster, ackermann_like_controller) in sequence |

## Parameters

### launch_sim.launch.py Arguments

- **`gui`** (bool, default: `false`)
  If `true`, opens the Gazebo client GUI for visualization. If `false`, runs Gazebo server only (headless mode, faster).

- **`world`** (string, default: `"empty.world"`)
  Name of the Gazebo world file to load from `shuttle_gazebo/worlds/` directory. Examples: `empty.world`, `mcity.world`, `parking_lot.world`. Determines initial environment, obstacles, and lighting.

- **`use_sim_time`** (bool, default: `true`)
  If `true`, ROS 2 nodes subscribe to `/clock` published by Gazebo, ensuring synchronized simulation time across all components. If `false`, uses wall clock (not recommended for deterministic testing).

### initialpose_teleport Node Parameters

- **`entity_name`** (string, default: `"nift_shuttle"`)
  Name of the Gazebo model entity to teleport. Must match the entity spawned in Gazebo.

- **`service_name`** (string, default: `"/set_entity_state"`)
  ROS 2 service name for Gazebo entity state manipulation. Falls back to `/gazebo/set_entity_state` if unavailable.

- **`teleport_z`** (float, default: `0.0`)
  Fixed z-coordinate (height) for teleported poses. Set to vehicle ground clearance or CoG height to prevent clipping into terrain.

- **`odom_topic`** (string, default: `"/ackermann_like_controller/odom"`)
  Topic name where odometry is published by the ros2_control controller. Used for map → odom rebasing calculations.

- **`tf_publish_period_s`** (float, default: `0.05`)
  Period (in seconds) for publishing the map → odom transform. Corresponds to 20 Hz publication rate.

### waypoint_visualizer Node Parameters

- **`waypoints`** (array of floats, default: `[0.0, 0.0]`)
  Flattened 1D array of waypoint coordinates. Example: `[0.0, 0.0, 5.0, 0.0, 10.0, 5.0]` represents 3 waypoints: (0,0), (5,0), (10,5). Automatically parsed into 2D pairs by the node.

## Usage

### Launch Full Gazebo Simulation (With GUI)

```bash
ros2 launch shuttle_gazebo launch_sim.launch.py gui:=true world:=empty.world
```

Starts Gazebo server and client, spawns the shuttle model, initializes ros2_control controllers, and launches the initialpose_teleport utility. Opens an interactive Gazebo visualization window.

### Launch Gazebo Simulation (Headless)

```bash
ros2 launch shuttle_gazebo launch_sim.launch.py gui:=false world:=empty.world
```

Runs Gazebo server only (no GUI), faster startup and lower overhead. Useful for CI/CD pipelines or batch testing.

### Launch with Custom World

```bash
ros2 launch shuttle_gazebo launch_sim.launch.py gui:=true world:=mcity.world
```

Loads a specific Gazebo world file (must exist in `shuttle_gazebo/worlds/`). Enables testing in realistic environments (parking lot, track, etc.).

### Use Pose Teleportation in RViz

While simulation is running, use RViz's **2D Pose Estimate** tool (keyboard shortcut: `P`) to click and drag on the map. The initialpose_teleport node automatically teleports the shuttle to the clicked location and rebases all transforms. No service calls required.

### Visualize Waypoints During Planning

```bash
ros2 run shuttle_gazebo waypoint_visualizer --ros-args -p waypoints:="[0.0, 0.0, 5.0, 0.0, 10.0, 5.0, 5.0, 10.0]"
```

Renders four waypoints as green spheres with a yellow connecting line strip in RViz. Launch this node independently to verify paths before running the full autonomy stack.

### Launch Full System with Gazebo

The simulation is typically started as part of the complete autonomy stack:

```bash
ros2 launch nift_integration system.launch.py sim_mode:=true gui:=true world:=mcity.world
```

This single command boots Gazebo, GPS simulator, perception, planning, control, and visualization—everything needed for end-to-end autonomy testing.

---

**Maintainer**: Kane Weng (kaichi@umich.edu)
**License**: Apache-2.0
