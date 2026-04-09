# nift_planner

Trajectory tracking and lateral control subsystem for the NiFT autonomous shuttle. Executes global waypoint paths via decoupled steering controllers (Pure Pursuit) and adaptive velocity scaling based on cross-track error and proximity to goal.

## Overview

The `nift_planner` package provides the core trajectory tracking layer of the autonomy stack. It receives globally planned paths and computes dynamic steering and velocity commands to navigate the shuttle along the route. The architecture decouples lateral (steering) and longitudinal (speed) control, enabling independent testing and tuning of each component. The waypoint follower integrates a Pure Pursuit lateral controller with adaptive velocity scaling, cross-track error monitoring, and real-time visualization of navigation progress in RViz. It seamlessly abstracts between simulation mode (Gazebo-compatible `Twist` messages) and real-world operation (physical control stack via `TwistStamped`).

## Nodes & Components

- **waypoint_follower** (WaypointFollowerGlobal)
  Primary trajectory execution node running at 10 Hz. Subscribes to a global path (`/planned_path`) and current velocity (`/gnss/vel`), then computes steering angle and target speed via Pure Pursuit controller. Dynamically scales velocity as it approaches the final waypoint or if cross-track error exceeds tolerance, ensuring smooth deceleration to the goal. Publishes navigation commands (`/control` for real-world, `/ackermann_like_controller/cmd_vel` for simulation), RViz target markers, and live telemetry strings. Provides a `start_navigation` service trigger to initiate autonomous tracking.

- **steering_controllers** (Module)
  Library of lateral control algorithms designed for modularity and extensibility. Contains `PurePursuitController` (implements Ackermann steering kinematics with adaptive lookahead scaled by velocity) and `SimpleGotoController` (proportional heading controller targeting the next waypoint, useful as a testing baseline). Both controllers read critical vehicle geometry from the centralized `ShuttleConfig` frozen dataclass to guarantee kinematic accuracy. New controllers can be swapped by matching the standard `compute_steering(...)` signature.

## Topics, Services, & Actions

### Subscriptions (waypoint_follower)

| Topic | Message Type | Purpose |
|-------|--------------|---------|
| `/gnss/vel` | `geometry_msgs/TwistStamped` | Current vehicle velocity (linear.x in m/s); used for adaptive lookahead distance scaling in Pure Pursuit |
| `/planned_path` | `nav_msgs/Path` | Sequence of waypoints (PoseStamped array) defining the global path; clears navigation and stops robot if fewer than 2 poses |

### Publications (waypoint_follower)

| Topic | Message Type | Purpose |
|-------|--------------|---------|
| `/control` | `geometry_msgs/TwistStamped` | **Real-world only**: steering command (angular.z in rad) and target speed (linear.x in m/s), sent to hardware control stack |
| `/ackermann_like_controller/cmd_vel` | `geometry_msgs/Twist` | **Simulation only**: steering and velocity commands for Gazebo's Ackermann controller plugin |
| `/waypoint_target_marker` | `visualization_msgs/Marker` | RViz sphere marker at the lookahead point for real-time path tracking visualization |
| `/nav_telemetry` | `std_msgs/String` | Live telemetry display: target velocity, current velocity, distance to goal, cross-track error (CTE), current waypoint index |

### Services (waypoint_follower)

| Service | Message Type | Purpose |
|---------|--------------|---------|
| `start_navigation` | `std_srvs/Trigger` | Initiates autonomous waypoint following; must be called after a goal is loaded (via `/planned_path`) |

## Parameters

### waypoint_follower Configuration

- **`use_sim_mode`** (bool, default: `false`)
  Toggle between simulation and real-world operation. When `true`, publishes `Twist` messages to `/ackermann_like_controller/cmd_vel` (Gazebo). When `false`, publishes `TwistStamped` to `/control` (hardware stack).

### Navigation Constants (Hard-Coded)

**Path Following:**
- `NAV_GOAL_TOLERANCE = 1.5 m` – Distance threshold to final waypoint; navigation completes when within this radius
- `NAV_PURE_PURSUIT_LD_MIN = 4.0 m` – Minimum lookahead distance for Pure Pursuit (at low speed)
- `NAV_PURE_PURSUIT_LD_MAX = 8.0 m` – Maximum lookahead distance for Pure Pursuit (at high speed)
- `NAV_BASE_SPEED = 3.5 m/s` – Nominal cruising speed along the path

**Speed Modulation:**
- `NAV_CTE_TOLERANCE = 1.5 m` – Threshold for cross-track error; speed is reduced if CTE exceeds this value
- `NAV_DECEL_DISTANCE = 6.0 m` – Distance from goal where deceleration ramp begins
- `NAV_MIN_CRAWL_SPEED = 0.5 m/s` – Minimum speed near goal (prevents oscillation)

### steering_controllers Configuration

Both `PurePursuitController` and `SimpleGotoController` are initialized with waypoint arrays and vehicle geometry imported from `ShuttleConfig` (wheel_base = 2.082 m, max_steering_angle = 0.2618 rad). The Pure Pursuit controller accepts lookahead distance bounds (`ld_min`, `ld_max`) and base speed at initialization.

## Usage

### Run the Waypoint Follower (Real-World)

```bash
ros2 run nift_planner waypoint_follower --ros-args -p use_sim_mode:=false
```

Launches the main trajectory execution node in real-world mode. Requires active `/planned_path`, `/gnss/vel`, and TF2 transforms (`map` → `base_link`). Call the `start_navigation` service to begin tracking:

```bash
ros2 service call /start_navigation std_srvs/srv/Trigger
```

### Run the Waypoint Follower (Simulation)

```bash
ros2 run nift_planner waypoint_follower --ros-args -p use_sim_mode:=true
```

Launches in simulation mode, publishing to `/ackermann_like_controller/cmd_vel` for Gazebo compatibility. Automatically stops when goal is reached.

### Launch Full System with Planner

The waypoint_follower is typically started as part of the complete autonomy stack via:

```bash
ros2 launch nift_integration system.launch.py sim_mode:=false
```

(Real-world) or

```bash
ros2 launch nift_integration system.launch.py
```

(Simulation)

---

**Maintainer**: Kane Weng (kaichi@umich.edu)
**License**: Apache-2.0
