# nift_control

Control system for the NiFT autonomous shuttle.

## Overview

The `nift_control` package provides the low-level control stack for the NiFT autonomous shuttle. Operating at 20 Hz, it executes high-frequency control loops that translate target velocity commands from the planner into safe, coordinated actuation signals to the vehicle hardware. The core control architecture uses an Active Disturbance Rejection Controller (ADRC) to compute precise longitudinal control effort, which is then safely mapped to physical gear, brake, and throttle commands via a finite state machine bridge. The package includes live parameter tuning capabilities, hardware watchdog timers for safety, diagnostics reporting, and a comprehensive GUI for operator monitoring and manual override.

## Nodes & Components

- **control_node**
  The main high-frequency (20 Hz) control executor. Subscribes to target Twist commands from the planner and current vehicle speed from GNSS. Uses ADRC to compute actuation effort and safely maps it to physical CAN commands via the NiftVehicleBridge state machine. Features live parameter tuning (via `/tune_adrc` topic) and an automatic safety watchdog that halts the vehicle if the planner stops sending commands for more than 0.5 seconds.

- **control_gui**
  A Tkinter-based graphical interface for monitoring and testing the autonomy stack. Displays live telemetry (speed, heading, GNSS position, local coordinates) on a visual dashboard. Provides manual Twist control via W/A/S/D keyboard bindings, ADRC live tuning sliders, a manual CAN layer for low-level debugging, and a software E-stop button for emergencies.

- **CAN Bus Utilities** (`can_node.py`)
  Helper functions (`compute_steering`, `set_estop`, `set_command`) that encapsulate the specific byte-encoding logic (e.g., Motorola Big-Endian steering format) required by the shuttle hardware. Used by controller nodes to construct valid CAN frames.

- **Control Algorithm Implementations**
  - **ADRCController**: Active Disturbance Rejection Controller for robust longitudinal speed tracking.
  - **PIDController**: Traditional PID controller for optional use.
  - **PurePursuitController**: Lateral steering controller using adaptive lookahead distance.
  - **NiftVehicleBridge**: Finite state machine that safely maps raw control signals (throttle/brake effort, desired speed) into physical gear selection, brake commands, and throttle pedal positions.

## Topics, Services, & Actions

### Subscriptions

| Topic | Message Type | Purpose |
|-------|--------------|---------|
| `/control` | `geometry_msgs/TwistStamped` | Target velocity and steering commands from planner; `frame_id` field encodes control state ('drive', 'estop', etc.) |
| `/gnss/vel` | `geometry_msgs/TwistStamped` | Current vehicle velocity from GNSS receiver |
| `/tune_adrc` | `geometry_msgs/Vector3` | Live ADRC parameter updates; `x` = b0 (gain), `y` = w_cl (bandwidth), `z` = k_eso (observer ratio) |
| `/gnss/fix` (GUI only) | `sensor_msgs/NavSatFix` | GNSS position for telemetry display |
| `/gnss/heading_deg` (GUI only) | `std_msgs/Float64` | Heading in degrees for compass visualization |

### Publications

| Topic | Message Type | Purpose |
|-------|--------------|---------|
| `to_can_bus` | `can_msgs/Frame` | Low-level CAN commands to vehicle hardware (gear, brake, throttle, steering) |

## Parameters

The main tunable parameters in the ADRC controller can be adjusted either by modifying `control_node.py` or dynamically via the `/tune_adrc` topic:

- **b0** (default: 0.5)
  System gain; controls the baseline response magnitude. Decrease to reduce aggressiveness.

- **w_cl** (default: 2.0)
  Controller bandwidth; higher values result in faster response. Increase this parameter first when tuning responsiveness.

- **k_eso** (default: 5.0)
  Observer bandwidth ratio for the extended state observer. Affects disturbance rejection performance.

### Constants

- **CONTROL_FREQUENCY**: 20 Hz
- **WATCHDOG_TIMEOUT**: 0.5 seconds (triggers automatic stop if no command received)

## Usage

### Run Control Node Only

```bash
ros2 run nift_control control_node
```

Starts the main control executor. Expects `/control` commands and `/gnss/vel` telemetry.

### Run GUI for Monitoring & Testing

```bash
ros2 run nift_control control_gui
```

Launches the Tkinter dashboard. Allows live telemetry viewing, manual twist commands, ADRC parameter tuning, and direct CAN layer manipulation for debugging.

### Launch Full Hardware Test Stack

```bash
ros2 launch nift_control control_test.launch.py
```

Initializes the complete testing environment:
1. Starts SocketCAN bridge for physical hardware communication
2. Starts GNSS beacon node
3. Implements a "Smart Checkpoint": withholds the control stack (control_node, control_gui, pid_grapher) until the beacon sends an `auth_ok` authentication signal
4. Automatically launches all control components once beacon authentication is confirmed

---

**Maintainer**: Kane Weng (kaichi@umich.edu)
**License**: Apache-2.0

## Reference:
- [Carla ackermann control node](https://github.com/carla-simulator/ros-bridge/blob/master/carla_ackermann_control/src/carla_ackermann_control/carla_ackermann_control_node.py)
- [Self driving vehicle control](https://github.com/ahmedmoawad124/Self-Driving-Vehicle-Control/tree/master)
- [ADRC Python Implementation](https://github.com/onguntoglu/pyadrc)