# NiFT Simulation - shuttle_navigation

This package contains the high-level autonomy logic for the NiFT shuttle. It translates target coordinates into steering and velocity commands using modular navigation algorithms designed for Ackermann-steering geometry.

## 🚀 Overview
The core of this package is the `waypoint_follower` node. Unlike basic point-to-point drivers, this implementation uses **interpolated lookahead** and **adaptive speed scaling** to ensure smooth path tracking even at higher velocities.

## 📂 Key Components
* **`waypoint_follower.py`**: The main control loop. It subscribes to `/odometry/global` (the `map` frame), tracks progress through a predefined list of waypoints, and publishes `Twist` messages to the vehicle controller `/ackermann_like_controller/cmd_vel`.
  - **Rear-Axle Kinematics**: Pure Pursuit calculations are anchored to the rear axle for higher accuracy.
  - **Adaptive Lookahead**: Dynamically adjusts $L_{ld}$ between 4.0m and 8.0m based on current velocity.
  - **Speed Control**: Automatically scales linear velocity based on Cross-Track Error (CTE) and steering angle severity.
* **`navigation_utils.py`**: A centralized library of steering algorithms (`NavAlgos`) used by the follower node.
* **`config/`**: Externalized path definition allowing for track reconfiguration without code changes.

## 📐 Navigation Algorithms

### Pure Pursuit
The Pure Pursuit algorithm calculates the steering angle required to move the robot along a circular arc from its current position to a "lookahead" point on the path. It uses the following geometric relationship:

$$\delta = \arctan\left(\frac{2L\sin(\alpha)}{L_{ld}}\right)$$

* **$L$**: Vehicle wheelbase (modeled at 2.082m).
* **$\alpha$**: The heading error to the target point.
* **$L_{ld}$**: The lookahead distance.

<div align="center">
  <div style="background-color: white; 
              padding: 20px; 
              display: inline-block; 
              width: 600px; 
              border: 1px solid #ddd; 
              border-radius: 8px;">
    <img src="/nift_simulation/__doc/pure_pursuit.svg" style="width: 100%; height: auto;">
  </div>
</div>

## 🏎️ Speed & Steering Control
The controller implements an aggressive safety profile to prevent "skidding" or overshooting in simulation:
1. **CTE Scaling**: Speed is reduced as the vehicle drifts from the segment line ($speed\_factor = 1.0 - \frac{CTE}{1.5}$).
2. **Steer Scaling**: Speed is further reduced by up to **40%** during maximum lock turns to maintain stability.
3. **Clamping**: Steering is hardware-limited to $\pm0.2618$ radians ($\approx15^\circ$).

## 📍 Waypoint Management
Waypoints are loaded from `waypoints.yaml` as a flattened list of coordinates. The node performs a **quadratic intersection search** across the current and next path segments to find the optimal interpolated target point.

* **Goal Tolerance**: 1.0m (Euclidean distance to final point).
* **Segment Advancing**: The controller automatically advances to the next segment once a valid intersection point ($t_2$) is found on a future path segment.
* **Final Action**: Triggers `stop_robot()` and cancels the control timer upon reaching the final destination.

## 📺 Visualization
To debug the controller in real-time within RViz, the node publishes visualization markers:
* **Target Point**: A **RED SPHERE** on the `/waypoint_target_marker` topic representing the exact lookahead point $(tx, ty)$.