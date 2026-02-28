# NiFT Simulation - shuttle_navigation

This package contains the high-level autonomy logic for the NiFT shuttle. It translates target coordinates into steering and velocity commands using modular navigation algorithms designed for Ackermann-steering geometry.

## 🚀 Overview
The core of this package is the `waypoint_follower` node. Instead of using a generic navigation stack, this package implements custom control laws that account for the specific kinematic constraints of the NiFT platform. 

## 📂 Key Components
* **`waypoint_follower.py`**: The main control loop. It subscribes to `/odometry/local`, tracks progress through a predefined list of waypoints, and publishes `Twist` messages to the vehicle controller.
* **`navigation_utils.py`**: A centralized library of steering algorithms (`NavAlgos`) used by the follower node.
    * **Pure Pursuit**: A curvature-based steering law.
    * **Simple Goto**: A basic proportional heading controller.
* **`config/`**: (Future) YAML files for external waypoint lists and PID gain tuning.

## 📐 Navigation Algorithms

### Pure Pursuit
The Pure Pursuit algorithm calculates the steering angle required to move the robot along a circular arc from its current position to a "lookahead" point on the path. It uses the following geometric relationship:

$$\delta = \arctan\left(\frac{2L\sin(\alpha)}{L_{ld}}\right)$$

* **$L$**: Vehicle wheelbase (modeled at 1.0m).
* **$\alpha$**: The heading error to the target point.
* **$L_{ld}$**: The lookahead distance.

### Simple Goto
A proportional control strategy that calculates the bearing to the target and directs the steering toward it. While simpler, it is less effective at high-curvature turns compared to Pure Pursuit.

## 📍 Waypoint Management
Current waypoints are defined as a list of $[x, y]$ coordinates within the node. The shuttle monitors its Euclidean distance to the active waypoint; once within the `goal_tolerance` (1.0m), it sequences to the next target until the final point is reached, at which point it triggers a `stop_robot()` command.