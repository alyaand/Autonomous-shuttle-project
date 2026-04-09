# nift_waypoint

A ROS2 path planning node that uses Lanelet2 HD maps to generate driveable waypoints for autonomous vehicles. Given a goal pose, it finds the shortest feasible route on the lanelet graph, checks vehicle turning radius constraints, and publishes a smooth path.

---

## Dependencies

- ROS2 Humble
- `lanelet2`
- `tf2_ros`, `rclpy`
- ROS2 message packages: `sensor_msgs`, `geometry_msgs`, `nav_msgs`, `std_msgs`, `visualization_msgs`

---

## Prepare: Install Lanelet2

Lanelet2 is not available via `apt` for ROS2 Humble by default. Install it using the following:

```bash
sudo apt update
sudo apt install ros-humble-lanelet2
```

If the apt package is not available on your system, build from source:

```bash
cd ~/ros2_ws/src
git clone https://github.com/fzi-forschungszentrum-informatik/Lanelet2.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select lanelet2
```

Verify the installation:

```bash
python3 -c "import lanelet2; print('lanelet2 OK')"
```

---

## Build & Launch

```bash
colcon build --symlink-install
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch shuttle_gazebo launch_all.launch.py
```

---

## Subscribed Topics

| Topic | Type | Description |
|---|---|---|
| `/gnss/fix` | `sensor_msgs/NavSatFix` | GPS position (configurable via `fix_topic`) |
| `/ackermann_like_controller/odom` | `nav_msgs/Odometry` | Vehicle odometry (configurable via `odom_topic`) |
| `/goal_pose` | `geometry_msgs/PoseStamped` | Planning goal |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | Manual start position override |
| `/force_offroad` | `std_msgs/Bool` | Force direct bezier path mode (see below) |

## Published Topics

| Topic | Type | Description |
|---|---|---|
| `/planned_path` | `nav_msgs/Path` | Planned waypoint path |
| `/navigation_waypoints` | `visualization_msgs/MarkerArray` | Route visualization with chevrons |
| `/lanelet_map_markers` | `visualization_msgs/MarkerArray` | Full HD map visualization |
| `/start_goal_markers` | `visualization_msgs/MarkerArray` | Start and goal position markers |

---

## Runtime Commands

### Force Offroad Mode

Bypasses lanelet-based routing and uses a direct bezier curve from start to goal. Useful when the vehicle is off the map or in an unmapped area.

```bash
# Enable force offroad
ros2 topic pub --once /force_offroad std_msgs/msg/Bool '{data: true}'

# Disable (return to automatic threshold-based mode)
ros2 topic pub --once /force_offroad std_msgs/msg/Bool '{data: false}'
```

> Auto offroad triggers when the vehicle is more than `offroad_distance_threshold_m` (default: 15.0 m) from any lanelet.

### Set a Goal

Press 'G' inside RViz to set up the Goal position.


---

## Parameters

All parameters can be set at launch via `ros2 launch ... param_name:=value`.

### Map

| Parameter | Default | Description |
|---|---|---|
| `map_file` | `""` **(required)** | Path to the Lanelet2 `.osm` map file |
| `map_origin_lat` | `42.3005` | GPS latitude of the map origin (UTM projection) |
| `map_origin_lon` | `-83.6987` | GPS longitude of the map origin |
| `map_publish_period_s` | `1.0` | How often to republish the map markers (seconds) |

### Input Topics

| Parameter | Default | Description |
|---|---|---|
| `fix_topic` | `/gnss/fix` | GNSS topic name |
| `odom_topic` | `/ackermann_like_controller/odom` | Odometry topic name |

### Vehicle Kinematics

| Parameter | Default | Description |
|---|---|---|
| `vehicle_wheelbase_m` | `2.082` | Vehicle wheelbase in meters |
| `vehicle_max_steering_angle_rad` | `0.2618` (~15°) | Maximum steering angle in radians |

These two values determine the minimum turning radius:
`min_radius = wheelbase / tan(max_steering_angle)`

### Path Planning

| Parameter | Default | Description |
|---|---|---|
| `planning_min_turn_radius_margin` | `1.10` | Safety margin multiplier on min turn radius for planning (>1 = more conservative) |
| `relaxed_turn_radius_margin` | `0.85` | Relaxed margin used when no strict-feasible route exists (<1 = more permissive) |
| `curvature_check_point_step` | `3` | Step size when checking path curvature feasibility |
| `max_candidate_routes` | `40` | Max alternative routes to evaluate |
| `max_search_expansions` | `3000` | Max Dijkstra expansions during route search |
| `allow_lane_changes_in_search` | `false` | Whether to allow lane changes during routing |
| `offroad_distance_threshold_m` | `15.0` | Distance from lanelets that triggers automatic offroad bezier mode |

### Path Output

| Parameter | Default | Description |
|---|---|---|
| `path_downsample_stride` | `5` | Publish every Nth waypoint (1 = all points, higher = fewer waypoints) |
| `bridge_bezier_pts` | `8` | Number of interpolation points for bezier entry/exit segments |
| `auto_align_to_first_fix` | `true` | Auto-align map display to first GPS fix |
