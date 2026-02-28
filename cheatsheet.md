### 🚀 Useful NiFT Commands for ROS2

**Workspace Setup:$\\$** 
❗❗For this part specifically, you must run the command from the root of your workspace (eg: nift_ws)❗❗
```bash
# Build
colcon build --symlink-install                  # Full build
colcon build --packages-select nift_control     # If building specific packages only

# Source Environment
source install/setup.bash   # or .zsh

# Dependencies (Should be defined in package.xml for rosdep to locate)
rosdep update
rosdep install -i --from-path src --rosdistro humble -y

# Clean up (Run if some weird build errors appear)
rm -rf build/ install/ log/

# Making package
ros2 pkg create --build-type ament_python my_robot_controller --dependencies rclpy std_msgs
```

**Run Node:**
```bash
# Format
ros2 run [package_name] [node_name]

# Current executables (Can be found/added in setup.py)
ros2 run nift_control can_node
ros2 run nift_control can_node 1    # Manual Control Testing
ros2 run nift_control test_can_node
ros2 run nift_control planner_node  # Incomplete rn
ros2 run nift_gnss_beacon beacon_node
ros2 run nift_gnss_beacon gps_simulator
```

**Check Topic:**
```bash
# Format
ros2 topic list     # See all active topics
ros2 topic echo [topic_name]
rqt_graph           # Cool visual map for topics & nodes
ros2 run tf2_tools view_frames  # generate tf2 tree as pdf

# Current topics
ros2 topic echo /control
ros2 topic echo /to_can_bus
ros2 topic echo /gnss/vel
ros2 topic echo /gnss/fix
```