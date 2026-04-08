cmake_minimum_required(VERSION 3.10)
project(shuttle_gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(diagnostic_msgs REQUIRED)

# Qt5 setup for the UI
find_package(Qt5 REQUIRED COMPONENTS Core Widgets)
set(CMAKE_AUTOMOC ON) # Crucial for Qt's Q_OBJECT macros
set(CMAKE_AUTOUIC ON)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# Build the shared library for the RViz plugin
add_library(shuttle_gazebo_rviz_plugins SHARED
  src/nav_panel.cpp
  include/shuttle_gazebo/nav_panel.hpp
  src/tf_monitor_panel.cpp
  include/shuttle_gazebo/tf_monitor_panel.hpp
  src/node_checker_panel.cpp
  include/shuttle_gazebo/node_checker_panel.hpp
)

target_include_directories(shuttle_gazebo_rviz_plugins PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(shuttle_gazebo_rviz_plugins
  rclcpp
  rviz_common
  std_srvs
  std_msgs
  pluginlib
  diagnostic_msgs
)
target_link_libraries(shuttle_gazebo_rviz_plugins Qt5::Widgets)

# Export the plugin XML so RViz can find it
pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

# Install directories
install(DIRECTORY
  config launch worlds
  DESTINATION share/${PROJECT_NAME}
)

# Install the python script
install(PROGRAMS
  src/initialpose_teleport.py
  src/waypoint_visualizer.py
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS shuttle_gazebo_rviz_plugins
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
