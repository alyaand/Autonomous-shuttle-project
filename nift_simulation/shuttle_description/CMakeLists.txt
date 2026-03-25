cmake_minimum_required(VERSION 3.10)
project(shuttle_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(backward_ros REQUIRED)

install(
  DIRECTORY description launch config rviz meshes
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
