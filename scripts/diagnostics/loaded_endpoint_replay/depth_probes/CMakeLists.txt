cmake_minimum_required(VERSION 3.16)
project(depth_transport_probes LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
add_executable(ros_depth_probe ../ros_depth_probe.cpp)
ament_target_dependencies(ros_depth_probe rclcpp sensor_msgs)

find_package(rcl REQUIRED)
add_library(depth_publish_probe SHARED ../depth_publish_probe.cpp)
ament_target_dependencies(depth_publish_probe rcl sensor_msgs)
target_link_libraries(depth_publish_probe ${CMAKE_DL_LIBS})
