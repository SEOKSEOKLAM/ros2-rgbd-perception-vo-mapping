cmake_minimum_required(VERSION 3.16)
project(rgbd_vo_ros)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rgbd_vo_core REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(rgbd_vo_node src/rgbd_vo_node.cpp)
ament_target_dependencies(rgbd_vo_node rclcpp sensor_msgs nav_msgs geometry_msgs diagnostic_msgs
  cv_bridge message_filters tf2_ros)
target_link_libraries(rgbd_vo_node ${OpenCV_LIBS} rgbd_vo_core::rgbd_vo_core)

add_executable(tum_rgbd_publisher src/tum_rgbd_publisher.cpp)
ament_target_dependencies(tum_rgbd_publisher rclcpp sensor_msgs cv_bridge)
target_link_libraries(tum_rgbd_publisher ${OpenCV_LIBS} rgbd_vo_core::rgbd_vo_core)

install(TARGETS rgbd_vo_node tum_rgbd_publisher DESTINATION lib/${PROJECT_NAME})
ament_package()
