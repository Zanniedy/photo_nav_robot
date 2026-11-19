cmake_minimum_required(VERSION 3.8)
project(pointcloud_octomap_bridge)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(octomap REQUIRED)
find_package(octomap_msgs REQUIRED)

add_executable(pointcloud_octomap_bridge_node src/pointcloud_octomap_bridge_node.cpp)
target_link_libraries(pointcloud_octomap_bridge_node ${OCTOMAP_LIBRARIES})
target_include_directories(pointcloud_octomap_bridge_node PRIVATE ${OCTOMAP_INCLUDE_DIRS})
ament_target_dependencies(pointcloud_octomap_bridge_node
  rclcpp sensor_msgs tf2 tf2_ros octomap_msgs)

install(TARGETS pointcloud_octomap_bridge_node DESTINATION lib/${PROJECT_NAME})

ament_package()
