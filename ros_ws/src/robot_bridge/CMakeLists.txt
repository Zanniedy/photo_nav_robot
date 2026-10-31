cmake_minimum_required(VERSION 3.8)
project(robot_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_SKIP_RPATH TRUE)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)
find_package(yaml-cpp REQUIRED)

add_executable(robot_bridge_node
  src/robot_bridge_node.cpp
)

target_include_directories(robot_bridge_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${Boost_INCLUDE_DIRS}
)

target_link_libraries(robot_bridge_node
  ${Boost_LIBRARIES}
  ${YAML_CPP_LIBRARIES}
)

ament_target_dependencies(robot_bridge_node
  rclcpp
  geometry_msgs
  std_msgs
  nav_msgs
  sensor_msgs
  rcl_interfaces
  ament_index_cpp
)

# IMU 纯积分里程计：/robot/imu → /imu_odom
add_executable(imu_odom_node src/imu_odom_node.cpp)
target_include_directories(imu_odom_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
ament_target_dependencies(imu_odom_node rclcpp nav_msgs sensor_msgs std_msgs std_srvs)

# 微空 MicoVIO（MicoLink 串口）→ /vio_odom
add_executable(vio_node src/vio_node.cpp)
target_include_directories(vio_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
ament_target_dependencies(vio_node rclcpp nav_msgs std_msgs)

install(TARGETS robot_bridge_node imu_odom_node vio_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cmd_control test/test_cmd_control.cpp)
  target_include_directories(test_cmd_control PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  ament_add_gtest(test_imu test/test_imu.cpp)
  target_include_directories(test_imu PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  ament_add_gtest(test_micolink test/test_micolink.cpp)
  target_include_directories(test_micolink PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
endif()

ament_package()
