cmake_minimum_required(VERSION 3.16)
project(robot_planner_mpc)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O3 -Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(robot_planner_mpc_core SHARED
  src/grid_esdf_map.cpp
  src/track_skeleton.cpp
  src/astar_planner.cpp
  src/minco_s2.cpp
  src/mpc_controller.cpp
)
target_include_directories(robot_planner_mpc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(robot_planner_mpc_core PUBLIC Eigen3::Eigen)

add_executable(planner_mpc_node src/planner_mpc_node.cpp)
target_link_libraries(planner_mpc_node robot_planner_mpc_core)
ament_target_dependencies(planner_mpc_node
  rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs tf2 tf2_ros
)

install(TARGETS robot_planner_mpc_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS planner_mpc_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_esdf test/test_esdf.cpp)
  target_link_libraries(test_esdf robot_planner_mpc_core)

  ament_add_gtest(test_astar test/test_astar.cpp)
  target_link_libraries(test_astar robot_planner_mpc_core)

  ament_add_gtest(test_minco_s2 test/test_minco_s2.cpp)
  target_link_libraries(test_minco_s2 robot_planner_mpc_core)

  ament_add_gtest(test_mpc test/test_mpc.cpp)
  target_link_libraries(test_mpc robot_planner_mpc_core)

  ament_add_gtest(test_recovery test/test_recovery.cpp)
  target_link_libraries(test_recovery robot_planner_mpc_core)

  ament_add_gtest(test_track test/test_track.cpp)
  target_link_libraries(test_track robot_planner_mpc_core)
endif()

ament_package()
