cmake_minimum_required(VERSION 3.8)
project(robot_topo_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pluginlib REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

add_library(robot_topo_core STATIC src/graph.cpp)
set_target_properties(robot_topo_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(robot_topo_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS})
target_link_libraries(robot_topo_core ${OpenCV_LIBS})

add_library(robot_topo_planner SHARED src/topo_planner.cpp)
target_link_libraries(robot_topo_planner robot_topo_core)
ament_target_dependencies(robot_topo_planner
  rclcpp rclcpp_lifecycle nav2_core nav2_costmap_2d nav_msgs geometry_msgs tf2_ros pluginlib)
pluginlib_export_plugin_description_file(nav2_core global_planner_plugin.xml)

install(TARGETS robot_topo_core robot_topo_planner
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
  ament_add_gtest(test_topo_graph test/test_graph.cpp)
  target_link_libraries(test_topo_graph robot_topo_core)
  ament_add_gtest(test_topo_plugin test/test_plugin.cpp)
  ament_target_dependencies(test_topo_plugin nav2_core pluginlib)
  add_executable(topo_map_benchmark test/map_benchmark.cpp)
  target_link_libraries(topo_map_benchmark robot_topo_core ${OpenCV_LIBS})
endif()

ament_export_include_directories(include)
ament_export_libraries(robot_topo_planner)
ament_export_dependencies(nav2_core nav2_costmap_2d nav_msgs geometry_msgs rclcpp rclcpp_lifecycle tf2_ros pluginlib)
ament_package()
