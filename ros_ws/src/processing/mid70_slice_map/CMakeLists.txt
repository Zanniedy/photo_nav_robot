cmake_minimum_required(VERSION 3.8)
project(mid70_slice_map)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_AUTOMOC ON)

if(NOT DEFINED yaml-cpp_DIR AND EXISTS /usr/lib/x86_64-linux-gnu/cmake/yaml-cpp)
  set(yaml-cpp_DIR /usr/lib/x86_64-linux-gnu/cmake/yaml-cpp)
endif()

find_package(ament_cmake REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(rclcpp REQUIRED)
find_package(rviz_common REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(slice_map_node src/slice_map_node.cpp)
ament_target_dependencies(slice_map_node
  nav_msgs rclcpp sensor_msgs std_msgs)

add_library(mid70_slice_map_panel SHARED
  include/mid70_slice_map/slice_panel.hpp
  src/slice_panel.cpp)
target_include_directories(mid70_slice_map_panel PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(mid70_slice_map_panel Qt5::Widgets)
ament_target_dependencies(mid70_slice_map_panel
  pluginlib rclcpp rviz_common std_msgs)

pluginlib_export_plugin_description_file(rviz_common mid70_slice_map_plugin.xml)

install(TARGETS slice_map_node
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS mid70_slice_map_panel
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES mid70_slice_map_plugin.xml DESTINATION share/${PROJECT_NAME})
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})

ament_package()
