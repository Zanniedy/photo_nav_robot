cmake_minimum_required(VERSION 3.16)
project(zhao_lio_pointcloud_preprocessor LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(zhao_lio_pointcloud_optimizer src/optimizer.cpp)
target_include_directories(zhao_lio_pointcloud_optimizer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(zhao_lio_pointcloud_optimizer sensor_msgs)

add_executable(zhao_lio_pointcloud_preprocessor_node src/node.cpp)
target_link_libraries(zhao_lio_pointcloud_preprocessor_node zhao_lio_pointcloud_optimizer)
ament_target_dependencies(zhao_lio_pointcloud_preprocessor_node rclcpp sensor_msgs)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS zhao_lio_pointcloud_optimizer zhao_lio_pointcloud_preprocessor_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_optimizer test/test_optimizer.cpp)
  target_link_libraries(test_optimizer zhao_lio_pointcloud_optimizer)
  ament_target_dependencies(test_optimizer sensor_msgs)
endif()

ament_export_include_directories(include)
ament_export_dependencies(sensor_msgs)
ament_export_libraries(zhao_lio_pointcloud_optimizer)
ament_package()
