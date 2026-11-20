cmake_minimum_required(VERSION 3.8)
project(robot_nav)

cmake_policy(SET CMP0074 NEW)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
option(BUILD_PCD_TOOLS "Build legacy PCD map tools" ON)
if(BUILD_PCD_TOOLS)
  find_package(pcl_msgs REQUIRED)
  find_path(PCL_INCLUDE_DIR
    NAMES pcl/point_cloud.h
    PATHS
      ${CMAKE_SYSROOT}/usr/include/pcl-1.12
      /usr/include/pcl-1.12
    REQUIRED
  )
  set(PCL_INCLUDE_DIRS ${PCL_INCLUDE_DIR})
  set(PCL_LIBRARY_DIR ${CMAKE_SYSROOT}/usr/lib/aarch64-linux-gnu)
  set(PCL_LIBRARY_NAMES
    pcl_filters
    pcl_io
    pcl_sample_consensus
    pcl_search
    pcl_kdtree
    pcl_octree
    pcl_common
  )
  set(PCL_LIBRARIES)
  foreach(PCL_LIBRARY_NAME IN LISTS PCL_LIBRARY_NAMES)
    find_library(PCL_${PCL_LIBRARY_NAME}_LIBRARY
      NAMES ${PCL_LIBRARY_NAME}
      PATHS ${PCL_LIBRARY_DIR} /usr/lib/aarch64-linux-gnu
      REQUIRED
    )
    list(APPEND PCL_LIBRARIES ${PCL_${PCL_LIBRARY_NAME}_LIBRARY})
  endforeach()
  find_path(PCL_CONVERSIONS_INCLUDE_DIR
    NAMES pcl_conversions/pcl_conversions.h
    PATHS
      ${CMAKE_SYSROOT}/opt/ros/humble/include/pcl_conversions
      /opt/ros/humble/include/pcl_conversions
    REQUIRED
  )
endif()
find_package(Eigen3 REQUIRED)
find_package(libpointmatcher REQUIRED)

# Suppress conda rpath collision warning
set(CMAKE_SKIP_RPATH TRUE)

# libpointmatcher installs its headers under the ROS overlay; expose them globally
include_directories(${libpointmatcher_INCLUDE_DIRS})

# ament overlay headers (tf2_ros, sensor_msgs, etc.)
include_directories(
  ${tf2_ros_INCLUDE_DIRS}
  ${tf2_sensor_msgs_INCLUDE_DIRS}
)

if(BUILD_PCD_TOOLS)
  include_directories(${PCL_CONVERSIONS_INCLUDE_DIR})
endif()

if(BUILD_PCD_TOOLS)
  add_executable(pcd_map_node src/pcd_map/pcd_map_node.cpp)
  target_include_directories(pcd_map_node PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    ${PCL_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIRS}
  )
  target_link_libraries(pcd_map_node
    ${PCL_LIBRARIES}
    Eigen3::Eigen
  )
  ament_target_dependencies(pcd_map_node
    rclcpp sensor_msgs nav_msgs geometry_msgs tf2 tf2_ros tf2_sensor_msgs
  )

  add_executable(pcd_map_server_node src/pcd_map/pcd_map_server_node.cpp)
  target_include_directories(pcd_map_server_node PUBLIC
    ${PCL_INCLUDE_DIRS}
  )
  target_link_libraries(pcd_map_server_node
    ${PCL_LIBRARIES}
  )
  ament_target_dependencies(pcd_map_server_node
    rclcpp sensor_msgs pcl_msgs
  )
endif()

find_package(TBB REQUIRED)

add_executable(lio_slam_node src/lio/lio_slam_node.cpp)
target_include_directories(lio_slam_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/lio>
  ${EIGEN3_INCLUDE_DIRS}
  ${libpointmatcher_INCLUDE_DIRS}
)
target_link_libraries(lio_slam_node
  ${libpointmatcher_LIBRARIES}
  Eigen3::Eigen
  TBB::tbb
)
ament_target_dependencies(lio_slam_node
  rclcpp sensor_msgs nav_msgs std_msgs geometry_msgs tf2 tf2_ros
)

add_executable(odom_path_node src/odom_path/odom_path_node.cpp)
target_include_directories(odom_path_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(odom_path_node
  rclcpp nav_msgs geometry_msgs
)

add_executable(lio_ekf_node src/ekf_odom/lio_ekf_node.cpp)
target_include_directories(lio_ekf_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/ekf_odom>
  ${EIGEN3_INCLUDE_DIRS}
)
target_link_libraries(lio_ekf_node Eigen3::Eigen)
ament_target_dependencies(lio_ekf_node
  rclcpp nav_msgs std_msgs geometry_msgs tf2 tf2_ros
)

add_executable(sim_imu_bridge_node src/sim_imu_bridge/sim_imu_bridge_node.cpp)
ament_target_dependencies(sim_imu_bridge_node
  rclcpp sensor_msgs std_msgs
)

add_executable(map_localizer_node src/map_localizer/map_localizer_node.cpp)
target_link_libraries(map_localizer_node Eigen3::Eigen)
ament_target_dependencies(map_localizer_node
 rclcpp sensor_msgs nav_msgs std_msgs geometry_msgs tf2 tf2_ros
 std_srvs)

add_executable(map_point_inspector_node src/map_point_inspector/map_point_inspector_node.cpp)
ament_target_dependencies(map_point_inspector_node
  rclcpp nav_msgs geometry_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scan_matcher_2d test/test_scan_matcher_2d.cpp)
  target_link_libraries(test_scan_matcher_2d Eigen3::Eigen)
  ament_add_gtest(test_velocity_kf test/test_velocity_kf.cpp)
  target_link_libraries(test_velocity_kf Eigen3::Eigen)
  ament_add_gtest(test_lio_ekf test/test_lio_ekf.cpp)
  target_link_libraries(test_lio_ekf Eigen3::Eigen)
  ament_add_gtest(test_global_search test/test_global_search.cpp)
  target_link_libraries(test_global_search Eigen3::Eigen)
  ament_add_gtest(test_lio_deskew test/test_lio_deskew.cpp)
  target_include_directories(test_lio_deskew PRIVATE ${libpointmatcher_INCLUDE_DIRS})
  target_link_libraries(test_lio_deskew ${libpointmatcher_LIBRARIES} Eigen3::Eigen TBB::tbb)
  ament_target_dependencies(test_lio_deskew sensor_msgs)
endif()

set(ROBOT_NAV_EXECUTABLES lio_slam_node odom_path_node lio_ekf_node sim_imu_bridge_node map_localizer_node map_point_inspector_node)
if(BUILD_PCD_TOOLS)
  list(APPEND ROBOT_NAV_EXECUTABLES pcd_map_node pcd_map_server_node)
endif()

install(TARGETS ${ROBOT_NAV_EXECUTABLES}
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS scripts/relocalize_node.py scripts/pointcloud_to_laserscan_direct.py
  scripts/compute_path_to_goal.py scripts/localization_gate_node.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config maps scripts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
