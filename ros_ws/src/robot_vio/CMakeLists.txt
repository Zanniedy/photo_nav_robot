cmake_minimum_required(VERSION 3.8)
project(robot_vio)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wno-deprecated-copy -Wno-unused-parameter)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio video calib3d)
find_package(GTSAM REQUIRED)
find_package(yaml-cpp REQUIRED)
# IncrementalFixedLagSmoother 在 gtsam_unstable 里，ros-humble-gtsam 没导出成 target
find_library(GTSAM_UNSTABLE_LIB gtsam_unstable REQUIRED)

add_executable(fusion_odom_node src/fusion_odom_node.cpp)
target_include_directories(fusion_odom_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src ${OpenCV_INCLUDE_DIRS})
target_link_libraries(fusion_odom_node gtsam ${GTSAM_UNSTABLE_LIB} ${OpenCV_LIBS} yaml-cpp)
ament_target_dependencies(fusion_odom_node rclcpp nav_msgs sensor_msgs std_msgs std_srvs geometry_msgs tf2_ros)

# 离线回放（record_vio_data.py + bag_to_csv.py 的数据）
add_executable(vio_replay src/vio_replay.cpp)
target_include_directories(vio_replay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vio_replay gtsam ${GTSAM_UNSTABLE_LIB} ${OpenCV_LIBS} yaml-cpp)

install(TARGETS fusion_odom_node vio_replay DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_vio_estimator test/test_estimator.cpp TIMEOUT 300)
  target_include_directories(test_vio_estimator PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_vio_estimator gtsam ${GTSAM_UNSTABLE_LIB} ${OpenCV_LIBS})
endif()

ament_package()
