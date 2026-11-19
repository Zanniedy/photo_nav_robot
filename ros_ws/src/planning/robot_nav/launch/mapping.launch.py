"""
mapping.launch.py
栅格建图：lio_ekf（接管 TF）+ slam_toolbox

前提：sim.launch.py 已在另一个终端运行，且关闭了 lio_slam 的 TF 输出。

正确启动顺序：
  # 终端1：启动仿真，lio_slam 不发 TF
  ros2 launch photo_nav_description sim.launch.py slam_publish_tf:=false

  # 终端2：启动建图，lio_ekf 发 TF
  ros2 launch robot_nav mapping.launch.py

重要：两个 launch 同时运行时，只能有一个节点发 lio_odom->base_footprint TF。
若两个都发，TF 会双源竞争导致 map frame 下机器人抖动。
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_share = get_package_share_directory('robot_nav')

    lio_ekf_config = os.path.join(nav_share, 'config', 'lio_ekf.yaml')
    slam_config    = os.path.join(nav_share, 'config', 'slam_toolbox.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')

    # EKF 接管 lio_odom->base_footprint TF，覆盖 yaml 里的 publish_tf: false
    lio_ekf = Node(
        package='robot_nav',
        executable='lio_ekf_node',
        name='lio_ekf_node',
        output='screen',
        parameters=[lio_ekf_config, {
            'use_sim_time': use_sim_time,
            'publish_tf':   True,
        }],
    )

    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[slam_config, {'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        lio_ekf,
        slam_toolbox,
    ])
