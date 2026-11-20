"""兼容入口：转发到当前 Zhao-LIO-X5 真机导航总入口。

历史版本的这个文件会启动旧 2D LIO、EKF、VIO 和 slam_toolbox，可能产生
多个并行定位源。当前导航统一使用 real_navigation.launch.py；保留这个
文件仅避免旧脚本因入口不存在而直接失败。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    nav_share = get_package_share_directory('robot_nav')
    bringup_share = get_package_share_directory('robot_bringup')
    zhao_share = get_package_share_directory('zhao_lio_ros2')
    real_navigation = os.path.join(nav_share, 'launch', 'real_navigation.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value=os.path.join(nav_share, 'maps', 'map_20261012_112835.yaml')),
        DeclareLaunchArgument('backend_map_path', default_value='~/zhao_lio_maps/package'),
        DeclareLaunchArgument(
            'calibration_file',
            default_value=os.path.join(bringup_share, 'config', 'extrinsics.example.yaml')),
        DeclareLaunchArgument(
            'driver_config',
            default_value=os.path.join(bringup_share, 'config', 'mid70.example.json')),
        DeclareLaunchArgument(
            'processing_config',
            default_value=os.path.join(bringup_share, 'config', 'zhao_lio.yaml')),
        DeclareLaunchArgument(
            'backend_config',
            default_value=os.path.join(zhao_share, 'config', 'backend.yaml')),
        DeclareLaunchArgument('launch_rviz', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(real_navigation),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'backend_map_path': LaunchConfiguration('backend_map_path'),
                'calibration_file': LaunchConfiguration('calibration_file'),
                'driver_config': LaunchConfiguration('driver_config'),
                'processing_config': LaunchConfiguration('processing_config'),
                'backend_config': LaunchConfiguration('backend_config'),
                'launch_rviz': LaunchConfiguration('launch_rviz'),
            }.items(),
        ),
    ])
