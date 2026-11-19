"""真机安全导航总入口。

启动后默认流程：
  1. MID-70、Zhao-LIO 前端和 3D 后端启动；
  2. 后端默认 LOST，使用地图包中的 3D keyframe + ScanContext 重定位；
  3. 3D 配准通过后才启动 Nav2，并放行 cmd_vel。

第一轮测试建议只使用很近的 goal，确认急停和停车逻辑后再扩大范围。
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
    hardware_launch = os.path.join(bringup_share, 'launch', 'mid70.launch.py')
    processing_launch = os.path.join(bringup_share, 'launch', 'processing.launch.py')
    nav2_launch = os.path.join(nav_share, 'launch', 'nav2.launch.py')

    map_path = LaunchConfiguration('map')
    launch_rviz = LaunchConfiguration('launch_rviz')
    driver_config = LaunchConfiguration('driver_config')
    calibration_file = LaunchConfiguration('calibration_file')
    processing_config = LaunchConfiguration('processing_config')
    backend_config = LaunchConfiguration('backend_config')
    backend_map_path = LaunchConfiguration('backend_map_path')

    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(hardware_launch),
        launch_arguments={
            'driver_config': driver_config,
            'start_lidar': 'true',
            'start_bridge': 'true',
            'confirm_chassis_io': 'true',
            'drive_cmd_vel': '/cmd_vel',
        }.items(),
    )
    processing = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(processing_launch),
        launch_arguments={
            'enabled': 'true',
            'calibration_file': calibration_file,
            'processing_config': processing_config,
            'backend_config': backend_config,
            'backend_mode': 'localization',
            'backend_map_path': backend_map_path,
            'publish_tf': 'true',
        }.items(),
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch),
        launch_arguments={
            'use_sim_time': 'false',
            'map': map_path,
            'localizer': 'backend3d',
            'safety_gate': 'true',
            'localization_state_topic': '/zhao_lio/backend/state',
            'launch_rviz': launch_rviz,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(nav_share, 'maps', 'map_20261012_112835.yaml'),
            description='仅供 Nav2 规划代价地图使用的 2D OccupancyGrid yaml；3D 定位不读取它',
        ),
        DeclareLaunchArgument('driver_config',
                              default_value=os.path.join(bringup_share, 'config', 'mid70.example.json')),
        DeclareLaunchArgument('calibration_file',
                              default_value=os.path.join(bringup_share, 'config', 'extrinsics.example.yaml'),
                              description='必须替换为 valid: true 的 MID-70 外参'),
        DeclareLaunchArgument('processing_config',
                              default_value=os.path.join(bringup_share, 'config', 'zhao_lio.yaml')),
        DeclareLaunchArgument('backend_config',
                              default_value=os.path.join(zhao_share, 'config', 'backend.yaml')),
        DeclareLaunchArgument('backend_map_path', default_value='~/zhao_lio_maps/package',
                              description='Zhao-LIO 3D 地图包目录，需包含 keyframes.txt/clouds.bin/map.pcd'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        hardware,
        processing,
        navigation,
    ])
