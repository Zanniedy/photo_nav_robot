import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_share = get_package_share_directory('robot_bringup')
    nav_share = get_package_share_directory('robot_nav')
    zhao_share = get_package_share_directory('zhao_lio_ros2')

    processing_launch = os.path.join(bringup_share, 'launch', 'processing.launch.py')
    nav2_launch = os.path.join(nav_share, 'launch', 'nav2.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('map', description='2D OccupancyGrid map.yaml 路径'),
        DeclareLaunchArgument('backend_map_path', description='Zhao-LIO 3D 地图包目录'),
        DeclareLaunchArgument(
            'calibration_file',
            default_value='~/max_robot/config/extrinsics_valid.yaml',
        ),
        DeclareLaunchArgument(
            'processing_config',
            default_value=os.path.join(bringup_share, 'config', 'zhao_lio.yaml'),
        ),
        DeclareLaunchArgument(
            'backend_config',
            default_value=os.path.join(zhao_share, 'config', 'backend.yaml'),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(processing_launch),
            launch_arguments={
                'enabled': 'true',
                'calibration_file': LaunchConfiguration('calibration_file'),
                'processing_config': LaunchConfiguration('processing_config'),
                'backend_config': LaunchConfiguration('backend_config'),
                'backend_mode': 'localization',
                'backend_map_path': LaunchConfiguration('backend_map_path'),
                'publish_tf': 'true',
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments={
                'use_sim_time': 'false',
                'map': LaunchConfiguration('map'),
                'safety_gate': 'true',
                'localization_state_topic': '/zhao_lio/backend/state',
                'launch_rviz': 'false',
            }.items(),
        ),
    ])
