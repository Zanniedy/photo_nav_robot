import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('robot_bringup')
    zhao_share = get_package_share_directory('zhao_lio_ros2')
    mapper_share = get_package_share_directory('map_3d_to_2d')
    processing_launch = os.path.join(bringup_share, 'launch', 'processing.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument(
            'staging_dir',
            default_value='~/max_robot/maps/_staging',
            description='在线建图临时输出目录',
        ),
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
        DeclareLaunchArgument('map_publish_period', default_value='2.5'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(processing_launch),
            launch_arguments={
                'enabled': 'true',
                'calibration_file': LaunchConfiguration('calibration_file'),
                'processing_config': LaunchConfiguration('processing_config'),
                'backend_config': LaunchConfiguration('backend_config'),
                'backend_mode': 'mapping',
                'backend_save_dir': LaunchConfiguration('staging_dir'),
                'map_publish_period': LaunchConfiguration('map_publish_period'),
                'publish_tf': 'true',
            }.items(),
        ),
        Node(
            package='map_3d_to_2d',
            executable='mapper',
            name='map_3d_to_2d',
            output='screen',
            parameters=[
                os.path.join(mapper_share, 'config', 'params.yaml'),
                {'use_sim_time': False},
            ],
        ),
    ])
