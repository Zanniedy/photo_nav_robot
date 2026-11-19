import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_share = get_package_share_directory('robot_nav')
    preprocessor_share = get_package_share_directory('zhao_lio_pointcloud_preprocessor')
    lio_share = get_package_share_directory('zhao_lio_ros2')
    replay_share = os.path.join(preprocessor_share, 'launch', 'replay_mapping.launch.py')
    optimizer_config = os.path.join(
        nav_share, 'config', 'pointcloud_optimizer_nodownsample.yaml')
    rviz_config = os.path.join(nav_share, 'config', 'mapconversion.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('bag'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('resolution', default_value='0.05'),
        DeclareLaunchArgument('max_range', default_value='20.0'),
        DeclareLaunchArgument('max_update_range', default_value='8.0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(replay_share),
            launch_arguments={
                'bag': LaunchConfiguration('bag'),
                'rate': LaunchConfiguration('rate'),
                'rviz': 'false',
                'dynamic_filter': 'false',
                'lio_config': os.path.join(lio_share, 'config', 'mid70_x5_visual.yaml'),
                'optimizer_config': optimizer_config,
                'publish_calibrated_tf': 'true',
                'publish_base_tf': 'true',
            }.items(),
        ),
        Node(
            package='pointcloud_octomap_bridge',
            executable='pointcloud_octomap_bridge_node',
            name='pointcloud_octomap_bridge',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'input_topic': '/zhao_lio_x5/points/optimized',
                'output_topic': '/octomap_binary',
                'world_frame': 'lio_odom',
                'resolution': LaunchConfiguration('resolution'),
                'min_range': 0.30,
                'max_range': LaunchConfiguration('max_range'),
                'max_update_range': LaunchConfiguration('max_update_range'),
                'publish_period': 1.0,
                'tf_timeout': 0.20,
            }],
        ),
        Node(
            package='mapconversion',
            executable='map_conversion_oct_node',
            name='map_conversion',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'map_frame': 'lio_odom',
                'map_position_z': 0.0,
                'minimum_z': 0.25,
                'minimum_occupancy': 10,
                'partial_map_updates': False,
                'subscriber_qos_reliable': True,
                'subscriber_qos_transient_local': True,
                'publisher_qos_reliable': True,
                'publisher_qos_transient_local': True,
            }],
            remappings=[('octomap', '/octomap_binary')],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_mapconversion',
            output='screen',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
