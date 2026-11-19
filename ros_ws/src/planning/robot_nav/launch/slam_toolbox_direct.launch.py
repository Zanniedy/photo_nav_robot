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
    replay_share = os.path.join(preprocessor_share, 'launch', 'replay_mapping.launch.py')
    lio_share = get_package_share_directory('zhao_lio_ros2')
    optimizer_config = os.path.join(
        nav_share, 'config', 'pointcloud_optimizer_nodownsample.yaml')
    slam_config = os.path.join(nav_share, 'config', 'slam_toolbox_direct.yaml')
    rviz_config = os.path.join(nav_share, 'config', 'slam_toolbox_direct.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('bag'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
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
            package='robot_nav',
            executable='pointcloud_to_laserscan_direct.py',
            name='direct_pointcloud_to_laserscan',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'input_topic': '/zhao_lio_x5/points/optimized',
                'output_topic': '/scan_direct',
                'angle_increment': 0.00174532925,
                'min_height': -1.5,
                'max_height': 1.5,
            }],
        ),
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_config, {'use_sim_time': True}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_slam_toolbox_direct',
            output='screen',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
