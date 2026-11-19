from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('dynablox_ros2'))
    replay = Path(get_package_share_directory('zhao_lio_pointcloud_preprocessor'))
    return LaunchDescription([
        DeclareLaunchArgument('bag', default_value='/home/lsy/cs_project/robot/experiments/mid70_bag_20261116_195353'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(
            package='dynablox_ros2', executable='dynablox_node', name='dynablox',
            parameters=[str(share / 'config' / 'mid70.yaml')], output='screen',
        ),
        Node(
            package='rviz2', executable='rviz2', name='rviz_dynablox',
            arguments=['-d', str(share / 'rviz' / 'dynablox.rviz')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')), output='screen',
        ),
        TimerAction(period=5.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(replay / 'launch' / 'replay_mapping.launch.py')),
            launch_arguments={'bag': LaunchConfiguration('bag'), 'rate': LaunchConfiguration('rate'),
                              'rviz': 'false', 'dynamic_filter': 'false'}.items(),
        )]),
    ])
