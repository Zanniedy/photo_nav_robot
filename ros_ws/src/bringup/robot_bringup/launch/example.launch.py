import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('robot_bringup'), 'config', 'input.yaml')
    return LaunchDescription([
        Node(package='robot_input', executable='sample_source', output='screen'),
        Node(package='robot_input', executable='input_node', name='robot_input',
             output='screen', parameters=[config, {
                 'lidar_format': 'pointcloud2',
                 'imu_topic': '/example/raw/imu',
                 'lidar_topic': '/example/raw/lidar',
             }]),
        Node(package='robot_remote', executable='remote_node', output='screen'),
    ])
