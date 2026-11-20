"""MID-70、IMU 输入和底盘串口的独立真机入口。

该 launch 不启动 Zhao-LIO、Nav2 或定位闸门；定位/导航由
robot_nav/relocalization.launch.py 在另一个终端启动。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_share = get_package_share_directory('robot_bringup')
    hardware_launch = os.path.join(bringup_share, 'launch', 'mid70.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument(
            'driver_config',
            default_value='~/max_robot/config/mid70.runtime.json',
            description='真实 MID-70 配置，必须只启用一个 broadcast_code',
        ),
        DeclareLaunchArgument(
            'input_config',
            default_value=os.path.join(bringup_share, 'config', 'input.yaml'),
        ),
        DeclareLaunchArgument('bridge_config', default_value=''),
        DeclareLaunchArgument('start_remote', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('drive_cmd_vel', default_value='/cmd_vel'),
        DeclareLaunchArgument('cmd_wz_closed_loop', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('cmd_vx_adapt', default_value='false', choices=['true', 'false']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(hardware_launch),
            launch_arguments={
                'input_config': LaunchConfiguration('input_config'),
                'driver_config': LaunchConfiguration('driver_config'),
                'bridge_config': LaunchConfiguration('bridge_config'),
                'start_lidar': 'true',
                'start_bridge': 'true',
                'start_remote': LaunchConfiguration('start_remote'),
                'confirm_chassis_io': 'true',
                'drive_cmd_vel': LaunchConfiguration('drive_cmd_vel'),
                'cmd_wz_closed_loop': LaunchConfiguration('cmd_wz_closed_loop'),
                'cmd_vx_adapt': LaunchConfiguration('cmd_vx_adapt'),
            }.items(),
        ),
    ])
