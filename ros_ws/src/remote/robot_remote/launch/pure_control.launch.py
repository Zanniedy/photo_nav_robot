"""RDK X5 纯底盘遥控启动入口（不启动激光雷达与 SLAM，仅启动串口底盘桥 + 手机任务网关）。"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bridge_share = get_package_share_directory('robot_bridge')
    remote_share = get_package_share_directory('robot_remote')

    return LaunchDescription([
        DeclareLaunchArgument(
            'bridge_config',
            default_value=os.path.join(bridge_share, 'config', 'serial.yaml'),
        ),
        DeclareLaunchArgument(
            'gateway_config',
            default_value=os.path.join(remote_share, 'config', 'gateway.yaml'),
        ),
        DeclareLaunchArgument('port', default_value='8765'),
        DeclareLaunchArgument('maps_root', default_value='~/max_robot/maps'),
        DeclareLaunchArgument('apk_path', default_value='~/max_robot/Max_robot.apk'),
        Node(
            package='robot_bridge',
            executable='robot_bridge_node',
            name='robot_bridge_node',
            output='screen',
            parameters=[{
                'config_path': LaunchConfiguration('bridge_config'),
                'use_sim_time': False,
                'cmd_wz_closed_loop': False,
                'cmd_vx_adapt': False,
            }],
            remappings=[('cmd_vel', '/cmd_vel')],
        ),
        Node(
            package='robot_remote',
            executable='mobile_gateway',
            name='mobile_gateway',
            output='screen',
            arguments=[
                '--config', LaunchConfiguration('gateway_config'),
                '--port', LaunchConfiguration('port'),
                '--maps-root', LaunchConfiguration('maps_root'),
                '--apk-path', LaunchConfiguration('apk_path'),
            ],
        ),
    ])
