"""RDK X5 手机任务分拣系统常驻总入口（第 3 层手机触发入口）。

直接复用第 1 层底座 robot_bringup/mid70_hardware.launch.py（MID-70 + 底盘串口 +
单根静态外参 TF + /scan 投影），并在其上启动 mobile_gateway (:8765 WS + HTTP OTA)。
第 2 层建图会话和导航会话由 mobile_gateway 内部按命令码互斥拉起与回收，与笔记本+板载测试完全同源。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_gateway_node(context):
    gateway_config = os.path.expanduser(
        LaunchConfiguration('gateway_config').perform(context)
    )
    port = LaunchConfiguration('port').perform(context)
    maps_root = LaunchConfiguration('maps_root').perform(context)
    apk_path = LaunchConfiguration('apk_path').perform(context)
    enable_led = LaunchConfiguration('enable_led', default='true').perform(context).lower() == 'true'

    nodes = [
        Node(
            package='robot_remote',
            executable='mobile_gateway',
            name='mobile_gateway',
            output='screen',
            arguments=[
                '--config', gateway_config,
                '--port', port,
                '--maps-root', maps_root,
                '--apk-path', apk_path,
            ],
        ),
    ]
    if enable_led:
        try:
            led_share = get_package_share_directory('led_display')
            led_cfg = os.path.join(led_share, 'config', 'led.yaml')
            nodes.append(
                Node(
                    package='led_display',
                    executable='led_node',
                    name='led_display',
                    output='screen',
                    parameters=[led_cfg],
                )
            )
        except Exception:  # noqa: BLE001
            pass
    return nodes


def generate_launch_description():
    bringup_share = get_package_share_directory('robot_bringup')
    remote_share = get_package_share_directory('robot_remote')
    hardware_base_launch = os.path.join(bringup_share, 'launch', 'mid70_hardware.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument(
            'driver_config',
            default_value='~/max_robot/config/mid70.runtime.json',
        ),
        DeclareLaunchArgument(
            'calibration_file',
            default_value='~/max_robot/config/extrinsics_valid.yaml',
        ),
        DeclareLaunchArgument(
            'gateway_config',
            default_value=os.path.join(remote_share, 'config', 'gateway.yaml'),
        ),
        DeclareLaunchArgument('port', default_value='8765'),
        DeclareLaunchArgument('maps_root', default_value='~/max_robot/maps'),
        DeclareLaunchArgument('apk_path', default_value='~/max_robot/Max_robot.apk'),
        DeclareLaunchArgument('enable_led', default_value='true', choices=['true', 'false']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(hardware_base_launch),
            launch_arguments={
                'driver_config': LaunchConfiguration('driver_config'),
                'calibration_file': LaunchConfiguration('calibration_file'),
                'start_remote': 'false',
                'drive_cmd_vel': '/cmd_vel',
                'cmd_wz_closed_loop': 'true',
                'cmd_vx_adapt': 'false',
                'enable_scan_projection': 'true',
            }.items(),
        ),
        OpaqueFunction(function=_launch_gateway_node),
    ])
