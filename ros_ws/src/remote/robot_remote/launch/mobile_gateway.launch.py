"""RDK X5 手机任务分拣系统常驻总入口。

仅拉起一次硬件层（MID-70 + 底盘串口 + 静态外参 TF + /scan 投影）与 mobile_gateway 服务。
建图会话和导航会话由 mobile_gateway 内部按手机命令码互斥拉起与回收，不重复打开串口/雷达。
"""
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_support_and_gateway(context):
    calibration_file = os.path.expanduser(
        LaunchConfiguration('calibration_file').perform(context)
    )
    gateway_config = os.path.expanduser(
        LaunchConfiguration('gateway_config').perform(context)
    )
    port = LaunchConfiguration('port').perform(context)
    maps_root = LaunchConfiguration('maps_root').perform(context)
    apk_path = LaunchConfiguration('apk_path').perform(context)

    with open(calibration_file, encoding='utf-8') as stream:
        calibration = yaml.safe_load(stream)['calibration']
    translation = calibration['translation_m']
    quaternion = calibration['quaternion_xyzw']

    return [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_footprint_to_base_link',
            arguments=['0', '0', '0.9', '0', '0', '0', '1', 'base_footprint', 'base_link'],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_imu_link',
            arguments=['0', '0', '0', '0', '0', '0', '1', 'base_link', 'imu_link'],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_link_to_mid70_link',
            arguments=[
                *(str(v) for v in translation),
                *(str(v) for v in quaternion),
                'imu_link',
                'mid70_link',
            ],
            output='screen',
        ),
        Node(
            package='robot_nav',
            executable='pointcloud_to_laserscan_direct.py',
            name='mid70_scan_projection',
            output='screen',
            parameters=[{
                'input_topic': '/input/lidar',
                'output_topic': '/scan',
                'min_range': 0.25,
                'max_range': 12.0,
                'min_height': -1.5,
                'max_height': 1.5,
            }],
        ),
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


def generate_launch_description():
    bringup_share = get_package_share_directory('robot_bringup')
    remote_share = get_package_share_directory('robot_remote')
    hardware_launch = os.path.join(bringup_share, 'launch', 'mid70.launch.py')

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
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(hardware_launch),
            launch_arguments={
                'driver_config': LaunchConfiguration('driver_config'),
                'start_lidar': 'true',
                'start_bridge': 'true',
                'start_remote': 'false',
                'confirm_chassis_io': 'true',
                'drive_cmd_vel': '/cmd_vel',
                'cmd_wz_closed_loop': 'false',
                'cmd_vx_adapt': 'false',
            }.items(),
        ),
        OpaqueFunction(function=_launch_support_and_gateway),
    ])
