"""MID-70、IMU 输入、底盘串口、单根静态外参 TF 与 /scan 投影的统一常驻底座入口。

笔记本+板载测试与手机网关模式均以本文件为唯一第 1 层底座；第 2 层建图会话
(robot_remote/mapping_session.launch.py) 与重定位导航会话
(robot_nav/relocalization.launch.py) 在此底座之上互斥运行，不再重复打开硬件或发布静态 TF。
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def load_validated_extrinsics(path: str) -> tuple[list[float], list[float]]:
    expanded = os.path.expanduser(path)
    with open(expanded, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, dict) or not isinstance(document.get('calibration'), dict):
        raise ValueError('calibration mapping is required')
    calibration = document['calibration']
    if calibration.get('valid') is not True:
        raise ValueError('extrinsics are not calibrated; hardware TF stays disabled')
    if (calibration.get('parent_frame') != 'imu_link'
            or calibration.get('child_frame') != 'mid70_link'):
        raise ValueError('extrinsics must map mid70_link into imu_link')
    if calibration.get('convention') != 'p_imu = R_imu_lidar * p_lidar + t_imu_lidar':
        raise ValueError('unexpected extrinsic transform convention')
    translation = calibration.get('translation_m')
    quaternion = calibration.get('quaternion_xyzw')
    if not isinstance(translation, list) or len(translation) != 3:
        raise ValueError('translation_m needs three values')
    if not isinstance(quaternion, list) or len(quaternion) != 4:
        raise ValueError('quaternion_xyzw needs four values')
    if not all(type(v) in (int, float) and math.isfinite(v) for v in translation + quaternion):
        raise ValueError('extrinsics must be finite numeric values')
    if abs(sum(v * v for v in quaternion) - 1.0) > 1e-6:
        raise ValueError('quaternion must be normalized')
    return [float(v) for v in translation], [float(v) for v in quaternion]


def build_hardware_support_nodes(context):
    calibration_file = LaunchConfiguration(
        'calibration_file', default='~/max_robot/config/extrinsics_valid.yaml'
    ).perform(context)
    enable_scan = (
        LaunchConfiguration('enable_scan_projection', default='true')
        .perform(context)
        .lower()
        == 'true'
    )
    translation, quaternion = load_validated_extrinsics(calibration_file)

    nodes = [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_link_to_base_link',
            arguments=['0', '0', '0', '0', '0', '0', '1', 'imu_link', 'base_link'],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_base_footprint',
            arguments=['0', '0', '-0.9', '0', '0', '0', '1', 'base_link', 'base_footprint'],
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
    ]
    if enable_scan:
        nodes.append(
            Node(
                package='robot_nav',
                executable='pointcloud_to_laserscan_direct.py',
                name='mid70_scan_projection',
                output='screen',
                parameters=[{
                    'input_topic': '/input/lidar',
                    'output_topic': '/scan',
                    'output_frame': 'base_link',
                    'extrinsic_translation': translation,
                    'extrinsic_quaternion_xyzw': quaternion,
                    'angle_increment': math.radians(0.5),
                    'min_range': 0.30,
                    'max_range': 10.0,
                    'min_height': 0.18,
                    'max_height': 1.40,
                }],
            )
        )
    return nodes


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
            'calibration_file',
            default_value='~/max_robot/config/extrinsics_valid.yaml',
            description='已标定的 imu_link -> mid70_link 外参文件',
        ),
        DeclareLaunchArgument(
            'input_config',
            default_value=os.path.join(bringup_share, 'config', 'input.yaml'),
        ),
        DeclareLaunchArgument('bridge_config', default_value=''),
        DeclareLaunchArgument('start_remote', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('drive_cmd_vel', default_value='/cmd_vel'),
        DeclareLaunchArgument('cmd_wz_closed_loop', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('cmd_vx_adapt', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'enable_scan_projection', default_value='true', choices=['true', 'false']
        ),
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
        OpaqueFunction(function=build_hardware_support_nodes),
    ])
