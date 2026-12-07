"""MID-70、IMU 输入、底盘串口、单根静态外参 TF 与 /scan 投影的统一常驻底座入口。

笔记本+板载测试与手机网关模式均以本文件为唯一第 1 层底座；第 2 层建图会话
(robot_remote/mapping_session.launch.py) 与重定位导航会话
(robot_nav/relocalization.launch.py) 在此底座之上互斥运行，不再重复打开硬件或发布静态 TF。
"""

import importlib.util
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _load_geometry_module():
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'vehicle_geometry.py')
    spec = importlib.util.spec_from_file_location('robot_bringup_vehicle_geometry', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_GEOMETRY = _load_geometry_module()


def load_validated_extrinsics(
    path: str,
    geometry_file: str | None = None,
) -> tuple[list[float], list[float]]:
    transforms = _GEOMETRY.load_vehicle_transforms(path, geometry_file=geometry_file)
    return transforms.imu_to_lidar.translation, transforms.imu_to_lidar.quaternion_xyzw


def build_hardware_support_nodes(context):
    calibration_file = LaunchConfiguration(
        'calibration_file', default='~/max_robot/config/extrinsics_valid.yaml'
    ).perform(context)
    default_geo = _GEOMETRY.resolve_default_geometry_path()
    geometry_file = LaunchConfiguration(
        'vehicle_geometry_file', default=default_geo
    ).perform(context)
    enable_scan = (
        LaunchConfiguration('enable_scan_projection', default='true')
        .perform(context)
        .lower()
        == 'true'
    )
    vt = _GEOMETRY.load_vehicle_transforms(calibration_file, geometry_file=geometry_file)

    nodes = [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_link_to_base_link',
            arguments=[
                *(str(v) for v in vt.imu_to_base.translation),
                *(str(v) for v in vt.imu_to_base.quaternion_xyzw),
                'imu_link',
                'base_link',
            ],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_base_footprint',
            arguments=[
                '0', '0', str(vt.base_to_footprint_z_m),
                '0', '0', '0', '1',
                'base_link',
                'base_footprint',
            ],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_link_to_mid70_link',
            arguments=[
                *(str(v) for v in vt.imu_to_lidar.translation),
                *(str(v) for v in vt.imu_to_lidar.quaternion_xyzw),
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
                    'output_frame': vt.origin_frame,
                    'extrinsic_translation': vt.base_to_lidar.translation,
                    'extrinsic_quaternion_xyzw': vt.base_to_lidar.quaternion_xyzw,
                    'angle_increment': math.radians(0.5),
                    'min_range': 0.30,
                    'max_range': 10.0,
                    'min_height': 0.35,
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
            'vehicle_geometry_file',
            default_value=_GEOMETRY.resolve_default_geometry_path(bringup_share),
            description='以旋转中心 base_link 为原点的整车几何与杆臂配置文件（空字符串表示禁用）',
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
