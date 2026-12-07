"""统一第 2 层实时 LIO 重定位与自研 C++17 A* + MINCO s=2 + LTV-MPC 导航会话入口。

常驻硬件底座（第 1 层）已提供雷达、底盘串口、单根静态 TF 与 /scan 投影，
因此本文件默认 include_base_support:=false，不重复拉起支撑节点；
笔记本+板载 CLI 测试与手机网关 nav_session 均共用本文件。
已彻底移除 Nav2 (map_server / planner_server / lifecycle_manager) 与旧几何控制器。
"""

import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _load_geometry_module():
    bringup_share = get_package_share_directory('robot_bringup')
    path = os.path.join(bringup_share, 'launch', 'vehicle_geometry.py')
    spec = importlib.util.spec_from_file_location('robot_bringup_vehicle_geometry', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def launch_support_nodes(context):
    include_support = (
        LaunchConfiguration('include_base_support', default='false')
        .perform(context)
        .lower()
        == 'true'
    )
    if not include_support:
        return []

    geometry = _load_geometry_module()
    calibration_file = os.path.expanduser(
        LaunchConfiguration('calibration_file').perform(context))
    geometry_file = LaunchConfiguration(
        'vehicle_geometry_file',
        default=geometry.resolve_default_geometry_path(get_package_share_directory('robot_bringup')),
    ).perform(context)
    vt = geometry.load_vehicle_transforms(calibration_file, geometry_file=geometry_file)

    return [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_link_to_base_link',
            arguments=[*(str(v) for v in vt.imu_to_base.translation),
                       *(str(v) for v in vt.imu_to_base.quaternion_xyzw),
                       vt.imu_frame, vt.origin_frame],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_base_footprint',
            arguments=['0', '0', str(vt.base_to_footprint_z_m), '0', '0', '0', '1',
                       vt.origin_frame, vt.footprint_frame],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='imu_link_to_mid70_link',
            arguments=[*(str(v) for v in vt.imu_to_lidar.translation),
                       *(str(v) for v in vt.imu_to_lidar.quaternion_xyzw),
                       vt.imu_frame, vt.lidar_frame],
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
                'output_frame': vt.origin_frame,
                'extrinsic_translation': vt.base_to_lidar.translation,
                'extrinsic_quaternion_xyzw': vt.base_to_lidar.quaternion_xyzw,
                'angle_increment': 0.008726646259971648,
                'min_range': 0.30,
                'max_range': 10.0,
                'min_height': 0.35,
                'max_height': 1.40,
            }],
        ),
    ]


def generate_launch_description():
    nav_share = get_package_share_directory('robot_nav')
    bringup_share = get_package_share_directory('robot_bringup')
    zhao_share = get_package_share_directory('zhao_lio_ros2')
    planner_mpc_share = get_package_share_directory('robot_planner_mpc')
    processing_launch = os.path.join(bringup_share, 'launch', 'processing.launch.py')
    planner_mpc_config = os.path.join(planner_mpc_share, 'config', 'planner_mpc.yaml')
    rviz_config = os.path.join(nav_share, 'config', 'nav2_live_map.rviz')

    map_path = LaunchConfiguration('map')
    calibration_file = LaunchConfiguration('calibration_file')
    vehicle_geometry_file = LaunchConfiguration('vehicle_geometry_file')
    processing_config = LaunchConfiguration('processing_config')
    backend_config = LaunchConfiguration('backend_config')
    backend_map_path = LaunchConfiguration('backend_map_path')
    launch_rviz = LaunchConfiguration('launch_rviz')
    enable_custom_control = LaunchConfiguration('enable_custom_control')

    processing = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(processing_launch),
        launch_arguments={
            'enabled': 'true',
            'calibration_file': calibration_file,
            'vehicle_geometry_file': vehicle_geometry_file,
            'processing_config': processing_config,
            'backend_config': backend_config,
            'backend_mode': 'localization',
            'backend_map_path': backend_map_path,
            'publish_tf': 'true',
        }.items(),
    )
    localization_gate = Node(
        package='robot_nav',
        executable='localization_gate_node.py',
        name='localization_gate',
        output='screen',
        parameters=[{
            'state_topic': '/zhao_lio/backend/state',
            'input_cmd_vel_topic': '/localization_gate/input_cmd_vel',
            'output_cmd_vel_topic': '/cmd_vel',
            'lifecycle_service': '',
            'state_transient_local': True,
            'cmd_timeout': 0.6,
            'publish_rate': 20.0,
        }],
    )
    planner_mpc = Node(
        package='robot_planner_mpc',
        executable='planner_mpc_node',
        name='planner_mpc_node',
        output='screen',
        parameters=[planner_mpc_config, {
            'map_yaml_path': map_path,
        }],
        condition=IfCondition(enable_custom_control),
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen',
        condition=IfCondition(launch_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(nav_share, 'maps', 'map_20261012_112835.yaml'),
            description='A* 静态软先验二维地图（不作为硬阻挡，实时障碍由 /scan ESDF 决定）',
        ),
        DeclareLaunchArgument(
            'calibration_file',
            default_value='~/max_robot/config/extrinsics_valid.yaml',
        ),
        DeclareLaunchArgument(
            'vehicle_geometry_file',
            default_value=_load_geometry_module().resolve_default_geometry_path(bringup_share),
            description='以旋转中心 base_link 为原点的整车几何配置文件',
        ),
        DeclareLaunchArgument(
            'processing_config',
            default_value=os.path.join(bringup_share, 'config', 'zhao_lio.yaml'),
        ),
        DeclareLaunchArgument(
            'backend_config',
            default_value=os.path.join(zhao_share, 'config', 'backend.yaml'),
        ),
        DeclareLaunchArgument(
            'backend_map_path',
            default_value='~/zhao_lio_maps/package',
            description='包含 keyframes.txt/clouds.bin/map.pcd 的 3D 地图包',
        ),
        DeclareLaunchArgument('launch_rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'enable_custom_control', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'include_base_support', default_value='false', choices=['true', 'false'],
            description='当未启动第 1 层底座需要单独附带静态 TF 与 /scan 时设为 true',
        ),
        OpaqueFunction(function=launch_support_nodes),
        processing,
        localization_gate,
        planner_mpc,
        rviz,
    ])
