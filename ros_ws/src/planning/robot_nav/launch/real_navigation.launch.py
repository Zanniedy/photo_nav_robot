"""真机安全导航总入口。

启动后默认流程：
  1. MID-70、Zhao-LIO 前端和 3D 后端启动；
  2. 后端默认 LOST，使用地图包中的 3D keyframe + ScanContext 重定位；
  3. 3D 配准通过后才启动 Nav2，并放行 cmd_vel。

第一轮测试建议只使用很近的 goal，确认急停和停车逻辑后再扩大范围。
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
            name='base_link_to_base_footprint',
            arguments=['0', '0', str(vt.base_to_footprint_z_m), '0', '0', '0', '1',
                       vt.origin_frame, vt.footprint_frame],
            output='screen',
        ),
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
                'min_range': 0.25,
                'max_range': 12.0,
                'min_height': -1.5,
                'max_height': 1.5,
            }],
        ),
    ]


def generate_launch_description():
    nav_share = get_package_share_directory('robot_nav')
    bringup_share = get_package_share_directory('robot_bringup')
    zhao_share = get_package_share_directory('zhao_lio_ros2')
    control_share = get_package_share_directory('robot_control')
    hardware_launch = os.path.join(bringup_share, 'launch', 'mid70.launch.py')
    processing_launch = os.path.join(bringup_share, 'launch', 'processing.launch.py')
    nav2_launch = os.path.join(nav_share, 'launch', 'nav2.launch.py')

    map_path = LaunchConfiguration('map')
    launch_rviz = LaunchConfiguration('launch_rviz')
    driver_config = LaunchConfiguration('driver_config')
    calibration_file = LaunchConfiguration('calibration_file')
    processing_config = LaunchConfiguration('processing_config')
    backend_config = LaunchConfiguration('backend_config')
    backend_map_path = LaunchConfiguration('backend_map_path')
    enable_custom_control = LaunchConfiguration('enable_custom_control')

    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(hardware_launch),
        launch_arguments={
            'driver_config': driver_config,
            'start_lidar': 'true',
            'start_bridge': 'true',
            'confirm_chassis_io': 'true',
            'drive_cmd_vel': '/cmd_vel',
            'cmd_wz_closed_loop': 'false',
            'cmd_vx_adapt': 'false',
        }.items(),
    )
    processing = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(processing_launch),
        launch_arguments={
            'enabled': 'true',
            'calibration_file': calibration_file,
            'vehicle_geometry_file': LaunchConfiguration('vehicle_geometry_file'),
            'processing_config': processing_config,
            'backend_config': backend_config,
            'backend_mode': 'localization',
            'backend_map_path': backend_map_path,
            'publish_tf': 'true',
        }.items(),
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav2_launch),
        launch_arguments={
            'use_sim_time': 'false',
            'map': map_path,
            'safety_gate': 'true',
            'localization_state_topic': '/zhao_lio/backend/state',
            'launch_rviz': launch_rviz,
        }.items(),
    )
    global_path = Node(
        package='robot_nav', executable='compute_path_to_goal.py',
        name='global_path_bridge', output='screen',
        parameters=[{
            'global_frame': 'map',
            'robot_base_frame': 'base_footprint',
            'goal_topic': '/goal_pose',
            'path_topic': '/planning/global_path',
            'action_name': 'compute_path_to_pose',
        }],
        condition=IfCondition(enable_custom_control),
    )
    local_control = Node(
        package='robot_control', executable='local_path_controller.py',
        name='local_path_controller', output='screen',
        parameters=[os.path.join(control_share, 'config', 'control.yaml'), {
            'global_frame': 'map',
            'base_frame': 'base_footprint',
            'global_path_topic': '/planning/global_path',
            'local_path_topic': '/planning/local_path',
            'cmd_topic': '/localization_gate/input_cmd_vel',
            'scan_topic': '/scan',
            'odom_topic': '/processing/odometry',
        }],
        condition=IfCondition(enable_custom_control),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(nav_share, 'maps', 'map_20261012_112835.yaml'),
            description='仅供 Nav2 规划代价地图使用的 2D OccupancyGrid yaml；3D 定位不读取它',
        ),
        DeclareLaunchArgument('driver_config',
                              default_value=os.path.join(bringup_share, 'config', 'mid70.example.json')),
        DeclareLaunchArgument('calibration_file',
                              default_value=os.path.join(bringup_share, 'config', 'extrinsics.example.yaml'),
                              description='必须替换为 valid: true 的 MID-70 外参'),
        DeclareLaunchArgument('vehicle_geometry_file',
                              default_value=_load_geometry_module().resolve_default_geometry_path(bringup_share),
                              description='以旋转中心 base_link 为原点的整车几何配置文件'),
        DeclareLaunchArgument('processing_config',
                              default_value=os.path.join(bringup_share, 'config', 'zhao_lio.yaml')),
        DeclareLaunchArgument('backend_config',
                              default_value=os.path.join(zhao_share, 'config', 'backend.yaml')),
        DeclareLaunchArgument('backend_map_path', default_value='~/zhao_lio_maps/package',
                              description='Zhao-LIO 3D 地图包目录，需包含 keyframes.txt/clouds.bin/map.pcd'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('enable_custom_control', default_value='true',
                              choices=['true', 'false']),
        OpaqueFunction(function=launch_support_nodes),
        hardware,
        processing,
        navigation,
        global_path,
        local_control,
    ])
