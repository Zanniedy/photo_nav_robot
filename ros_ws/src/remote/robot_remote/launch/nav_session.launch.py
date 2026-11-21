"""手机网关导航子会话：100% 委托复用 robot_nav/relocalization.launch.py，并随巡逻拉起人脸识别与人员跟踪。"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _launch_person_perception(context):
    enabled = LaunchConfiguration('enable_person_greet', default='true').perform(context).lower() == 'true'
    if not enabled:
        return []
    try:
        person_share = get_package_share_directory('person_locator')
    except Exception:  # noqa: BLE001
        return []

    cam_yaw = 0.0
    ext_file = os.path.expanduser('~/max_robot/calib/camera_extrinsic.yaml')
    if os.path.isfile(ext_file):
        try:
            with open(ext_file, encoding='utf-8') as f:
                doc = yaml.safe_load(f) or {}
            cam_yaw = float((doc.get('base_link_to_camera_link') or {}).get('yaw', 0.0))
        except Exception:  # noqa: BLE001
            cam_yaw = 0.0

    qz = math.sin(cam_yaw / 2.0)
    qw = math.cos(cam_yaw / 2.0)
    cam_cfg = os.path.join(person_share, 'config', 'camera.yaml')
    trk_cfg = os.path.join(person_share, 'config', 'person_tracker.yaml')
    backend_map_dir = os.path.expanduser(LaunchConfiguration('backend_map_path').perform(context))
    static_map_pcd = os.path.join(backend_map_dir, 'map.pcd')

    return [
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_link_to_camera_link',
            arguments=['0.25', '0', '0.60', '0', '0', f'{qz:.6f}', f'{qw:.6f}', 'base_link', 'camera_link'],
            output='screen',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_link_to_camera_optical_frame',
            arguments=['0', '0', '0', '-0.5', '0.5', '-0.5', '0.5', 'camera_link', 'camera_optical_frame'],
            output='screen',
        ),
        Node(
            package='person_locator',
            executable='camera_node',
            name='camera_node',
            output='screen',
            parameters=[cam_cfg],
        ),
        Node(
            package='person_locator',
            executable='person_tracker',
            name='person_tracker',
            output='screen',
            parameters=[trk_cfg, {
                'use_dynamic_cloud': True,
                'cloud_topic': '/processing/cloud_world',
                'static_map_pcd': static_map_pcd,
            }],
        ),
    ]


def generate_launch_description():
    bringup_share = get_package_share_directory('robot_bringup')
    nav_share = get_package_share_directory('robot_nav')
    zhao_share = get_package_share_directory('zhao_lio_ros2')
    reloc_launch = os.path.join(nav_share, 'launch', 'relocalization.launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('map', description='2D OccupancyGrid map.yaml 路径'),
        DeclareLaunchArgument('backend_map_path', description='Zhao-LIO 3D 地图包目录'),
        DeclareLaunchArgument(
            'calibration_file',
            default_value='~/max_robot/config/extrinsics_valid.yaml',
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
            'enable_person_greet',
            default_value='true',
            choices=['true', 'false'],
            description='导航巡逻会话中是否同步拉起前置相机与 BPU 人脸/人员检测',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(reloc_launch),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'backend_map_path': LaunchConfiguration('backend_map_path'),
                'calibration_file': LaunchConfiguration('calibration_file'),
                'processing_config': LaunchConfiguration('processing_config'),
                'backend_config': LaunchConfiguration('backend_config'),
                'launch_rviz': 'false',
                'enable_custom_control': 'true',
                'include_base_support': 'false',
            }.items(),
        ),
        OpaqueFunction(function=_launch_person_perception),
    ])
