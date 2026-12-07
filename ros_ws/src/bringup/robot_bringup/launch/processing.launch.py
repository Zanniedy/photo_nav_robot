import importlib.util
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _load_geometry_module():
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'vehicle_geometry.py')
    spec = importlib.util.spec_from_file_location('robot_bringup_vehicle_geometry', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_GEOMETRY = _load_geometry_module()


def load_extrinsics(path, geometry_file=None):
    vt = _GEOMETRY.load_vehicle_transforms(path, geometry_file=geometry_file)
    return {
        'extrinsic_T': vt.imu_to_lidar.translation,
        'extrinsic_R': vt.imu_to_lidar.rotation_matrix(),
    }


def launch_processing(context):
    if LaunchConfiguration('enabled').perform(context).lower() != 'true':
        return []
    default_geo = _GEOMETRY.resolve_default_geometry_path()
    geometry_file = LaunchConfiguration('vehicle_geometry_file', default=default_geo).perform(context)
    calibration = load_extrinsics(
        LaunchConfiguration('calibration_file').perform(context),
        geometry_file=geometry_file,
    )
    config = LaunchConfiguration('processing_config').perform(context)
    backend_config = os.path.expanduser(LaunchConfiguration('backend_config').perform(context))
    backend_mode = LaunchConfiguration('backend_mode').perform(context)
    backend_map_path = os.path.expanduser(LaunchConfiguration('backend_map_path').perform(context))
    backend_save_dir = LaunchConfiguration('backend_save_dir').perform(context).strip()
    map_publish_period = LaunchConfiguration('map_publish_period').perform(context).strip()
    publish_tf = LaunchConfiguration('publish_tf').perform(context).lower() == 'true'
    params = [config, calibration]
    if backend_config:
        params.append(backend_config)
    overrides = {
        'publish_tf': publish_tf,
        'backend.mode': backend_mode,
        'backend.map_path': backend_map_path,
    }
    if backend_save_dir:
        overrides['backend.save_dir'] = os.path.expanduser(backend_save_dir)
    if map_publish_period:
        overrides['map_publish_period'] = float(map_publish_period)
    params.append(overrides)
    return [Node(
        package='zhao_lio_ros2', executable='zhao_lio_node', name='zhao_lio',
        output='screen', parameters=params,
        remappings=[('/zhao_lio/odom', '/processing/odometry'),
                    ('/zhao_lio/path', '/processing/path'),
                    ('/zhao_lio/cloud_world', '/processing/cloud_world')])]


def generate_launch_description():
    share = get_package_share_directory('robot_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('enabled', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('calibration_file', default_value=os.path.join(share, 'config', 'extrinsics.example.yaml')),
        DeclareLaunchArgument('vehicle_geometry_file', default_value=_GEOMETRY.resolve_default_geometry_path(share),
                              description='以旋转中心 base_link 为原点的整车几何配置文件（空字符串表示仅读 calibration_file）'),
        DeclareLaunchArgument('processing_config', default_value=os.path.join(share, 'config', 'zhao_lio.yaml')),
        DeclareLaunchArgument('backend_config',
                              default_value=os.path.join(get_package_share_directory('zhao_lio_ros2'),
                                                         'config', 'backend.yaml')),
        DeclareLaunchArgument('backend_mode', default_value='',
                              description='mapping | localization | 空字符串关闭后端'),
        DeclareLaunchArgument('backend_map_path', default_value='',
                              description='3D 地图包目录或 PCD 路径'),
        DeclareLaunchArgument('backend_save_dir', default_value='',
                              description='mapping 模式地图包输出目录（空则沿用配置文件）'),
        DeclareLaunchArgument('map_publish_period', default_value='',
                              description='/zhao_lio/map 发布周期秒（空则沿用配置文件）'),
        DeclareLaunchArgument('publish_tf', default_value='false', choices=['true', 'false']),
        OpaqueFunction(function=launch_processing),
    ])
