import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def load_extrinsics(path):
    with open(os.path.expanduser(path), encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, dict) or not isinstance(document.get('calibration'), dict):
        raise ValueError('calibration mapping is required')
    calibration = document['calibration']
    if calibration.get('valid') is not True:
        raise ValueError('extrinsics are not calibrated; processing stays disabled')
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
    if not all(type(value) in (int, float) and math.isfinite(value)
               for value in translation + quaternion):
        raise ValueError('extrinsics must be finite numeric values')
    if abs(sum(value * value for value in quaternion) - 1.0) > 1e-6:
        raise ValueError('quaternion must be normalized')
    qx, qy, qz, qw = quaternion
    rotation = [
        1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw),
        2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw),
        2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy),
    ]
    return {'extrinsic_T': [float(value) for value in translation],
            'extrinsic_R': [float(value) for value in rotation]}


def launch_processing(context):
    if LaunchConfiguration('enabled').perform(context).lower() != 'true':
        return []
    calibration = load_extrinsics(LaunchConfiguration('calibration_file').perform(context))
    config = LaunchConfiguration('processing_config').perform(context)
    return [Node(
        package='zhao_lio_ros2', executable='zhao_lio_node', name='zhao_lio',
        output='screen', parameters=[config, calibration, {'publish_tf': False}],
        remappings=[('/zhao_lio/odom', '/processing/odometry'),
                    ('/zhao_lio/path', '/processing/path'),
                    ('/zhao_lio/cloud_world', '/processing/cloud_world')])]


def generate_launch_description():
    share = get_package_share_directory('robot_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('enabled', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('calibration_file', default_value=os.path.join(share, 'config', 'extrinsics.example.yaml')),
        DeclareLaunchArgument('processing_config', default_value=os.path.join(share, 'config', 'zhao_lio.yaml')),
        OpaqueFunction(function=launch_processing),
    ])
