import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_nodes(context):
    config = LaunchConfiguration('input_config').perform(context)
    start_lidar = LaunchConfiguration('start_lidar', default='false').perform(context).lower() == 'true'
    start_bridge = LaunchConfiguration('start_bridge', default='false').perform(context).lower() == 'true'
    start_remote = LaunchConfiguration('start_remote', default='true').perform(context).lower() == 'true'
    drive_cmd_vel = LaunchConfiguration('drive_cmd_vel', default='/mid70/disabled_cmd_vel').perform(context)
    cmd_wz_closed_loop = LaunchConfiguration('cmd_wz_closed_loop', default='true')
    cmd_vx_adapt = LaunchConfiguration('cmd_vx_adapt', default='true')
    nodes = []
    if start_lidar:
        driver_config = os.path.expanduser(LaunchConfiguration('driver_config').perform(context))
        with open(driver_config, encoding='utf-8') as stream:
            driver_data = json.load(stream)
        devices = driver_data.get('lidar_config', [])
        enabled = [device for device in devices if device.get('enable_connect')]
        if len(enabled) != 1 or 'REPLACE' in enabled[0].get('broadcast_code', ''):
            raise ValueError('Configure exactly one MID-70 broadcast code before enabling hardware')
        if not enabled[0].get('broadcast_code'):
            raise ValueError('MID-70 broadcast code is required')
        nodes.append(Node(
            package='livox_ros2_driver', executable='livox_ros2_driver_node', output='screen',
            respawn=True, respawn_delay=2.0,
            parameters=[{'xfer_format': 1, 'multi_topic': 0, 'data_src': 0,
                         'publish_freq': 10.0, 'output_data_type': 0,
                         'frame_id': 'mid70_link', 'user_config_path': driver_config,
                         'cmdline_input_bd_code': enabled[0]['broadcast_code']}],
            remappings=[('/livox/lidar', '/sensors/raw/lidar')]))
    if start_bridge:
        if LaunchConfiguration('confirm_chassis_io').perform(context).lower() != 'true':
            raise ValueError('robot_bridge opens serial and transmits commands; confirm_chassis_io:=true required')
        bridge_config = os.path.expanduser(LaunchConfiguration('bridge_config').perform(context))
        if not bridge_config:
            bridge_config = os.path.join(get_package_share_directory('robot_bridge'), 'config', 'serial.yaml')
        nodes.append(Node(
            package='robot_bridge', executable='robot_bridge_node', output='screen',
            parameters=[{
                'config_path': bridge_config,
                'use_sim_time': False,
                'cmd_wz_closed_loop': ParameterValue(cmd_wz_closed_loop, value_type=bool),
                'cmd_vx_adapt': ParameterValue(cmd_vx_adapt, value_type=bool),
            }],
            remappings=[('cmd_vel', drive_cmd_vel)]))
    nodes.append(
        Node(package='robot_input', executable='input_node', name='robot_input',
             output='screen', respawn=True, respawn_delay=1.5, parameters=[config])
    )
    if start_remote:
        nodes.append(Node(package='robot_remote', executable='remote_node', output='screen'))
    return nodes


def generate_launch_description():
    share = get_package_share_directory('robot_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('input_config', default_value=os.path.join(share, 'config', 'input.yaml')),
        DeclareLaunchArgument('driver_config', default_value=os.path.join(share, 'config', 'mid70.example.json')),
        DeclareLaunchArgument('bridge_config', default_value=''),
        DeclareLaunchArgument('start_lidar', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('start_bridge', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('start_remote', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('confirm_chassis_io', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('drive_cmd_vel', default_value='/mid70/disabled_cmd_vel',
                              description='底盘实际接收的速度话题；默认禁用，真机安全模式使用 /cmd_vel'),
        DeclareLaunchArgument('cmd_wz_closed_loop', default_value='true',
                              choices=['true', 'false']),
        DeclareLaunchArgument('cmd_vx_adapt', default_value='true',
                              choices=['true', 'false']),
        OpaqueFunction(function=launch_nodes),
    ])
