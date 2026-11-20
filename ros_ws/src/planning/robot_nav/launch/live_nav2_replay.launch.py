import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    nav_share = get_package_share_directory('robot_nav')
    replay_share = os.path.join(nav_share, 'launch', 'mapconversion_replay.launch.py')
    params_file = os.path.join(nav_share, 'config', 'nav2_live_map_params.yaml')
    rviz_config = os.path.join(nav_share, 'config', 'nav2_live_map.rviz')

    bag = LaunchConfiguration('bag')
    rate = LaunchConfiguration('rate')
    launch_rviz = LaunchConfiguration('rviz')
    max_range = LaunchConfiguration('max_range')
    max_update_range = LaunchConfiguration('max_update_range')
    resolution = LaunchConfiguration('resolution')

    planner_server = LifecycleNode(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        namespace='',
        output='screen',
        parameters=[params_file],
    )
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_planner',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'autostart': True,
            'node_names': ['planner_server'],
        }],
    )
    goal_planner = Node(
        package='robot_nav',
        executable='compute_path_to_goal.py',
        name='compute_path_to_goal',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'global_frame': 'lio_odom',
            'robot_base_frame': 'imu_link',
        }],
    )
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_nav2_live_map',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(launch_rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('bag'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('max_range', default_value='20.0'),
        DeclareLaunchArgument('max_update_range', default_value='8.0'),
        DeclareLaunchArgument('resolution', default_value='0.10'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(replay_share),
            launch_arguments={
                'bag': bag,
                'rate': rate,
                'rviz': 'false',
                'resolution': resolution,
                'max_range': max_range,
                'max_update_range': max_update_range,
            }.items(),
        ),
        TimerAction(period=4.0, actions=[planner_server, lifecycle_manager, goal_planner]),
        rviz,
    ])
