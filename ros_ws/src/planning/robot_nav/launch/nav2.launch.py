"""
nav2.launch.py — Nav2 规划栈，定位唯一信任 Zhao-LIO-X5 后端

支持两种运行粒度：
- planner_only:=true（真机默认，配合 robot_control 自定义局部控制器）：
  仅启动 map_server、planner_server 与 localization_gate，裁掉 controller_server /
  bt_navigator / behavior_server / smoother_server / waypoint_follower 为 RDK X5 减负。
- planner_only:=false（兼容旧仿真）：启动完整 Nav2 节点组。
"""
import importlib.util
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from nav2_common.launch import RewrittenYaml


def _load_lc():
    nav_share = get_package_share_directory('robot_nav')
    spec = importlib.util.spec_from_file_location(
        'launch_config',
        os.path.join(nav_share, 'launch', 'launch_config.py'),
    )
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


lc_mod = _load_lc()


def _build_nav2_nodes(context):
    nav_share = get_package_share_directory('robot_nav')
    use_sim_time_str = LaunchConfiguration('use_sim_time', default='false').perform(context)
    use_sim_bool = use_sim_time_str.lower() == 'true'
    safety_gate = LaunchConfiguration('safety_gate', default='false').perform(context).lower() == 'true'
    planner_only = LaunchConfiguration('planner_only', default='false').perform(context).lower() == 'true'

    map_path_expanded = os.path.expanduser(LaunchConfiguration('map').perform(context))
    params_arg = os.path.expanduser(LaunchConfiguration('params_file').perform(context))
    localization_state_topic = LaunchConfiguration('localization_state_topic')

    configured_params = RewrittenYaml(
        source_file=params_arg,
        root_key='',
        param_rewrites={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'yaml_filename': map_path_expanded,
            'default_nav_to_pose_bt_xml': os.path.join(
                nav_share, 'config', 'nav_to_pose_no_spin.xml'
            ),
        },
        convert_types=True,
    )

    def lc_node(pkg, exe, name, *, remappings=None):
        return LifecycleNode(
            package=pkg,
            executable=exe,
            name=name,
            namespace='',
            output='screen',
            parameters=[configured_params],
            remappings=remappings or [],
        )

    nodes = [
        lc_node('nav2_map_server', 'map_server', 'map_server'),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_bool,
                'autostart': True,
                'node_names': ['map_server'],
            }],
        ),
        lc_node('nav2_planner', 'planner_server', 'planner_server'),
    ]

    if planner_only:
        managed_nav_nodes = ['planner_server']
    else:
        cmd_remap = [('cmd_vel', '/localization_gate/input_cmd_vel')] if safety_gate else []
        nodes.extend([
            lc_node('nav2_controller', 'controller_server', 'controller_server', remappings=cmd_remap),
            lc_node('nav2_smoother', 'smoother_server', 'smoother_server'),
            lc_node('nav2_behaviors', 'behavior_server', 'behavior_server', remappings=cmd_remap),
            lc_node('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
            lc_node('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower'),
        ])
        managed_nav_nodes = [
            'controller_server',
            'planner_server',
            'smoother_server',
            'behavior_server',
            'bt_navigator',
            'waypoint_follower',
        ]

    nav_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_bool,
            'autostart': not safety_gate,
            'node_names': managed_nav_nodes,
        }],
    )
    if safety_gate:
        nodes.append(nav_manager)
        nodes.append(
            Node(
                package='robot_nav',
                executable='localization_gate_node.py',
                name='localization_gate',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_bool,
                    'state_topic': localization_state_topic,
                }],
            )
        )
    else:
        nodes.append(TimerAction(period=5.0, actions=[nav_manager]))

    return nodes


def generate_launch_description():
    cfg = lc_mod.load()
    nav_share = get_package_share_directory('robot_nav')
    default_map = lc_mod.resolve_map(cfg)
    nav2_params = os.path.join(nav_share, 'config', 'nav2_params.yaml')

    default_use_sim = 'true' if cfg['common']['use_sim_time'] else 'false'
    default_rviz = 'true' if cfg['nav2']['launch_rviz'] else 'false'

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value=default_use_sim),
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='Nav2 规划使用的二维代价地图 yaml；不参与 backend3d 定位',
        ),
        DeclareLaunchArgument('params_file', default_value=nav2_params, description='nav2 参数文件路径'),
        DeclareLaunchArgument('launch_rviz', default_value=default_rviz, description='是否启动 rviz2'),
        DeclareLaunchArgument(
            'localizer', default_value='backend3d', choices=['backend3d'],
            description='唯一定位来源：Zhao-LIO-X5 后端',
        ),
        DeclareLaunchArgument(
            'safety_gate', default_value='false', choices=['true', 'false'],
            description='真机安全模式：定位通过后才启动 Nav2 并放行 cmd_vel',
        ),
        DeclareLaunchArgument(
            'planner_only', default_value='false', choices=['true', 'false'],
            description='仅启动 map_server 与 planner_server，控制交给 robot_control',
        ),
        DeclareLaunchArgument(
            'localization_state_topic', default_value='/zhao_lio/backend/state',
            description='Zhao-LIO-X5 后端状态话题',
        ),
        OpaqueFunction(function=_build_nav2_nodes),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(LaunchConfiguration('launch_rviz')),
        ),
    ])
