"""
nav2.launch.py — Nav2 完整栈，可选 AMCL/2D 扫描定位或 Zhao-LIO 3D 定位

默认参数来自 robot_nav/config/launch_config.yaml，命令行可覆盖。

仿真:  ros2 launch robot_nav nav2.launch.py
实机:  ros2 launch robot_nav nav2.launch.py use_sim_time:=false safety_gate:=true \
        localizer:=backend3d map:=/path/to/map.yaml

backend3d 真机数据流:
  MID-70 + IMU → Zhao-LIO 前端 → ScanContext 候选 → 3D 点到面配准
    → map→lio_odom TF → localization_gate → Nav2 → cmd_vel

注意：backend3d 不读取 OccupancyGrid 做定位。`map_server` 的二维地图只为
Nav2 全局/局部代价地图提供规划空间；真正的初始位姿和重定位来自 Zhao-LIO
地图包中的三维 keyframe、clouds.bin 和 map.pcd。

注：slam_toolbox localization 模式需要 serialize_map 产出的 .posegraph，
    maps/ 下只有 pgm/yaml，所以用 AMCL。
    velocity_smoother 不启用：底盘是开环离散指令，平滑无意义。
"""
import importlib.util
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import LifecycleNode, Node
from nav2_common.launch import RewrittenYaml

# --- 加载统一配置 ---
def _load_lc():
    nav_share = get_package_share_directory('robot_nav')
    spec = importlib.util.spec_from_file_location(
        "launch_config",
        os.path.join(nav_share, 'launch', 'launch_config.py')
    )
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

lc_mod = _load_lc()
# --------------------


def generate_launch_description():
    cfg      = lc_mod.load()
    nav_share = get_package_share_directory('robot_nav')

    default_map  = lc_mod.resolve_map(cfg)
    nav2_params  = os.path.join(nav_share, 'config', 'nav2_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_arg      = LaunchConfiguration('map')
    params_arg   = LaunchConfiguration('params_file')
    launch_rviz  = LaunchConfiguration('launch_rviz')
    localizer    = LaunchConfiguration('localizer')
    map_topic    = LaunchConfiguration('map_topic')
    require_initial_pose = LaunchConfiguration('require_initial_pose')
    localization_state_topic = LaunchConfiguration('localization_state_topic')

    configured_params = RewrittenYaml(
        source_file=params_arg,
        root_key='',
        param_rewrites={
            'use_sim_time':  use_sim_time,
            'yaml_filename': map_arg,
            # 去掉 Spin/BackUp 恢复的行为树，见 xml 头注释
            'default_nav_to_pose_bt_xml': os.path.join(nav_share, 'config', 'nav_to_pose_no_spin.xml'),
        },
        convert_types=True,
    )

    def lc(pkg, exe, name, *, remappings=None, condition=None):
        return LifecycleNode(
            package=pkg, executable=exe, name=name, namespace='',
            output='screen', parameters=[configured_params],
            remappings=remappings or [], condition=condition,
        )

    map_server = lc('nav2_map_server',        'map_server',        'map_server')
    controller = lc(
        'nav2_controller', 'controller_server', 'controller_server',
        condition=LaunchConfigurationEquals('safety_gate', 'false'))
    controller_safe = lc(
        'nav2_controller', 'controller_server', 'controller_server',
        remappings=[('cmd_vel', '/localization_gate/input_cmd_vel')],
        condition=LaunchConfigurationEquals('safety_gate', 'true'))
    planner    = lc('nav2_planner',           'planner_server',    'planner_server')
    smoother   = lc('nav2_smoother',          'smoother_server',   'smoother_server')
    behavior   = lc(
        'nav2_behaviors', 'behavior_server', 'behavior_server',
        condition=LaunchConfigurationEquals('safety_gate', 'false'))
    behavior_safe = lc(
        'nav2_behaviors', 'behavior_server', 'behavior_server',
        remappings=[('cmd_vel', '/localization_gate/input_cmd_vel')],
        condition=LaunchConfigurationEquals('safety_gate', 'true'))
    bt_nav     = lc('nav2_bt_navigator',      'bt_navigator',      'bt_navigator')
    waypoint   = lc('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower')
    amcl       = LifecycleNode(
        package='nav2_amcl', executable='amcl', name='amcl', namespace='',
        output='screen', parameters=[configured_params],
        condition=LaunchConfigurationEquals('localizer', 'amcl'),
    )

    # scan-to-map 定位：替代 AMCL 发布 map→lio_odom（不是 lifecycle 节点）
    map_localizer = Node(
        package='robot_nav', executable='map_localizer_node', name='map_localizer_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'require_initial_pose': require_initial_pose,
                     'map_topic': map_topic}],
        condition=LaunchConfigurationEquals('localizer', 'scan_match'),
    )

    def localization_manager(nodes, value):
        return Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart':    True,
                'node_names':   nodes,
            }],
            condition=LaunchConfigurationEquals('localizer', value),
        )

    navigation_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart':    True,
            'node_names':   [
                'controller_server', 'planner_server', 'smoother_server',
                'behavior_server', 'bt_navigator', 'waypoint_follower',
            ],
        }],
        condition=LaunchConfigurationEquals('safety_gate', 'false'),
    )

    navigation_manager_safe = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart':    False,
            'node_names':   [
                'controller_server', 'planner_server', 'smoother_server',
                'behavior_server', 'bt_navigator', 'waypoint_follower',
            ],
        }],
        condition=LaunchConfigurationEquals('safety_gate', 'true'),
    )

    localization_gate = Node(
        package='robot_nav', executable='localization_gate_node.py',
        name='localization_gate', output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'state_topic': localization_state_topic}],
        condition=LaunchConfigurationEquals('safety_gate', 'true'),
    )

    # 旧 2D scan-to-map 回放辅助节点；backend3d 模式不会启动。
    relocalize = Node(
        package='robot_nav', executable='relocalize_node.py', name='relocalize_node',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time,
                     'pose_topic': PythonExpression(["'/amcl_pose' if '", localizer, "' == 'amcl' else '/localizer/pose'"]),
                     'map_topic': map_topic}],
        condition=LaunchConfigurationEquals('localizer', 'scan_match'),
    )

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        output='screen',
        condition=IfCondition(launch_rviz),
    )

    default_use_sim  = 'true' if cfg['common']['use_sim_time'] else 'false'
    default_rviz     = 'true' if cfg['nav2']['launch_rviz'] else 'false'

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time',  default_value=default_use_sim),
        DeclareLaunchArgument('map',           default_value=default_map,
                              description='Nav2 规划使用的二维代价地图 yaml；不参与 backend3d 定位'),
        DeclareLaunchArgument('params_file',   default_value=nav2_params,
                              description='nav2 参数文件路径'),
        DeclareLaunchArgument('launch_rviz',   default_value=default_rviz,
                              description='是否启动 rviz2'),
        DeclareLaunchArgument('localizer',     default_value='scan_match',
                              description='scan_match（旧2D）| amcl（旧2D）| backend3d（Zhao-LIO 3D）'),
        DeclareLaunchArgument('safety_gate', default_value='false', choices=['true', 'false'],
                              description='真机安全模式：定位通过后才启动 Nav2 并放行 cmd_vel'),
        DeclareLaunchArgument('require_initial_pose', default_value='false', choices=['true', 'false'],
                              description='scan_match 是否必须收到 /initialpose 才发布 map→odom'),
        DeclareLaunchArgument('map_topic', default_value='/map',
                              description='旧2D定位使用的 OccupancyGrid 话题；backend3d 不读取'),
        DeclareLaunchArgument('localization_state_topic', default_value='/localizer/state',
                              description='安全闸门状态话题；3D 后端使用 /zhao_lio/backend/state'),

        map_server, amcl, map_localizer, relocalize,
        localization_manager(['map_server', 'amcl'], 'amcl'),
        localization_manager(['map_server'], 'scan_match'),
        localization_manager(['map_server'], 'backend3d'),
        controller, controller_safe, planner, smoother, behavior, behavior_safe,
        bt_nav, waypoint,
        TimerAction(period=5.0, actions=[navigation_manager]),
        navigation_manager_safe, localization_gate,
        rviz,
    ])
