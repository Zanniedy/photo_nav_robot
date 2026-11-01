"""
robot.launch.py — 实机感知全栈（无 rviz）
  static_tf / robot_bridge / sllidar / lio_slam / lio_ekf [/ slam_toolbox]

建图:  ros2 launch robot_nav robot.launch.py slam:=true
导航:  ros2 launch robot_nav robot.launch.py slam:=false   # 再另开 nav2.launch.py
       导航时不能起 slam_toolbox，否则它和 AMCL 都发 map→lio_odom

默认参数来自 robot_nav/config/launch_config.yaml，命令行可覆盖。
"""
import importlib.util
import os
import sys
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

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

CAMERA_EXTRINSIC = os.path.expanduser('~/max_robot/calib/camera_extrinsic.yaml')


def _camera_yaw():
    """相机相对车体的 yaw（rad），文件不存在或读不了就当 0"""
    try:
        import yaml
        with open(CAMERA_EXTRINSIC, encoding='utf-8') as f:
            yaw = float(yaml.safe_load(f)['base_link_to_camera_link']['yaw'])
        print(f'[robot.launch] 相机 yaw = {yaw:.5f} rad（{CAMERA_EXTRINSIC}）')
        return yaw
    except FileNotFoundError:
        return 0.0
    except Exception as e:   # noqa: BLE001  标定文件坏了不能让整个 launch 起不来
        print(f'[robot.launch] 读 {CAMERA_EXTRINSIC} 失败，相机 yaw 用 0: {e}')
        return 0.0


def generate_launch_description():
    cfg          = lc_mod.load()
    nav_share    = get_package_share_directory('robot_nav')
    bridge_share = get_package_share_directory('robot_bridge')

    lio_slam_cfg = os.path.join(nav_share,    'config', 'lio_slam.yaml')
    lio_ekf_cfg  = os.path.join(nav_share,    'config', 'lio_ekf.yaml')
    slam_cfg     = os.path.join(nav_share,    'config', 'slam_toolbox.yaml')
    bridge_cfg   = os.path.join(bridge_share, 'config', 'serial.yaml')

    lidar_port = LaunchConfiguration('lidar_port')
    lidar_baud = LaunchConfiguration('lidar_baudrate')

    robot_cfg   = cfg['robot']
    odom_source = robot_cfg['odom_source']
    for arg in sys.argv:
        if arg.startswith('odom_source:='):
            odom_source = arg.split(':=', 1)[1]
            break
    # odom_source：ekf（lio_ekf_node 发 TF）| fusion（robot_vio 的 fusion_odom 发 TF，11-01）| raw（lio_slam_node 直接发）
    vio_calib = os.path.expanduser('~/max_robot/calib/vio_camera_info.yaml')
    try:
        vio_share = get_package_share_directory('robot_vio')
    except Exception:   # noqa: BLE001  包没装
        vio_share = None
    vio_ok = vio_share is not None and os.path.exists(vio_calib)
    if odom_source in ('fusion', 'vio') and not vio_ok:
        print('[robot.launch] odom_source=fusion 但 robot_vio 没装或相机没标定，退回 ekf')
        odom_source = 'ekf'
    use_vio = (odom_source in ('fusion', 'vio'))   # vio 是旧名字
    use_ekf = (odom_source == 'ekf')
    # compare_odom：额外起只用来对比的里程计（fusion 模式下的 lio_ekf、fg_odom），平时关掉省 CPU
    compare = bool(robot_cfg.get('compare_odom', False))
    for arg in sys.argv:
        if arg.startswith('compare_odom:='):
            compare = arg.split(':=', 1)[1].lower() in ('1', 'true', 'yes')

    def static_tf(name, parent, child, xyz, rpy='0 0 0'):
        return Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name=f'static_tf_{name}',
            arguments=xyz.split() + rpy.split() + [parent, child],
        )

    tf_base        = static_tf('base',        'base_footprint', 'base_link',            '0 0 0.9')
    # 雷达 x 轴朝车体左侧：2026-10-14 实测 Vy+(前进) 时 scan 匹配位移在雷达系 -y 方向，故 yaw=+90°
    # （old-style 参数顺序 x y z yaw pitch roll）
    tf_laser       = static_tf('laser',       'base_link',      'laser',                '0.25 0 -0.1', '1.5708 0 0')
    # 相机在雷达正上方 0.72m（2026-10-22 实测）；雷达 z=-0.1 → 相机 z=0.62
    # yaw 来自相机-雷达联合标定（person_tracker /person/extcal_save），没标过就是 0
    tf_camera      = static_tf('camera',      'base_link',      'camera_link',          '0.25 0 0.62',
                               f'{_camera_yaw():.5f} 0 0')
    tf_cam_optical = static_tf('cam_optical', 'camera_link',    'camera_optical_frame', '0 0 0', '-1.5708 0 -1.5708')
    tf_imu         = static_tf('imu',         'base_link',      'imu_link',             '0 0 0')

    bridge = Node(
        package='robot_bridge',
        executable='robot_bridge_node',
        output='screen',
        parameters=[{'config_path': bridge_cfg}],
    )

    # IMU 纯积分里程计 /imu_odom：只当参考，不发 TF、不进 EKF（10-30）
    imu_odom = Node(
        package='robot_bridge',
        executable='imu_odom_node',
        output='screen',
    )

    lidar = Node(
        package='sllidar_ros2',
        executable='sllidar_node',
        output='screen',
        parameters=[{
            'serial_port':      lidar_port,
            'serial_baudrate':  lidar_baud,
            'frame_id':         'laser',
            'angle_compensate': True,
            'scan_mode':        'Standard',
        }],
    )

    lio_slam = Node(
        package='robot_nav',
        executable='lio_slam_node',
        output='screen',
        parameters=[lio_slam_cfg, {
            'use_sim_time': False,
            'publish_tf':   odom_source == 'raw',
        }],
        # libpointmatcher / libnabo 用 OpenMP：默认 8 个线程、每个线程处理完还要自旋等活，
        # 10-26 实测 8 个线程各占 10%（几百个点根本用不上）。限 1 线程、不自旋
        additional_env={'OMP_NUM_THREADS': '1', 'OMP_WAIT_POLICY': 'PASSIVE'},
    )

    lio_ekf = Node(
        package='robot_nav',
        executable='lio_ekf_node',
        output='screen',
        parameters=[lio_ekf_cfg, {
            'use_sim_time': False,
            'publish_tf':   use_ekf,
            # vio 模式：Nav2 / bridge 订的 /lio_ekf_odom 让给 VIO 发，EKF 改发 /lio_ekf_odom_ekf 留着对比
            'pub_topic':    '/lio_ekf_odom_ekf' if use_vio else '/lio_ekf_odom',
        }],
    )

    # lio + 陀螺 2D 因子图 /fg_odom（11-01）：已被 fusion_odom 取代，只在 compare_odom 时起
    fg_odom = []
    if compare and os.path.exists(os.path.join(get_package_prefix('robot_nav'), 'lib', 'robot_nav', 'fg_odom_node')):
        fg_odom = [TimerAction(period=1.0, actions=[Node(
            package='robot_nav',
            executable='fg_odom_node',
            output='screen',
        )])]

    # 融合里程计 fusion_odom（包 robot_vio：lio + IMU + 朝天 RYS 相机因子图，11-01）。没装 robot_vio 或相机没标定就不起
    #   odom_source=fusion：它发 /lio_ekf_odom（名字沿用，Nav2 和 bridge 不用改）+ TF lio_odom→base_footprint，代替 EKF
    #   其他：只发 /fusion_odom 做对比
    vio = []
    if vio_ok:
        vio = [TimerAction(period=2.0, actions=[Node(
            package='robot_vio',
            executable='fusion_odom_node',
            output='screen',
            parameters=[os.path.join(vio_share, 'config', 'fusion_odom.yaml'), {
                'nav_output':     use_vio,
                'nav_odom_topic': '/lio_ekf_odom',
                'nav_odom_frame': 'lio_odom',
                'nav_base_frame': 'base_footprint',
            }],
        )])]

    slam_toolbox = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        output='screen',
        parameters=[slam_cfg, {'use_sim_time': False}],
        condition=IfCondition(LaunchConfiguration('slam')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('lidar_port',     default_value=robot_cfg['lidar_port']),
        DeclareLaunchArgument('lidar_baudrate', default_value=str(robot_cfg['lidar_baudrate'])),
        DeclareLaunchArgument('odom_source',    default_value=robot_cfg['odom_source'],
                              description='里程计 / TF lio_odom→base_footprint 来源: ekf | fusion | raw'),
        DeclareLaunchArgument('slam',           default_value='true',
                              description='true=建图(起 slam_toolbox)，false=导航(配合 nav2.launch.py)'),

        tf_base, tf_laser, tf_camera, tf_cam_optical, tf_imu,
        bridge,
        imu_odom,
        lidar,
        lio_slam,
        # fusion 模式下 EKF 只是对比（发 /lio_ekf_odom_ekf），compare_odom 时才起
        *([TimerAction(period=1.0, actions=[lio_ekf])] if (not use_vio or compare) else []),
        *fg_odom,
        *vio,
        TimerAction(period=3.0, actions=[slam_toolbox]),
    ])
