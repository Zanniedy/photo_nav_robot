from collections import deque
import json
import math
import os
from pathlib import Path
import threading
import time
from typing import Any, Callable

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty, Float32, String
from std_srvs.srv import Trigger
import tf2_ros

from robot_remote.map_store import encode_grid_zlib_b64


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class RosAdapter:
    """进程内唯一 rclpy 适配器，连接底盘速度、安全闸门、TF/后端位姿、2D栅格与 robot_control。"""

    def __init__(
        self,
        node_name: str = 'mobile_gateway_ros',
        *,
        context=None,
        spin_in_background: bool = True,
    ):
        self._owns_rclpy = False
        if context is None and not rclpy.ok():
            rclpy.init()
            self._owns_rclpy = True

        self.node = Node(node_name, context=context)
        self._lock = threading.RLock()
        self._clock: Callable[[], float] = time.monotonic

        transient_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        self._direct_cmd_pub = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self._raw_u_pub = self.node.create_publisher(Twist, '/robot/cmd_raw_u', 10)
        self._gated_cmd_pub = self.node.create_publisher(
            Twist, '/localization_gate/input_cmd_vel', 10
        )
        self._estop_pub = self.node.create_publisher(Bool, '/robot/estop', transient_qos)
        self._goal_pub = self.node.create_publisher(PoseStamped, '/goal_pose', 10)
        self._cancel_pub = self.node.create_publisher(Empty, '/planning/cancel', 10)
        self._track_mode_pub = self.node.create_publisher(
            Bool, '/planning/track_mode', transient_qos
        )
        self._tracks_reload_pub = self.node.create_publisher(
            Empty, '/planning/tracks_reload', 10
        )
        self._initial_pose_pub = self.node.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10
        )
        self._led_text_pub = self.node.create_publisher(String, '/led/text', 10)
        self._led_eyes_pub = self.node.create_publisher(Empty, '/led/eyes', 10)

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self.node)

        self._backend_pose: tuple[tuple[float, float, float], float] | None = None
        # 纯控制模式下（无 SLAM TF）用底盘实测 /robot/yaw 与指令积分提供平滑视觉反馈
        self._chassis_yaw: float | None = None
        self._dr_x: float = 0.0
        self._dr_y: float = 0.0
        self._dr_last_ts: float = self._clock()
        self._dr_vx: float = 0.0
        self._nav_ready = False
        self._live_grid_seq = 0
        self._live_grid_cache: dict[str, Any] | None = None
        self._person_state: tuple[float, dict[str, Any]] | None = None

        # 轻量各模块健康观测缓存（零大点云拷贝，仅记录滑窗时间戳与轻量状态）
        self._scan_times: deque[float] = deque(maxlen=40)
        self._scan_last_valid_bins: int = 0
        self._scan_last_total_bins: int = 0
        self._yaw_times: deque[float] = deque(maxlen=400)
        self._gate_last_ts: float = 0.0
        self._gate_last_payload: dict[str, Any] = {}
        self._backend_state_str: str = ''
        self._backend_state_ts: float = 0.0
        self._goal_status_str: str = ''
        self._goal_status_ts: float = 0.0
        self._led_state_str: str = ''
        self._led_state_ts: float = 0.0

        # 全局与局部规划路径缓存（抽稀至 <=64 点供手机客户端实时渲染）
        self._path_seq: int = 0
        self._global_path_pts: list[list[float]] = []
        self._local_path_pts: list[list[float]] = []

        # robot_control 目标在途追踪: (seq, target_x, target_y, on_done)
        self._goal_seq = 0
        self._active_goal: tuple[int, float, float, Callable[[bool, str], None]] | None = None

        # 手机端 START_NAV 基于地图 home 点单次辅助重定位状态 (x, y, yaw, z)
        self._pending_initial_pose: tuple[float, float, float, float] | None = None
        self._initialpose_sub_first_seen: float | None = None
        self._initial_pose_sent = False

        self._gate_sub = self.node.create_subscription(
            String, '/localization_gate/status', self._on_gate_status, 10
        )
        self._backend_state_sub = self.node.create_subscription(
            String, '/zhao_lio/backend/state', self._on_backend_state, transient_qos
        )
        self._pose_sub = self.node.create_subscription(
            PoseStamped, '/zhao_lio/backend/pose', self._on_backend_pose, 10
        )
        self._yaw_sub = self.node.create_subscription(
            Float32, '/robot/yaw', self._on_chassis_yaw, 10
        )
        self._scan_sub = self.node.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data
        )
        self._grid_sub = self.node.create_subscription(
            OccupancyGrid, '/map2d', self._on_map2d, transient_qos
        )
        self._goal_status_sub = self.node.create_subscription(
            String, '/planning/goal_status', self._on_goal_status, 10
        )
        self._person_state_sub = self.node.create_subscription(
            String, '/person/state', self._on_person_state, 10
        )
        self._led_state_sub = self.node.create_subscription(
            String, '/led/state', self._on_led_state, 10
        )
        self._global_path_sub = self.node.create_subscription(
            RosPath, '/planning/global_path', self._on_global_path, 10
        )
        self._local_path_sub = self.node.create_subscription(
            RosPath, '/planning/local_path', self._on_local_path, 10
        )

        self._save_client = self.node.create_client(Trigger, '/zhao_lio/backend/save_map')

        self._executor: SingleThreadedExecutor | None = None
        self._spin_thread: threading.Thread | None = None
        if spin_in_background:
            self._executor = SingleThreadedExecutor(context=context)
            self._executor.add_node(self.node)
            self._spin_thread = threading.Thread(target=self._executor.spin, daemon=True)
            self._spin_thread.start()
        self.set_estop(False)

    def close(self) -> None:
        if self._executor is not None:
            self._executor.shutdown()
        self.node.destroy_node()
        if self._owns_rclpy and rclpy.ok():
            rclpy.try_shutdown()

    def _count_initialpose_subscribers(self) -> int:
        return int(self.node.count_subscribers('/initialpose'))

    def _build_initial_pose_msg(
        self, x: float, y: float, yaw: float, z: float = 0.0
    ) -> PoseWithCovarianceStamped:
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = float(z)
        msg.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        msg.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        return msg

    def arm_initial_pose(self, x: float, y: float, yaw: float, z: float = 0.0) -> None:
        with self._lock:
            self._pending_initial_pose = (float(x), float(y), float(yaw), float(z))
            self._initialpose_sub_first_seen = None
            self._initial_pose_sent = False

    def clear_initial_pose(self) -> None:
        with self._lock:
            self._pending_initial_pose = None
            self._initialpose_sub_first_seen = None
            self._initial_pose_sent = False

    def publish_initial_pose(self, x: float, y: float, yaw: float, z: float = 0.0) -> bool:
        """手动立即下发 /initialpose 触发 3D 重定位；若订阅者尚未就绪则自动入队等待。"""
        msg: PoseWithCovarianceStamped | None = None
        with self._lock:
            self._nav_ready = False
            if self._count_initialpose_subscribers() <= 0:
                self._pending_initial_pose = (float(x), float(y), float(yaw), float(z))
                self._initialpose_sub_first_seen = None
                self._initial_pose_sent = False
                return False
            self._pending_initial_pose = None
            self._initialpose_sub_first_seen = None
            self._initial_pose_sent = True
            msg = self._build_initial_pose_msg(x, y, yaw, z)

        if msg is not None:
            self._initial_pose_pub.publish(msg)
            return True
        return False

    def poll_initial_pose_seed(self, settle_s: float = 0.3) -> bool:
        msg: PoseWithCovarianceStamped | None = None
        with self._lock:
            if (
                self._pending_initial_pose is None
                or self._initial_pose_sent
                or self._nav_ready
            ):
                return False
            if self._count_initialpose_subscribers() <= 0:
                self._initialpose_sub_first_seen = None
                return False
            now = self._clock()
            if self._initialpose_sub_first_seen is None:
                self._initialpose_sub_first_seen = now
                return False
            if (now - self._initialpose_sub_first_seen) < settle_s:
                return False

            x, y, yaw, z = self._pending_initial_pose
            self._initial_pose_sent = True
            msg = self._build_initial_pose_msg(x, y, yaw, z)

        if msg is not None:
            self._initial_pose_pub.publish(msg)
            return True
        return False

    def _on_gate_status(self, msg: String) -> None:
        now = self._clock()
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                payload = {}
            ready = bool(payload.get('nav_ready', False))
        except (TypeError, ValueError, json.JSONDecodeError):
            payload = {}
            ready = False
        with self._lock:
            self._nav_ready = ready
            self._gate_last_ts = now
            self._gate_last_payload = payload

    def _on_backend_state(self, msg: String) -> None:
        now = self._clock()
        with self._lock:
            self._backend_state_str = str(msg.data or '').strip()
            self._backend_state_ts = now

    def _on_scan(self, msg: LaserScan) -> None:
        now = self._clock()
        # 轻量统计有效有限测距扇区数（避免 Python 循环逐个判断：直接 numpy 向量化，~0.03ms）
        arr = np.asarray(msg.ranges, dtype=np.float32)
        total = int(arr.size)
        valid = int(np.isfinite(arr).sum()) if total > 0 else 0
        with self._lock:
            self._scan_times.append(now)
            self._scan_last_valid_bins = valid
            self._scan_last_total_bins = total

    def _on_led_state(self, msg: String) -> None:
        now = self._clock()
        with self._lock:
            self._led_state_str = str(msg.data or '').strip()
            self._led_state_ts = now

    @staticmethod
    def _downsample_path_msg(msg: RosPath, max_points: int = 64) -> list[list[float]]:
        poses = msg.poses
        n = len(poses)
        if n == 0:
            return []
        if n <= max_points:
            return [
                [round(float(ps.pose.position.x), 3), round(float(ps.pose.position.y), 3)]
                for ps in poses
            ]
        out: list[list[float]] = []
        step = (n - 1) / float(max_points - 1)
        for k in range(max_points):
            idx = min(n - 1, int(round(k * step)))
            p = poses[idx].pose.position
            out.append([round(float(p.x), 3), round(float(p.y), 3)])
        return out

    def _on_global_path(self, msg: RosPath) -> None:
        pts = self._downsample_path_msg(msg, max_points=64)
        with self._lock:
            self._global_path_pts = pts
            self._path_seq += 1

    def _on_local_path(self, msg: RosPath) -> None:
        pts = self._downsample_path_msg(msg, max_points=64)
        with self._lock:
            self._local_path_pts = pts
            self._path_seq += 1

    def get_plan_paths(self) -> tuple[int, list[list[float]], list[list[float]]]:
        with self._lock:
            return (
                self._path_seq,
                list(self._global_path_pts),
                list(self._local_path_pts),
            )

    def clear_plan_paths(self) -> None:
        with self._lock:
            if self._global_path_pts or self._local_path_pts:
                self._global_path_pts = []
                self._local_path_pts = []
                self._path_seq += 1

    def _on_backend_pose(self, msg: PoseStamped) -> None:
        p = msg.pose.position
        q = msg.pose.orientation
        pose = (float(p.x), float(p.y), _yaw_from_quat(q.x, q.y, q.z, q.w))
        with self._lock:
            self._backend_pose = (pose, self._clock())

    def _on_chassis_yaw(self, msg: Float32) -> None:
        # MCU Yaw 单位为度且顺时针为正，转换为右手系弧度（逆时针为正）
        yaw_rad = -math.radians(float(msg.data))
        yaw_norm = math.atan2(math.sin(yaw_rad), math.cos(yaw_rad))
        now = self._clock()
        with self._lock:
            self._yaw_times.append(now)
            dt = max(0.0, min(0.2, now - self._dr_last_ts))
            self._dr_last_ts = now
            if abs(self._dr_vx) > 1e-4:
                self._dr_x += self._dr_vx * math.cos(yaw_norm) * dt
                self._dr_y += self._dr_vx * math.sin(yaw_norm) * dt
            self._chassis_yaw = yaw_norm

    def _on_map2d(self, msg: OccupancyGrid) -> None:
        width = int(msg.info.width)
        height = int(msg.info.height)
        if width <= 0 or height <= 0 or len(msg.data) != width * height:
            return
        cells = np.asarray(msg.data, dtype=np.int8).reshape((height, width))
        orig = msg.info.origin
        oyaw = _yaw_from_quat(
            orig.orientation.x,
            orig.orientation.y,
            orig.orientation.z,
            orig.orientation.w,
        )
        encoded = {
            'width': width,
            'height': height,
            'resolution': float(msg.info.resolution),
            'origin': {
                'x': float(orig.position.x),
                'y': float(orig.position.y),
                'yaw': float(oyaw),
            },
            'data_b64': encode_grid_zlib_b64(cells),
        }
        with self._lock:
            self._live_grid_seq += 1
            self._live_grid_cache = encoded

    def _on_goal_status(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                return
            state = str(payload.get('state', '')).strip()
            gx = float(payload.get('goal_x', 0.0))
            gy = float(payload.get('goal_y', 0.0))
            reason = str(payload.get('reason', '') or state)
        except (TypeError, ValueError, json.JSONDecodeError):
            return

        with self._lock:
            self._goal_status_str = state
            self._goal_status_ts = self._clock()

        if state not in ('arrived', 'plan_failed', 'blocked_timeout'):
            return

        done_cb: Callable[[bool, str], None] | None = None
        ok = state == 'arrived'
        with self._lock:
            if self._active_goal is None:
                return
            _, tx, ty, cb = self._active_goal
            # NavfnPlanner 允许在 tolerance (0.5~0.8m) 内吸附到最近可达栅格点，放宽终点状态匹配容差
            if math.hypot(gx - tx, gy - ty) > 1.20:
                return
            self._active_goal = None
            done_cb = cb

        if done_cb is not None:
            done_cb(ok, 'arrived' if ok else reason)

    def publish_direct_cmd_vel(self, vx: float, wz: float) -> None:
        with self._lock:
            now = self._clock()
            dt = max(0.0, min(0.2, now - self._dr_last_ts))
            self._dr_last_ts = now
            yaw = self._chassis_yaw or 0.0
            if abs(self._dr_vx) > 1e-4:
                self._dr_x += self._dr_vx * math.cos(yaw) * dt
                self._dr_y += self._dr_vx * math.sin(yaw) * dt
            self._dr_vx = float(vx)
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self._direct_cmd_pub.publish(msg)

    def publish_gated_cmd_vel(self, vx: float, wz: float) -> None:
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        self._gated_cmd_pub.publish(msg)

    def publish_raw_u(self, u_vy: float, u_wz: float) -> None:
        msg = Twist()
        msg.linear.x = max(-1.0, min(1.0, float(u_vy)))
        msg.angular.z = max(-1.0, min(1.0, float(u_wz)))
        self._raw_u_pub.publish(msg)

    def set_estop(self, enabled: bool) -> None:
        self._estop_pub.publish(Bool(data=bool(enabled)))

    def get_pose(self) -> tuple[float, float, float] | None:
        for child_frame in ('base_footprint', 'imu_link'):
            try:
                tf = self._tf_buffer.lookup_transform('map', child_frame, Time())
                t = tf.transform.translation
                r = tf.transform.rotation
                return (float(t.x), float(t.y), _yaw_from_quat(r.x, r.y, r.z, r.w))
            except Exception:  # noqa: BLE001
                continue
        with self._lock:
            if self._backend_pose is not None:
                pose, ts = self._backend_pose
                if self._clock() - ts <= 3.0:
                    return pose
            if self._chassis_yaw is not None:
                return (round(self._dr_x, 4), round(self._dr_y, 4), round(self._chassis_yaw, 4))
        return (0.0, 0.0, 0.0)

    def is_nav_ready(self) -> bool:
        with self._lock:
            return self._nav_ready

    def get_live_grid(self) -> tuple[int, dict[str, Any]] | None:
        with self._lock:
            if self._live_grid_cache is None:
                return None
            return self._live_grid_seq, dict(self._live_grid_cache)

    def call_save_map(self, staging_dir: Path, timeout_s: float = 30.0) -> tuple[bool, str]:
        del staging_dir
        if not self._save_client.wait_for_service(timeout_sec=5.0):
            return False, '/zhao_lio/backend/save_map 服务未就绪'
        ev = threading.Event()
        holder: dict[str, Any] = {}

        fut = self._save_client.call_async(Trigger.Request())

        def _done(f):
            try:
                res = f.result()
                holder['ok'] = bool(res.success)
                holder['msg'] = str(res.message)
            except Exception as exc:  # noqa: BLE001
                holder['ok'] = False
                holder['msg'] = str(exc)
            ev.set()

        fut.add_done_callback(_done)
        if not ev.wait(timeout=timeout_s):
            return False, '调用 save_map 超时'
        return holder.get('ok', False), holder.get('msg', '')

    def send_goal(
        self,
        x: float,
        y: float,
        yaw: float,
        on_done: Callable[[bool, str], None],
    ) -> None:
        if not self.is_nav_ready():
            on_done(False, '定位闸门未就绪')
            return

        tx = float(x)
        ty = float(y)
        tyaw = float(yaw)
        with self._lock:
            self._goal_seq += 1
            self._active_goal = (self._goal_seq, tx, ty, on_done)

        goal = PoseStamped()
        goal.header.stamp = self.node.get_clock().now().to_msg()
        goal.header.frame_id = 'map'
        goal.pose.position.x = tx
        goal.pose.position.y = ty
        goal.pose.position.z = 0.0
        goal.pose.orientation.z = math.sin(tyaw / 2.0)
        goal.pose.orientation.w = math.cos(tyaw / 2.0)
        self._goal_pub.publish(goal)

    def cancel_goal(self) -> None:
        with self._lock:
            self._goal_seq += 1
            self._active_goal = None
        self._cancel_pub.publish(Empty())

    def publish_track_mode(self, enabled: bool) -> None:
        self._track_mode_pub.publish(Bool(data=bool(enabled)))

    def publish_tracks_reload(self) -> None:
        self._tracks_reload_pub.publish(Empty())

    def _on_person_state(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
            if not isinstance(payload, dict):
                return
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        with self._lock:
            self._person_state = (self._clock(), payload)

    def get_person_state(self) -> tuple[float, dict[str, Any]] | None:
        with self._lock:
            return self._person_state

    def publish_led_text(self, text: str) -> None:
        self._led_text_pub.publish(String(data=str(text)))

    def publish_led_eyes(self) -> None:
        self._led_eyes_pub.publish(Empty())

    @staticmethod
    def _calc_window_hz(times: deque[float], now: float, window_s: float = 2.0) -> tuple[float, float | None]:
        if not times:
            return 0.0, None
        last = times[-1]
        age = max(0.0, now - last)
        cutoff = now - window_s
        recent = [t for t in times if t >= cutoff]
        if len(recent) < 2:
            hz = (1.0 / window_s) if (len(recent) == 1 and age <= window_s) else 0.0
            return round(hz, 1), age
        span = max(0.2, recent[-1] - recent[0])
        return round((len(recent) - 1) / span, 1), age

    @staticmethod
    def _read_system_metrics() -> tuple[float | None, int | None]:
        load1 = None
        mem_pct = None
        try:
            load1 = round(os.getloadavg()[0], 2)
        except OSError:
            load1 = None
        try:
            mem_total = 0
            mem_avail = 0
            with open('/proc/meminfo', encoding='utf-8') as f:
                for line in f:
                    if line.startswith('MemTotal:'):
                        mem_total = int(line.split()[1])
                    elif line.startswith('MemAvailable:'):
                        mem_avail = int(line.split()[1])
            if mem_total > 0:
                mem_pct = int(round((1.0 - mem_avail / mem_total) * 100.0))
        except OSError:
            mem_pct = None
        return load1, mem_pct

    def get_diagnostics(self, active_group: str | None = None, estopped: bool = False) -> list[dict[str, Any]]:
        now = self._clock()
        with self._lock:
            scan_hz, scan_age = self._calc_window_hz(self._scan_times, now, window_s=2.0)
            scan_valid = self._scan_last_valid_bins
            scan_total = self._scan_last_total_bins

            yaw_hz, yaw_age = self._calc_window_hz(self._yaw_times, now, window_s=2.0)
            chassis_yaw = self._chassis_yaw

            gate_age = (now - self._gate_last_ts) if self._gate_last_ts > 0 else None
            nav_ready = self._nav_ready
            gate_payload = dict(self._gate_last_payload)

            backend_state = self._backend_state_str
            backend_state_age = (now - self._backend_state_ts) if self._backend_state_ts > 0 else None
            backend_pose_age = (
                (now - self._backend_pose[1]) if self._backend_pose is not None else None
            )

            goal_status = self._goal_status_str
            person_state = self._person_state
            led_state = self._led_state_str
            led_age = (now - self._led_state_ts) if self._led_state_ts > 0 else None

        # 轻量图查询（仅 0.5Hz 调用一次）
        try:
            planner_subs = int(self.node.count_subscribers('/goal_pose'))
            cam_pubs = int(self.node.count_publishers('/camera/image_raw/compressed'))
            led_subs = int(self.node.count_subscribers('/led/text'))
            lidar_raw_pubs = int(self.node.count_publishers('/sensors/raw/lidar'))
        except Exception:  # noqa: BLE001
            planner_subs = 0
            cam_pubs = 0
            led_subs = 0
            lidar_raw_pubs = 0

        modules: list[dict[str, Any]] = []

        # 1. MID-70 雷达与激光投影 (/scan)
        if scan_age is not None and scan_age <= 1.8 and scan_hz > 0.0:
            if scan_valid > 0:
                lidar_st = 'ok'
                lidar_detail = f'{scan_hz:.1f} Hz · {scan_valid}/{scan_total} 有效扇区'
            else:
                lidar_st = 'warn'
                lidar_detail = f'{scan_hz:.1f} Hz · 无有效回波（检查遮挡/高度）'
        else:
            lidar_st = 'error'
            if scan_age is None:
                drv_hint = '驱动已启动但无点云' if lidar_raw_pubs > 0 else '未检测到雷达驱动'
                lidar_detail = f'{drv_hint}，请检查 MID-70 网线与供电'
            else:
                lidar_detail = f'点云断流 {scan_age:.1f}s，请检查 MID-70 网线与供电'
        modules.append({
            'id': 'lidar',
            'name': 'MID-70 雷达',
            'status': lidar_st,
            'hz': scan_hz if lidar_st != 'error' else 0.0,
            'detail': lidar_detail,
        })

        # 2. 底盘串口与 IMU (/robot/yaw)
        if yaw_age is not None and yaw_age <= 1.8 and yaw_hz > 0.0:
            yaw_deg = math.degrees(chassis_yaw) if chassis_yaw is not None else 0.0
            imu_st = 'warn' if estopped else 'ok'
            imu_detail = (
                f'急停锁死 · {yaw_hz:.0f} Hz · 航向 {yaw_deg:+.1f}°'
                if estopped
                else f'{yaw_hz:.0f} Hz · 航向 {yaw_deg:+.1f}°'
            )
        else:
            imu_st = 'error'
            imu_detail = (
                '未收到串口 IMU 数据，请检查底盘串口'
                if yaw_age is None
                else f'底盘串口断流 {yaw_age:.1f}s'
            )
        modules.append({
            'id': 'chassis_imu',
            'name': '底盘串口 / IMU',
            'status': imu_st,
            'hz': yaw_hz if imu_st != 'error' else 0.0,
            'detail': imu_detail,
        })

        # 3. 3D 定位 (Zhao-LIO)
        if active_group == 'navigation':
            if lidar_st == 'error':
                loc_st = 'error'
                loc_detail = '等待雷达点云（雷达断流导致无法配准）'
            elif backend_state and 'trusted' in backend_state and 'untrusted' not in backend_state:
                if backend_pose_age is None or backend_pose_age <= 3.0:
                    loc_st = 'ok'
                    loc_detail = f'已锁定 ({backend_state})'
                else:
                    loc_st = 'warn'
                    loc_detail = f'位姿刷新滞后 {backend_pose_age:.1f}s ({backend_state})'
            elif backend_state:
                loc_st = 'warn'
                loc_detail = f'重定位中 ({backend_state})'
            elif backend_state_age is None and backend_pose_age is None:
                loc_st = 'warn'
                loc_detail = '等待首帧点云与重定位初值...'
            else:
                loc_st = 'warn'
                loc_detail = '正在初始化三维定位...'
        elif active_group == 'mapping':
            loc_st = 'error' if lidar_st == 'error' else 'ok'
            loc_detail = '雷达断流，建图暂停' if lidar_st == 'error' else '实时 3D 建图运行中'
        else:
            loc_st = 'idle'
            loc_detail = '待机（进入导航/建图后启动）'
        modules.append({
            'id': 'localization',
            'name': '3D 定位 (LIO)',
            'status': loc_st,
            'hz': None,
            'detail': loc_detail,
        })

        # 4. 定位安全闸门
        if active_group == 'navigation':
            if gate_age is None or gate_age > 3.0:
                gate_st = 'error'
                gate_detail = '安全闸门无心跳'
            elif nav_ready:
                gate_st = 'ok'
                gate_detail = '已放行 · 可自主导航'
            else:
                reason = str(gate_payload.get('state', '') or '等待定位可信')
                gate_st = 'warn'
                gate_detail = f'拦截保护中 ({reason})'
        else:
            gate_st = 'idle'
            gate_detail = '待机（仅导航模式启用）'
        modules.append({
            'id': 'safety_gate',
            'name': '定位安全闸门',
            'status': gate_st,
            'hz': None,
            'detail': gate_detail,
        })

        # 5. 规控节点 (A* + MINCO + MPC)
        if active_group == 'navigation':
            if planner_subs > 0:
                plan_st = 'ok'
                st_txt = f' · 状态={goal_status}' if goal_status else ' · 待命'
                plan_detail = f'在线 (6盘偏心包络{st_txt})'
            else:
                plan_st = 'error'
                plan_detail = '规控节点未响应 (/goal_pose 无订阅)'
        else:
            plan_st = 'idle'
            plan_detail = '待机（仅导航模式启用）'
        modules.append({
            'id': 'planner_mpc',
            'name': '规控 (MINCO+MPC)',
            'status': plan_st,
            'hz': None,
            'detail': plan_detail,
        })

        # 6. 相机与行人识别
        if active_group == 'navigation':
            if person_state is not None and (now - person_state[0]) <= 4.0:
                payload = person_state[1]
                has_p = bool(payload.get('has_person') or payload.get('detected') or payload.get('count', 0))
                cam_st = 'ok'
                cam_detail = '在线 · 检测到前方行人' if has_p else '在线 · 未检测到行人'
            elif cam_pubs > 0:
                cam_st = 'warn'
                cam_detail = '相机已出图，等待行人跟踪就绪'
            else:
                cam_st = 'warn'
                cam_detail = '未检测到相机图像流'
        else:
            cam_st = 'idle'
            cam_detail = '待机（仅导航模式启用）'
        modules.append({
            'id': 'camera_person',
            'name': '相机 / 行人识别',
            'status': cam_st,
            'hz': None,
            'detail': cam_detail,
        })

        # 7. BLE LED 表情屏
        if led_subs > 0:
            if led_state and led_age is not None and led_age <= 30.0:
                led_ok = ('connected' in led_state.lower() or 'ready' in led_state.lower() or 'ok' in led_state.lower())
                led_st = 'ok' if led_ok else 'warn'
                led_detail = f'在线 ({led_state})'
            else:
                led_st = 'ok'
                led_detail = '节点在线（等待指令）'
        else:
            led_st = 'warn'
            led_detail = 'LED 节点未运行'
        modules.append({
            'id': 'led_display',
            'name': 'LED 表情屏',
            'status': led_st,
            'hz': None,
            'detail': led_detail,
        })

        # 8. 板端算力与内存
        load1, mem_pct = self._read_system_metrics()
        sys_parts: list[str] = []
        sys_st = 'ok'
        if load1 is not None:
            sys_parts.append(f'负载 {load1:.2f}')
            if load1 >= 6.0:
                sys_st = 'warn'
        if mem_pct is not None:
            sys_parts.append(f'内存 {mem_pct}%')
            if mem_pct >= 88:
                sys_st = 'warn'
        modules.append({
            'id': 'system',
            'name': '板端系统负载',
            'status': sys_st,
            'hz': None,
            'detail': ' · '.join(sys_parts) if sys_parts else '运行正常',
        })

        return modules
