import json
import math
from pathlib import Path
import threading
import time
from typing import Any, Callable

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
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
        self._gated_cmd_pub = self.node.create_publisher(
            Twist, '/localization_gate/input_cmd_vel', 10
        )
        self._estop_pub = self.node.create_publisher(Bool, '/robot/estop', transient_qos)
        self._goal_pub = self.node.create_publisher(PoseStamped, '/goal_pose', 10)
        self._cancel_pub = self.node.create_publisher(Empty, '/planning/cancel', 10)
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
        self._pose_sub = self.node.create_subscription(
            PoseStamped, '/zhao_lio/backend/pose', self._on_backend_pose, 10
        )
        self._yaw_sub = self.node.create_subscription(
            Float32, '/robot/yaw', self._on_chassis_yaw, 10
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

        self._save_client = self.node.create_client(Trigger, '/zhao_lio/backend/save_map')

        self._executor: MultiThreadedExecutor | None = None
        self._spin_thread: threading.Thread | None = None
        if spin_in_background:
            self._executor = MultiThreadedExecutor(num_threads=2, context=context)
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
        try:
            payload = json.loads(msg.data)
            ready = bool(payload.get('nav_ready', False))
        except (TypeError, ValueError, json.JSONDecodeError):
            ready = False
        with self._lock:
            self._nav_ready = ready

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
