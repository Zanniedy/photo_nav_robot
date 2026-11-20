import json
import math
from pathlib import Path
import threading
import time
from typing import Any, Callable

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger
import tf2_ros

from robot_remote.map_store import encode_grid_zlib_b64


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class RosAdapter:
    """进程内唯一 rclpy 适配器，连接底盘速度、安全闸门、TF/后端位姿、2D栅格与 Nav2。"""

    def __init__(self, node_name: str = 'mobile_gateway_ros'):
        self._owns_rclpy = False
        if not rclpy.ok():
            rclpy.init()
            self._owns_rclpy = True

        self.node = Node(node_name)
        self._lock = threading.RLock()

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

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self.node)

        self._backend_pose: tuple[tuple[float, float, float], float] | None = None
        # 纯控制模式下（无 SLAM TF）用底盘实测 /robot/yaw 与指令积分提供平滑视觉反馈
        self._chassis_yaw: float | None = None
        self._dr_x: float = 0.0
        self._dr_y: float = 0.0
        self._dr_last_ts: float = time.monotonic()
        self._dr_vx: float = 0.0
        self._nav_ready = False
        self._live_grid_seq = 0
        self._live_grid_cache: dict[str, Any] | None = None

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

        self._save_client = self.node.create_client(Trigger, '/zhao_lio/backend/save_map')
        self._nav_client = ActionClient(self.node, NavigateToPose, '/navigate_to_pose')
        self._goal_handle = None
        self._goal_seq = 0

        self._executor = MultiThreadedExecutor(num_threads=2)
        self._executor.add_node(self.node)
        self._spin_thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin_thread.start()
        self.set_estop(False)

    def close(self) -> None:
        self._executor.shutdown()
        self.node.destroy_node()
        if self._owns_rclpy and rclpy.ok():
            rclpy.try_shutdown()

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
            self._backend_pose = (pose, time.monotonic())

    def _on_chassis_yaw(self, msg: Float32) -> None:
        # MCU Yaw 单位为度且顺时针为正，转换为右手系弧度（逆时针为正）
        yaw_rad = -math.radians(float(msg.data))
        yaw_norm = math.atan2(math.sin(yaw_rad), math.cos(yaw_rad))
        now = time.monotonic()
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

    def publish_direct_cmd_vel(self, vx: float, wz: float) -> None:
        with self._lock:
            now = time.monotonic()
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
                if time.monotonic() - ts <= 3.0:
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
        if not self._nav_client.wait_for_server(timeout_sec=1.0):
            on_done(False, 'Nav2 NavigateToPose 服务未在线')
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)

        with self._lock:
            self._goal_seq += 1
            seq = self._goal_seq
            self._goal_handle = None

        def _on_result(fut):
            try:
                status = fut.result().status
            except Exception as exc:  # noqa: BLE001
                on_done(False, f'获取导航结果异常: {exc}')
                return
            if status == GoalStatus.STATUS_SUCCEEDED:
                on_done(True, 'arrived')
            elif status == GoalStatus.STATUS_CANCELED:
                on_done(False, 'canceled')
            else:
                on_done(False, f'aborted(status={status})')

        def _on_accept(fut):
            try:
                handle = fut.result()
            except Exception as exc:  # noqa: BLE001
                on_done(False, f'发送目标异常: {exc}')
                return
            if handle is None or not handle.accepted:
                on_done(False, 'Nav2 拒绝了目标点')
                return
            with self._lock:
                if seq != self._goal_seq:
                    handle.cancel_goal_async()
                    return
                self._goal_handle = handle
            handle.get_result_async().add_done_callback(_on_result)

        self._nav_client.send_goal_async(goal).add_done_callback(_on_accept)

    def cancel_goal(self) -> None:
        with self._lock:
            self._goal_seq += 1
            handle, self._goal_handle = self._goal_handle, None
        if handle is not None:
            handle.cancel_goal_async()
