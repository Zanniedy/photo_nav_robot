#!/usr/bin/env python3
"""真机定位安全闸门。

导航栈只有在 Zhao-LIO-X5 后端报告 localized/normal (trusted) 后才由 lifecycle manager 启动。
导航控制器速度命令经过本节点同步转发；定位丢失、导航栈未就绪或控制器心跳超时会立即下发零速刹停，
而在空闲态绝不持续刷零速，从而不干扰手机摇杆或人工遥控，也避免双定时器异步拍频抖动。
"""

import json
import time

import rclpy
from geometry_msgs.msg import Twist
try:
    from nav2_msgs.srv import ManageLifecycleNodes
except ImportError:
    ManageLifecycleNodes = None
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


LOCALIZED_STATES = frozenset(('tracking', 'localized', 'normal', 'obs_degraded'))


def zero_twist():
    return Twist()


def _is_nonzero_twist(msg: Twist) -> bool:
    return (
        abs(msg.linear.x) > 1e-4
        or abs(msg.linear.y) > 1e-4
        or abs(msg.angular.z) > 1e-4
    )


def parse_localization_state(raw: str) -> tuple[str, bool, str]:
    text = (raw or '').strip()
    trusted = True
    try:
        payload = json.loads(text)
        if not isinstance(payload, dict):
            raise ValueError('not object')
        state = str(payload.get('state', 'lost')).lower()
        reason = str(payload.get('why', ''))
        if payload.get('trusted') is False:
            trusted = False
    except (TypeError, ValueError, json.JSONDecodeError):
        words = text.lower().split()
        state = words[0] if words else 'lost'
        reason = text
        if 'untrusted' in words:
            trusted = False
    return state, (trusted and state in LOCALIZED_STATES), reason


def is_state_fresh(last_state_time: float, now: float, state_timeout: float) -> bool:
    if last_state_time <= 0.0:
        return False
    if state_timeout <= 0.0:
        return True
    return (now - last_state_time) <= state_timeout


class LocalizationGateNode(Node):
    def __init__(self, *, context=None):
        super().__init__('localization_gate', context=context)
        self.declare_parameter('state_topic', '/localizer/state')
        self.declare_parameter('input_cmd_vel_topic', '/localization_gate/input_cmd_vel')
        self.declare_parameter('output_cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('lifecycle_service', '/lifecycle_manager_navigation/manage_nodes')
        self.declare_parameter('cmd_timeout', 0.6)
        self.declare_parameter('state_timeout', -1.0)
        self.declare_parameter('state_transient_local', False)
        self.declare_parameter('publish_rate', 20.0)

        state_topic = self.get_parameter('state_topic').value
        input_topic = self.get_parameter('input_cmd_vel_topic').value
        output_topic = self.get_parameter('output_cmd_vel_topic').value
        service_name = str(self.get_parameter('lifecycle_service').value or '').strip()
        self._direct_mode = (service_name == '') or (ManageLifecycleNodes is None)
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        is_backend_latched = (
            bool(self.get_parameter('state_transient_local').value)
            or state_topic == '/zhao_lio/backend/state'
        )
        raw_timeout = float(self.get_parameter('state_timeout').value)
        if raw_timeout < 0.0:
            self.state_timeout = 0.0 if is_backend_latched else 2.0
        else:
            self.state_timeout = raw_timeout

        self._state = 'lost'
        self._state_reason = '等待定位状态'
        self._localized = False
        self._last_state_time = 0.0
        self._last_cmd = None
        self._last_cmd_time = 0.0
        self._active_stream = False
        self._nav_ready = False
        self._nav_started = False
        self._lifecycle_future = None
        self._lifecycle_command = None
        self._desired_nav = False

        state_qos = (
            QoSProfile(
                depth=1,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                reliability=ReliabilityPolicy.RELIABLE,
            )
            if is_backend_latched else 10
        )
        self.state_sub = self.create_subscription(String, state_topic, self._on_state, state_qos)
        self.cmd_sub = self.create_subscription(Twist, input_topic, self._on_cmd, 10)
        self.cmd_pub = self.create_publisher(Twist, output_topic, 10)
        self.status_pub = self.create_publisher(String, '/localization_gate/status', 10)
        self.lifecycle_client = (
            None if self._direct_mode
            else self.create_client(ManageLifecycleNodes, service_name)
        )
        self.timer = self.create_timer(
            1.0 / float(self.get_parameter('publish_rate').value), self._tick
        )

        mode_desc = '直通模式(无Nav2)' if self._direct_mode else f'Nav2生命周期({service_name})'
        self.get_logger().info(
            f'[定位安全闸门] 已启动({mode_desc})：{state_topic} -> {input_topic} -> {output_topic}；'
            '当前未定位，等待三维重定位通过...'
        )

    def _flush_stop_if_active(self) -> None:
        if self._active_stream:
            self.cmd_pub.publish(zero_twist())
            self._active_stream = False
        self._last_cmd = None
        self._last_cmd_time = 0.0

    def _on_state(self, message):
        state, localized, reason = parse_localization_state(message.data)
        changed = localized != self._localized or state != self._state
        self._state = state
        self._state_reason = reason
        self._last_state_time = time.monotonic()
        self._localized = localized
        if self._direct_mode:
            self._nav_ready = localized
            self._nav_started = self._nav_started or localized
        if not localized:
            self._flush_stop_if_active()
        if changed:
            self._desired_nav = localized
            if localized:
                if self._direct_mode:
                    self.get_logger().info('[定位安全闸门] 三维重定位已可信通过，直通放行规划控制速度')
                else:
                    self.get_logger().info('[定位安全闸门] 三维重定位已可信通过，申请激活全局规划器')
            else:
                self.get_logger().warn(
                    f'[定位安全闸门] 定位未就绪或不可信（状态={state}），拦截自动导航速度并刹停'
                )

    def _on_cmd(self, message: Twist):
        if not (self._localized and self._nav_ready):
            self._flush_stop_if_active()
            return
        now = time.monotonic()
        self._last_cmd = message
        self._last_cmd_time = now
        self.cmd_pub.publish(message)
        self._active_stream = _is_nonzero_twist(message)

    def _request_lifecycle(self, command):
        if self._lifecycle_future is not None:
            return
        if not self.lifecycle_client.service_is_ready():
            return
        request = ManageLifecycleNodes.Request()
        request.command = command
        self._lifecycle_command = command
        self._lifecycle_future = self.lifecycle_client.call_async(request)
        self._lifecycle_future.add_done_callback(self._on_lifecycle_result)

    def _on_lifecycle_result(self, future):
        self._lifecycle_future = None
        try:
            success = bool(future.result().success)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'[定位安全闸门] Nav2 生命周期服务调用失败: {exc}')
            success = False

        if self._lifecycle_command == ManageLifecycleNodes.Request.PAUSE:
            self._nav_ready = False
            if success:
                self._nav_started = True
            return

        if self._desired_nav and self._localized:
            self._nav_ready = success
            self._nav_started = self._nav_started or success
            if success:
                self.get_logger().info('[定位安全闸门] 全局规划器已就绪，允许下发导航目标 (/goal_pose)')
            else:
                self.get_logger().error('[定位安全闸门] 全局规划器激活失败，继续拦截导航速度')
        elif success:
            self._nav_started = True

    def _publish_status(self, now: float):
        message = String()
        message.data = json.dumps({
            'state': self._state,
            'localized': self._localized,
            'nav_ready': self._nav_ready,
            'cmd_fresh': self._last_cmd is not None and (now - self._last_cmd_time) <= self.cmd_timeout,
            'reason': self._state_reason,
        }, ensure_ascii=False, separators=(',', ':'))
        self.status_pub.publish(message)

    def _tick(self):
        now = time.monotonic()
        state_fresh = is_state_fresh(self._last_state_time, now, self.state_timeout)
        if not state_fresh:
            self._localized = False
            self._desired_nav = False
            if self._direct_mode:
                self._nav_ready = False
            self._flush_stop_if_active()

        if self._direct_mode:
            self._nav_ready = self._localized
        elif self._localized and self._desired_nav and not self._nav_ready:
            command = (
                ManageLifecycleNodes.Request.RESUME
                if self._nav_started
                else ManageLifecycleNodes.Request.STARTUP
            )
            self._request_lifecycle(command)
        elif not self._localized and self._nav_started and self._nav_ready:
            self._request_lifecycle(ManageLifecycleNodes.Request.PAUSE)

        if self._active_stream:
            if not (self._localized and self._nav_ready) or (now - self._last_cmd_time) > self.cmd_timeout:
                self._flush_stop_if_active()

        self._publish_status(now)


def main():
    rclpy.init()
    node = LocalizationGateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._flush_stop_if_active()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
