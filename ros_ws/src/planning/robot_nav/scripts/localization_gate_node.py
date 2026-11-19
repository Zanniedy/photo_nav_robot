#!/usr/bin/env python3
"""真机定位安全闸门。

导航栈只有在 map_localizer 报告 tracking 后才由 lifecycle manager 启动。
速度命令也必须经过本节点；定位丢失、导航栈未启动或命令超时都会输出零速。
"""

import json
import time

import rclpy
from geometry_msgs.msg import Twist
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.node import Node
from std_msgs.msg import String


LOCALIZED_STATES = frozenset(('tracking', 'localized', 'normal', 'obs_degraded'))


def zero_twist():
    return Twist()


class LocalizationGateNode(Node):
    def __init__(self):
        super().__init__('localization_gate')
        self.declare_parameter('state_topic', '/localizer/state')
        self.declare_parameter('input_cmd_vel_topic', '/localization_gate/input_cmd_vel')
        self.declare_parameter('output_cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('lifecycle_service', '/lifecycle_manager_navigation/manage_nodes')
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('state_timeout', 2.0)
        self.declare_parameter('publish_rate', 20.0)

        state_topic = self.get_parameter('state_topic').value
        input_topic = self.get_parameter('input_cmd_vel_topic').value
        output_topic = self.get_parameter('output_cmd_vel_topic').value
        service_name = self.get_parameter('lifecycle_service').value
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)
        self.state_timeout = float(self.get_parameter('state_timeout').value)

        self._state = 'lost'
        self._state_reason = '等待定位状态'
        self._localized = False
        self._last_state_time = 0.0
        self._last_cmd = None
        self._last_cmd_time = 0.0
        self._nav_ready = False
        self._nav_started = False
        self._lifecycle_future = None
        self._lifecycle_command = None
        self._desired_nav = False

        self.state_sub = self.create_subscription(String, state_topic, self._on_state, 10)
        self.cmd_sub = self.create_subscription(Twist, input_topic, self._on_cmd, 10)
        self.cmd_pub = self.create_publisher(Twist, output_topic, 10)
        self.status_pub = self.create_publisher(String, '/localization_gate/status', 10)
        self.lifecycle_client = self.create_client(ManageLifecycleNodes, service_name)
        self.timer = self.create_timer(1.0 / float(self.get_parameter('publish_rate').value), self._tick)

        self.get_logger().info(
            f'安全闸门启动：{state_topic} -> {input_topic} -> {output_topic}; '
            '初始状态 LOST，等待定位通过')

    def _on_state(self, message):
        try:
            payload = json.loads(message.data)
            state = str(payload.get('state', 'lost')).lower()
            reason = str(payload.get('why', ''))
        except (TypeError, ValueError, json.JSONDecodeError):
            words = message.data.strip().split()
            state = words[0].lower() if words else 'lost'
            reason = message.data.strip()

        localized = state in LOCALIZED_STATES
        changed = localized != self._localized or state != self._state
        self._state = state
        self._state_reason = reason
        self._last_state_time = time.monotonic()
        self._localized = localized
        if changed and not localized:
            self._last_cmd = None
            self._last_cmd_time = 0.0
        if changed:
            self._desired_nav = localized
            if localized:
                self.get_logger().info('定位通过，申请启动 Nav2')
            else:
                self.get_logger().warn(f'定位未通过（{state}），停止底盘并暂停 Nav2')

    def _on_cmd(self, message):
        if not self._localized:
            return
        self._last_cmd = message
        self._last_cmd_time = time.monotonic()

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
            self.get_logger().error(f'Nav2 lifecycle 调用失败: {exc}')
            success = False

        if self._lifecycle_command == ManageLifecycleNodes.Request.PAUSE:
            self._nav_ready = False
            if success:
                # PAUSE 后节点仍是已配置状态，下一次定位通过应使用 RESUME，
                # 不能再用 STARTUP（否则会重复 configure）。
                self._nav_started = True
            return

        if self._desired_nav and self._localized:
            self._nav_ready = success
            self._nav_started = self._nav_started or success
            if success:
                self.get_logger().info('Nav2 已启动，允许接受导航 goal')
            else:
                self.get_logger().error('Nav2 启动失败，继续保持零速')
        elif success:
            self._nav_started = True

    def _publish_status(self):
        message = String()
        message.data = json.dumps({
            'state': self._state,
            'localized': self._localized,
            'nav_ready': self._nav_ready,
            'cmd_fresh': self._last_cmd is not None and
                         time.monotonic() - self._last_cmd_time <= self.cmd_timeout,
            'reason': self._state_reason,
        }, ensure_ascii=False, separators=(',', ':'))
        self.status_pub.publish(message)

    def _tick(self):
        now = time.monotonic()
        state_fresh = self._last_state_time > 0.0 and now - self._last_state_time <= self.state_timeout
        if not state_fresh:
            self._localized = False
            self._desired_nav = False
            self._last_cmd = None

        if self._localized and self._desired_nav and not self._nav_ready:
            command = (ManageLifecycleNodes.Request.RESUME
                       if self._nav_started else ManageLifecycleNodes.Request.STARTUP)
            self._request_lifecycle(command)
        elif not self._localized and self._nav_started and self._nav_ready:
            self._request_lifecycle(ManageLifecycleNodes.Request.PAUSE)

        fresh_cmd = self._last_cmd is not None and now - self._last_cmd_time <= self.cmd_timeout
        if self._localized and self._nav_ready and fresh_cmd:
            self.cmd_pub.publish(self._last_cmd)
        else:
            self.cmd_pub.publish(zero_twist())
        self._publish_status()


def main():
    rclpy.init()
    node = LocalizationGateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(zero_twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
