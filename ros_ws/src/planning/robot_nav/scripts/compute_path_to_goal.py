#!/usr/bin/python3

import json
import math
import os
from pathlib import Path
import yaml

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import LoadMap
from nav_msgs.msg import Path as NavPath
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformException, TransformListener


class ComputePathToGoal(Node):
    def __init__(self, *, context=None, parameter_overrides=None):
        super().__init__(
            'compute_path_to_goal',
            context=context,
            parameter_overrides=parameter_overrides,
        )
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('robot_base_frame', 'base_footprint')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('replan_topic', '/planning/replan')
        self.declare_parameter('path_topic', '/planning/global_path')
        self.declare_parameter('cancel_topic', '/planning/cancel')
        self.declare_parameter('status_topic', '/planning/goal_status')
        self.declare_parameter('action_name', 'compute_path_to_pose')
        self.declare_parameter('map_yaml_path', '')

        self.global_frame = self.get_parameter('global_frame').value
        self.robot_base_frame = self.get_parameter('robot_base_frame').value
        self.goal_topic = self.get_parameter('goal_topic').value
        self.replan_topic = self.get_parameter('replan_topic').value
        self.path_topic = self.get_parameter('path_topic').value
        self.cancel_topic = self.get_parameter('cancel_topic').value
        self.status_topic = self.get_parameter('status_topic').value
        self.action_name = self.get_parameter('action_name').value
        raw_map_yaml = str(self.get_parameter('map_yaml_path').value or '').strip()
        self.map_yaml_path = os.path.expanduser(raw_map_yaml) if raw_map_yaml else ''

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.action_client = ActionClient(self, ComputePathToPose, self.action_name)
        self.load_map_client = self.create_client(LoadMap, '/map_server/load_map')
        self.path_publisher = self.create_publisher(NavPath, self.path_topic, 10)
        self.status_publisher = self.create_publisher(String, self.status_topic, 10)
        self.goal_subscription = self.create_subscription(
            PoseStamped, self.goal_topic, self.goal_callback, 10
        )
        self.replan_subscription = self.create_subscription(
            PoseStamped, self.replan_topic, self.replan_callback, 10
        )
        self.cancel_subscription = self.create_subscription(
            Empty, self.cancel_topic, self.cancel_callback, 10
        )

        self._req_seq = 0
        self._active_handle = None
        self._active_goal_xy: tuple[float, float] | None = None
        self._last_pgm_mtime_ns: int | None = self._read_pgm_mtime_ns()
        if self.map_yaml_path:
            self._map_watch_timer = self.create_timer(4.0, self._check_map_updated)

    def _resolve_pgm_path(self) -> Path | None:
        if not self.map_yaml_path:
            return None
        ypath = Path(self.map_yaml_path)
        if not ypath.is_file():
            return None
        try:
            meta = yaml.safe_load(ypath.read_text(encoding='utf-8')) or {}
            img_rel = str(meta.get('image', 'map.pgm'))
            p = ypath.parent / img_rel
            return p if p.is_file() else None
        except Exception:  # noqa: BLE001
            return None

    def _read_pgm_mtime_ns(self) -> int | None:
        p = self._resolve_pgm_path()
        if p is None:
            return None
        try:
            return p.stat().st_mtime_ns
        except OSError:
            return None

    def _check_map_updated(self) -> None:
        mtime = self._read_pgm_mtime_ns()
        if mtime is None or mtime == self._last_pgm_mtime_ns:
            return
        self._last_pgm_mtime_ns = mtime
        if not self.load_map_client.service_is_ready():
            return
        req = LoadMap.Request()
        req.map_url = self.map_yaml_path
        self.get_logger().info(f'[地图热更新] 检测到二维栅格地图已局部更新，正在同步刷新 map_server: {self.map_yaml_path}')
        self.load_map_client.call_async(req)

    def _publish_status(self, state: str, goal_x: float, goal_y: float, reason: str = '') -> None:
        msg = String()
        msg.data = json.dumps(
            {
                'state': state,
                'goal_x': float(goal_x),
                'goal_y': float(goal_y),
                'reason': reason,
            },
            ensure_ascii=False,
            separators=(',', ':'),
        )
        self.status_publisher.publish(msg)

    def _publish_empty_path(self) -> None:
        empty = NavPath()
        empty.header.stamp = self.get_clock().now().to_msg()
        empty.header.frame_id = self.global_frame
        self.path_publisher.publish(empty)

    def _preempt_in_flight(self) -> int:
        self._req_seq += 1
        handle, self._active_handle = self._active_handle, None
        if handle is not None:
            handle.cancel_goal_async()
        return self._req_seq

    def cancel_callback(self, _msg: Empty) -> None:
        self._preempt_in_flight()
        gx, gy = self._active_goal_xy or (0.0, 0.0)
        self._active_goal_xy = None
        self._publish_empty_path()
        self._publish_status('canceled', gx, gy, 'canceled by request')
        self.get_logger().info('[全局规划] 已取消当前导航目标')

    def goal_callback(self, goal: PoseStamped) -> None:
        self._dispatch_plan(goal, is_replan=False)

    def replan_callback(self, goal: PoseStamped) -> None:
        self._dispatch_plan(goal, is_replan=True)

    def _dispatch_plan(self, goal: PoseStamped, *, is_replan: bool) -> None:
        gx = float(goal.pose.position.x)
        gy = float(goal.pose.position.y)
        if not goal.header.frame_id:
            goal.header.frame_id = self.global_frame
        if goal.header.frame_id != self.global_frame:
            reason = f'Ignoring goal in {goal.header.frame_id}; expected {self.global_frame}'
            self.get_logger().warn(reason)
            if not is_replan:
                self._publish_status('plan_failed', gx, gy, reason)
            return

        seq = self._preempt_in_flight()
        self._active_goal_xy = (gx, gy)

        try:
            transform = self.tf_buffer.lookup_transform(
                self.global_frame, self.robot_base_frame, rclpy.time.Time()
            )
        except TransformException as error:
            reason = f'Cannot get robot pose: {error}'
            self.get_logger().warn(reason)
            if not is_replan:
                self._publish_empty_path()
                self._publish_status('plan_failed', gx, gy, reason)
            return

        start = PoseStamped()
        start.header.stamp = self.get_clock().now().to_msg()
        start.header.frame_id = self.global_frame
        start.pose.position.x = transform.transform.translation.x
        start.pose.position.y = transform.transform.translation.y
        start.pose.position.z = transform.transform.translation.z
        start.pose.orientation = transform.transform.rotation

        request = ComputePathToPose.Goal()
        request.goal = goal
        request.start = start
        request.use_start = True
        request.planner_id = 'GridBased'

        if not self.action_client.wait_for_server(timeout_sec=2.0):
            reason = 'Nav2 compute_path_to_pose action is unavailable'
            self.get_logger().error(reason)
            if not is_replan:
                self._publish_empty_path()
                self._publish_status('plan_failed', gx, gy, reason)
            return

        tag = '主动绕障重规划' if is_replan else '请求路径'
        self.get_logger().info(
            f'[全局规划] {tag}: 起点({start.pose.position.x:.2f}, {start.pose.position.y:.2f}) '
            f'-> 终点({gx:.2f}, {gy:.2f})'
        )
        if not is_replan:
            self._publish_status('planning', gx, gy)
        future = self.action_client.send_goal_async(request)
        future.add_done_callback(
            lambda fut, s=seq, st=start, gl=goal, r=is_replan: self._on_goal_response(
                fut, s, st, gl, r
            )
        )

    def _build_optimistic_approach_path(
        self, start: PoseStamped, goal: PoseStamped, step: float = 0.25
    ) -> NavPath:
        """静态先验图被旧障碍/膨胀封堵时，生成带朝向状态的靠近引导路径，交由实时激光感知验证可达性。"""
        sx = float(start.pose.position.x)
        sy = float(start.pose.position.y)
        gx = float(goal.pose.position.x)
        gy = float(goal.pose.position.y)
        dx = gx - sx
        dy = gy - sy
        dist = math.hypot(dx, dy)
        yaw = math.atan2(dy, dx) if dist > 1e-4 else 0.0
        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)

        path = NavPath()
        path.header.frame_id = self.global_frame
        path.header.stamp = self.get_clock().now().to_msg()
        steps = max(1, int(math.ceil(dist / max(step, 0.05))))
        for i in range(steps + 1):
            ratio = i / float(steps)
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = sx + dx * ratio
            pose.pose.position.y = sy + dy * ratio
            pose.pose.position.z = 0.0
            if i == steps and (
                goal.pose.orientation.w != 0.0 or goal.pose.orientation.z != 0.0
            ):
                pose.pose.orientation = goal.pose.orientation
            else:
                pose.pose.orientation.z = qz
                pose.pose.orientation.w = qw
            path.poses.append(pose)
        return path

    def _on_goal_response(
        self,
        future,
        seq: int,
        start: PoseStamped,
        goal: PoseStamped,
        is_replan: bool,
    ) -> None:
        gx = float(goal.pose.position.x)
        gy = float(goal.pose.position.y)
        try:
            goal_handle = future.result()
        except Exception as error:  # noqa: BLE001
            if seq == self._req_seq and not is_replan:
                reason = f'Failed to send planning request: {error}'
                self.get_logger().error(reason)
                self._publish_empty_path()
                self._publish_status('plan_failed', gx, gy, reason)
            return

        if goal_handle is None or not goal_handle.accepted:
            if seq == self._req_seq and not is_replan:
                reason = 'Nav2 rejected the planning request'
                self.get_logger().error(reason)
                self._publish_empty_path()
                self._publish_status('plan_failed', gx, gy, reason)
            return

        if seq != self._req_seq:
            goal_handle.cancel_goal_async()
            return

        self._active_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda fut, s=seq, st=start, gl=goal, r=is_replan: self._on_result(
                fut, s, st, gl, r
            )
        )

    def _on_result(
        self,
        future,
        seq: int,
        start: PoseStamped,
        goal: PoseStamped,
        is_replan: bool,
    ) -> None:
        if seq != self._req_seq:
            return
        self._active_handle = None
        gx = float(goal.pose.position.x)
        gy = float(goal.pose.position.y)
        try:
            result = future.result().result
        except Exception as error:  # noqa: BLE001
            reason = f'Planning failed: {error}'
            self.get_logger().error(reason)
            if not is_replan:
                self._publish_empty_path()
                self._publish_status('plan_failed', gx, gy, reason)
            return

        if result.path.poses:
            self.path_publisher.publish(result.path)
            self.get_logger().info(
                f'[全局规划] {"绕障重规划成功" if is_replan else "规划成功"}: '
                f'共 {len(result.path.poses)} 个航点，耗时 '
                f'{result.planning_time.sec + result.planning_time.nanosec * 1e-9:.3f}s'
            )
        elif not is_replan:
            approach = self._build_optimistic_approach_path(start, goal)
            self.path_publisher.publish(approach)
            self.get_logger().warn(
                f'[全局规划] 静态地图暂未搜到通路，不盲信静态地图：已下发 {len(approach.poses)} 点'
                f'靠近引导路径 -> ({gx:.2f}, {gy:.2f})，交由实时激光感知靠近验证是否可达'
            )
        else:
            self.get_logger().warn('[全局规划] 绕障重规划暂未搜到新全局通路，继续由局部控制器探索绕行')


def main(args=None):
    rclpy.init(args=args)
    node = ComputePathToGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
