#!/usr/bin/env python3

from collections import deque
from dataclasses import dataclass
import heapq
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, Float64MultiArray, String
from tf2_ros import Buffer, TransformException, TransformListener


@dataclass
class Point:
    x: float
    y: float


@dataclass
class PathState:
    x: float
    y: float
    yaw: float
    curvature: float
    v_ref: float
    s: float


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def build_path_states(
    points: list[Point],
    max_speed: float,
    min_moving_speed: float,
    goal_distance: float | None = None,
) -> list[PathState]:
    """为轨迹每个采样点赋予完整 SE(2) 参考状态 (x, y, yaw, curvature, v_ref, s)。"""
    if not points:
        return []
    # 过滤紧邻重复点，保留首尾
    dedup: list[Point] = [points[0]]
    for pt in points[1:]:
        if math.hypot(pt.x - dedup[-1].x, pt.y - dedup[-1].y) > 1e-4:
            dedup.append(pt)
    if len(dedup) == 1:
        p = dedup[0]
        return [PathState(p.x, p.y, 0.0, 0.0, 0.0, 0.0)]

    n = len(dedup)
    s_arr = [0.0] * n
    for i in range(1, n):
        s_arr[i] = s_arr[i - 1] + math.hypot(
            dedup[i].x - dedup[i - 1].x, dedup[i].y - dedup[i - 1].y
        )

    # 使用跨度 ±2 弦向量估计切线朝向，消除 5cm 栅格离散锯齿
    yaws = [0.0] * n
    for i in range(n):
        lo = max(0, i - 2)
        hi = min(n - 1, i + 2)
        if lo == hi:
            yaws[i] = 0.0
        else:
            yaws[i] = math.atan2(dedup[hi].y - dedup[lo].y, dedup[hi].x - dedup[lo].x)

    # 计算平滑有符号曲率 d(yaw)/ds
    raw_k = [0.0] * n
    for i in range(n):
        lo = max(0, i - 2)
        hi = min(n - 1, i + 2)
        ds = s_arr[hi] - s_arr[lo]
        if ds > 1e-3:
            raw_k[i] = clamp(wrap_angle(yaws[hi] - yaws[lo]) / ds, -2.0, 2.0)

    smooth_k = [0.0] * n
    for i in range(n):
        lo = max(0, i - 2)
        hi = min(n - 1, i + 2)
        smooth_k[i] = sum(raw_k[lo:hi + 1]) / float(hi - lo + 1)

    total_dist = (
        float(goal_distance)
        if goal_distance is not None
        else s_arr[-1]
    )
    goal_scale = clamp(total_dist / 0.70, 0.55, 1.0) if total_dist < 0.70 else 1.0

    states: list[PathState] = []
    for i in range(n):
        v_curv = max_speed / (1.0 + 0.45 * abs(smooth_k[i]))
        v_ref = max(min_moving_speed, min(max_speed, v_curv * goal_scale))
        states.append(
            PathState(
                x=dedup[i].x,
                y=dedup[i].y,
                yaw=yaws[i],
                curvature=smooth_k[i],
                v_ref=v_ref,
                s=s_arr[i],
            )
        )
    return states


_DISK_OFFSET_CACHE: dict[int, tuple[np.ndarray, np.ndarray]] = {}


def _disk_offsets(radius_cells: int) -> tuple[np.ndarray, np.ndarray]:
    cached = _DISK_OFFSET_CACHE.get(radius_cells)
    if cached is not None:
        return cached
    grid = np.arange(-radius_cells, radius_cells + 1, dtype=np.int32)
    dr, dc = np.meshgrid(grid, grid, indexing='ij')
    mask = (dr * dr + dc * dc) <= (radius_cells * radius_cells)
    result = (dr[mask], dc[mask])
    _DISK_OFFSET_CACHE[radius_cells] = result
    return result


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def yaw_from_quaternion(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def transform_point(point, transform):
    rotation = transform.transform.rotation
    translation = transform.transform.translation
    yaw = yaw_from_quaternion(rotation.x, rotation.y, rotation.z, rotation.w)
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    return Point(
        translation.x + cosine * point.x - sine * point.y,
        translation.y + sine * point.x + cosine * point.y,
    )


def densify_polyline(points: list[Point], max_step: float = 0.10) -> list[Point]:
    if len(points) < 2:
        return list(points)
    out: list[Point] = [points[0]]
    for idx in range(len(points) - 1):
        p0 = points[idx]
        p1 = points[idx + 1]
        dx = p1.x - p0.x
        dy = p1.y - p0.y
        dist = math.hypot(dx, dy)
        if dist <= 1e-6:
            continue
        steps = max(1, int(math.ceil(dist / max_step)))
        for s in range(1, steps + 1):
            ratio = s / float(steps)
            out.append(Point(p0.x + dx * ratio, p0.y + dy * ratio))
    return out


def cubic_catmull_rom(points, samples_per_segment=3):
    if len(points) < 2:
        return list(points)
    padded = [points[0], *points, points[-1]]
    result = []
    for index in range(1, len(padded) - 2):
        p0, p1, p2, p3 = padded[index - 1:index + 3]
        for sample in range(samples_per_segment):
            t = sample / float(samples_per_segment)
            t2 = t * t
            t3 = t2 * t
            result.append(Point(
                0.5 * ((2.0 * p1.x) + (-p0.x + p2.x) * t
                       + (2.0 * p0.x - 5.0 * p1.x + 4.0 * p2.x - p3.x) * t2
                       + (-p0.x + 3.0 * p1.x - 3.0 * p2.x + p3.x) * t3),
                0.5 * ((2.0 * p1.y) + (-p0.y + p2.y) * t
                       + (2.0 * p0.y - 5.0 * p1.y + 4.0 * p2.y - p3.y) * t2
                       + (-p0.y + 3.0 * p1.y - 3.0 * p2.y + p3.y) * t3),
            ))
    result.append(points[-1])
    return result


class LocalGrid:
    def __init__(self, resolution, min_x, max_x, min_y, max_y):
        self.resolution = float(resolution)
        self.min_x = float(min_x)
        self.max_x = float(max_x)
        self.min_y = float(min_y)
        self.max_y = float(max_y)
        self.width = int(math.ceil((max_x - min_x) / resolution))
        self.height = int(math.ceil((max_y - min_y) / resolution))
        self.occ = np.zeros((self.height, self.width), dtype=np.uint8)

    def in_bounds_xy(self, x: float, y: float, margin: float = 0.0) -> bool:
        return (
            (self.min_x + margin) <= x <= (self.max_x - margin)
            and (self.min_y + margin) <= y <= (self.max_y - margin)
        )

    def cell(self, point):
        column = int(math.floor((point.x - self.min_x) / self.resolution))
        row = int(math.floor((point.y - self.min_y) / self.resolution))
        if row < 0 or row >= self.height or column < 0 or column >= self.width:
            return None
        return row, column

    def is_free_point(self, point: Point) -> bool:
        c = self.cell(point)
        return c is not None and self.occ[c[0], c[1]] == 0

    def center(self, cell):
        row, column = cell
        return Point(
            self.min_x + (column + 0.5) * self.resolution,
            self.min_y + (row + 0.5) * self.resolution,
        )

    def mark_obstacle(self, point, radius):
        self.mark_obstacles_xy(
            np.asarray([point.x], dtype=np.float32),
            np.asarray([point.y], dtype=np.float32),
            radius,
        )

    def mark_obstacles_xy(self, xs: np.ndarray, ys: np.ndarray, radius: float) -> None:
        if len(xs) == 0:
            return
        cols = np.floor((xs - self.min_x) / self.resolution).astype(np.int32)
        rows = np.floor((ys - self.min_y) / self.resolution).astype(np.int32)
        valid = (rows >= 0) & (rows < self.height) & (cols >= 0) & (cols < self.width)
        if not np.any(valid):
            return
        rows = rows[valid]
        cols = cols[valid]
        linear = np.unique(rows * self.width + cols)
        u_rows = linear // self.width
        u_cols = linear % self.width

        radius_cells = max(1, int(math.ceil(radius / self.resolution)))
        dr, dc = _disk_offsets(radius_cells)
        rr = (u_rows[:, None] + dr[None, :]).ravel()
        cc = (u_cols[:, None] + dc[None, :]).ravel()
        in_grid = (rr >= 0) & (rr < self.height) & (cc >= 0) & (cc < self.width)
        self.occ[rr[in_grid], cc[in_grid]] = 1

    def is_polyline_free(self, points: list[Point], self_clear_radius: float = 0.16) -> bool:
        if len(points) < 2:
            return False
        dense = densify_polyline(points, max_step=self.resolution * 0.6)
        r2 = self_clear_radius * self_clear_radius
        for pt in dense:
            if (pt.x * pt.x + pt.y * pt.y) <= r2:
                continue
            cell = self.cell(pt)
            if cell is None:
                return False
            if self.occ[cell[0], cell[1]] != 0:
                return False
        return True

    def neighbors(self, cell):
        row, column = cell
        for row_delta, column_delta, cost in (
                (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)):
            nr = row + row_delta
            nc = column + column_delta
            if 0 <= nr < self.height and 0 <= nc < self.width:
                yield (nr, nc), cost

    def _astar_single(
        self,
        start_cell: tuple[int, int],
        goal_cell: tuple[int, int],
        path_cells: set[tuple[int, int]],
        max_expansions: int = 3000,
    ) -> tuple[dict[tuple[int, int], tuple[int, int] | None], set[tuple[int, int]], bool]:
        occ = self.occ
        goal_pt = self.center(goal_cell)
        gx, gy = goal_pt.x, goal_pt.y
        inv_res = 1.0 / self.resolution
        queue = [(0.0, 0.0, start_cell)]
        parents: dict[tuple[int, int], tuple[int, int] | None] = {start_cell: None}
        costs = {start_cell: 0.0}
        closed: set[tuple[int, int]] = set()
        while queue and len(closed) < max_expansions:
            _, cost, current = heapq.heappop(queue)
            if current in closed:
                continue
            closed.add(current)
            if current == goal_cell:
                return parents, closed, False
            for candidate, step_cost in self.neighbors(current):
                if candidate in closed:
                    continue
                if candidate != start_cell and occ[candidate[0], candidate[1]] != 0:
                    continue
                path_penalty = 0.0 if candidate in path_cells else 0.25
                next_cost = cost + step_cost + path_penalty
                if next_cost >= costs.get(candidate, float('inf')):
                    continue
                costs[candidate] = next_cost
                parents[candidate] = current
                cx = self.min_x + (candidate[1] + 0.5) * self.resolution
                cy = self.min_y + (candidate[0] + 0.5) * self.resolution
                h = math.hypot(cx - gx, cy - gy) * inv_res
                heapq.heappush(queue, (next_cost + h, next_cost, candidate))
        exhausted = len(queue) == 0
        return parents, closed, exhausted

    @staticmethod
    def _trace_cells(
        parents: dict[tuple[int, int], tuple[int, int] | None], target: tuple[int, int]
    ) -> list[tuple[int, int]]:
        cells = []
        curr: tuple[int, int] | None = target
        while curr is not None:
            cells.append(curr)
            curr = parents[curr]
        cells.reverse()
        return cells

    def _find_first_reachable_bfs(
        self, start_cell: tuple[int, int], candidates: list[tuple[int, int]]
    ) -> tuple[int, int] | None:
        if not candidates:
            return None
        cand_set = set(candidates)
        occ = self.occ
        h, w = self.height, self.width
        visited = np.zeros((h, w), dtype=np.uint8)
        visited[start_cell[0], start_cell[1]] = 1
        q = deque([start_cell])
        found: set[tuple[int, int]] = set()
        while q:
            r, c = q.popleft()
            if (r, c) in cand_set:
                found.add((r, c))
                if (r, c) == candidates[0]:
                    return (r, c)
            for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)):
                nr, nc = r + dr, c + dc
                if 0 <= nr < h and 0 <= nc < w and visited[nr, nc] == 0 and occ[nr, nc] == 0:
                    visited[nr, nc] = 1
                    q.append((nr, nc))
        return next((gc for gc in candidates if gc in found), None)

    def plan(self, start, goal, path_cells):
        return self.plan_any(start, [goal], path_cells)

    def plan_any(self, start: Point, goals: list[Point], path_cells: set[tuple[int, int]]) -> list[Point]:
        start_cell = self.cell(start)
        if start_cell is None or not goals:
            return []
        occ = self.occ
        goal_cells: list[tuple[int, int]] = []
        seen_goals: set[tuple[int, int]] = set()
        for g in goals:
            gc = self.cell(g)
            if gc is None or gc in seen_goals:
                continue
            if gc != start_cell and occ[gc[0], gc[1]] != 0:
                continue
            seen_goals.add(gc)
            goal_cells.append(gc)
        if not goal_cells:
            return []

        parents, closed, exhausted = self._astar_single(start_cell, goal_cells[0], path_cells)
        if goal_cells[0] in closed:
            return [self.center(c) for c in self._trace_cells(parents, goal_cells[0])]

        for gc in goal_cells[1:]:
            if gc in closed:
                return [self.center(c) for c in self._trace_cells(parents, gc)]

        if exhausted or len(goal_cells) == 1:
            return []

        fallback_gc = self._find_first_reachable_bfs(start_cell, goal_cells[1:])
        if fallback_gc is None:
            return []
        parents2, closed2, _ = self._astar_single(
            start_cell, fallback_gc, path_cells, max_expansions=self.width * self.height
        )
        if fallback_gc not in closed2:
            return []
        return [self.center(c) for c in self._trace_cells(parents2, fallback_gc)]

    def message(self, frame_id, stamp):
        message = OccupancyGrid()
        message.header.frame_id = frame_id
        message.header.stamp = stamp
        message.info.resolution = self.resolution
        message.info.width = self.width
        message.info.height = self.height
        message.info.origin.position.x = self.min_x
        message.info.origin.position.y = self.min_y
        message.info.origin.orientation.w = 1.0
        message.data = (self.occ.astype(np.int8) * 100).ravel().tolist()
        return message


class LocalPathController(Node):
    def __init__(self, *, context=None, parameter_overrides=None):
        super().__init__(
            'local_path_controller',
            context=context,
            parameter_overrides=parameter_overrides,
        )
        self.global_frame = self.declare_parameter('global_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.global_path_topic = self.declare_parameter(
            'global_path_topic', '/planning/global_path').value
        self.local_path_topic = self.declare_parameter(
            'local_path_topic', '/planning/local_path').value
        self.replan_topic = self.declare_parameter(
            'replan_topic', '/planning/replan').value
        self.cancel_topic = self.declare_parameter(
            'cancel_topic', '/planning/cancel').value
        self.status_topic = self.declare_parameter(
            'status_topic', '/planning/goal_status').value
        self.cmd_topic = self.declare_parameter(
            'cmd_topic', '/localization_gate/input_cmd_vel').value
        self.scan_topic = self.declare_parameter('scan_topic', '/scan').value
        self.odom_topic = self.declare_parameter(
            'odom_topic', '/processing/odometry').value
        self.resolution = float(self.declare_parameter('grid_resolution', 0.05).value)
        self.local_min_x = float(self.declare_parameter('local_min_x', -2.5).value)
        self.local_max_x = float(self.declare_parameter('local_max_x', 4.2).value)
        self.local_min_y = float(self.declare_parameter('local_min_y', -2.8).value)
        self.local_max_y = float(self.declare_parameter('local_max_y', 2.8).value)
        self.local_horizon = float(self.declare_parameter('local_horizon', 2.2).value)
        self.robot_radius = float(self.declare_parameter('robot_radius', 0.26).value)
        self.obstacle_margin = float(self.declare_parameter('obstacle_margin', 0.10).value)
        self.tight_obstacle_margin = float(
            self.declare_parameter('tight_obstacle_margin', 0.02).value)
        self.detour_timeout = float(self.declare_parameter('detour_timeout', 1.5).value)
        self.replan_interval = float(self.declare_parameter('replan_interval', 2.5).value)
        self.max_speed = float(self.declare_parameter('max_speed', 0.26).value)
        self.min_moving_speed = float(self.declare_parameter('min_moving_speed', 0.15).value)
        self.max_angular_speed = float(self.declare_parameter('max_angular_speed', 0.72).value)
        self.moving_wz_floor = float(self.declare_parameter('moving_wz_floor', 0.42).value)
        self.wz_deadband = float(self.declare_parameter('wz_deadband', 0.08).value)
        self.min_in_place_wz = float(self.declare_parameter('min_in_place_wz', 0.46).value)
        self.max_in_place_wz = float(self.declare_parameter('max_in_place_wz', 0.49).value)
        self.rotate_enter_angle = float(self.declare_parameter('rotate_enter_angle', 2.05).value)
        self.rotate_exit_angle = float(self.declare_parameter('rotate_exit_angle', 1.35).value)
        self.max_acceleration = float(self.declare_parameter('max_acceleration', 1.20).value)
        self.max_deceleration = float(self.declare_parameter('max_deceleration', 1.80).value)
        self.max_angular_acceleration = float(
            self.declare_parameter('max_angular_acceleration', 5.00).value)
        self.lookahead = float(self.declare_parameter('lookahead', 0.60).value)
        self.goal_tolerance = float(self.declare_parameter('goal_tolerance', 0.22).value)
        self.blocked_timeout = float(self.declare_parameter('blocked_timeout', 14.0).value)
        self.control_rate = float(self.declare_parameter('control_rate', 20.0).value)
        self.scan_timeout = float(self.declare_parameter('scan_timeout', 0.6).value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.global_path: list[Point] = []
        self._goal_pose_msg: PoseStamped | None = None
        self._progress_idx: int = 0
        self._active_goal: Point | None = None
        self._needs_stop_flush = False
        self._rotating_in_place = False
        self._blocked_since: float | None = None
        self._last_replan_mono: float = 0.0
        self._best_goal_dist: float = float('inf')
        self._last_progress_mono: float = 0.0
        self._mono_clock = time.monotonic
        self._last_grid_pub_mono: float = 0.0
        self.scan = None
        self.last_scan_time = None
        self.current_speed = 0.0
        self.current_angular_speed = 0.0
        self.command_speed = 0.0
        self.command_angular_speed = 0.0
        self.last_step = self.get_clock().now()

        self.create_subscription(Path, self.global_path_topic, self.on_global_path, 10)
        self.create_subscription(Empty, self.cancel_topic, self.on_cancel, 10)
        self.create_subscription(
            LaserScan, self.scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 20)
        self.local_path_publisher = self.create_publisher(Path, self.local_path_topic, 10)
        self.replan_publisher = self.create_publisher(PoseStamped, self.replan_topic, 10)
        self.local_grid_publisher = self.create_publisher(
            OccupancyGrid, '/planning/local_grid', 5)
        self.reference_publisher = self.create_publisher(
            Float64MultiArray, '/planning/reference_state', 10)
        self.status_publisher = self.create_publisher(String, self.status_topic, 10)
        self.command_publisher = self.create_publisher(Twist, self.cmd_topic, 10)
        self.timer = self.create_timer(1.0 / self.control_rate, self.step)

    def _publish_status(self, state: str, goal: Point | None, reason: str = '') -> None:
        gx = float(goal.x) if goal is not None else 0.0
        gy = float(goal.y) if goal is not None else 0.0
        msg = String()
        msg.data = json.dumps(
            {
                'state': state,
                'goal_x': gx,
                'goal_y': gy,
                'reason': reason,
            },
            ensure_ascii=False,
            separators=(',', ':'),
        )
        self.status_publisher.publish(msg)

    def _clear_active_goal(self) -> None:
        was_active_or_moving = (
            self._active_goal is not None
            or abs(self.command_speed) > 1e-4
            or abs(self.command_angular_speed) > 1e-4
        )
        self.global_path = []
        self._goal_pose_msg = None
        self._progress_idx = 0
        self._active_goal = None
        self._rotating_in_place = False
        self._blocked_since = None
        self._best_goal_dist = float('inf')
        if was_active_or_moving:
            self._needs_stop_flush = True

    def on_global_path(self, message: Path) -> None:
        raw_pts = [Point(p.pose.position.x, p.pose.position.y) for p in message.poses]
        if not raw_pts:
            self._clear_active_goal()
            return
        new_goal = raw_pts[-1]
        is_same_goal = (
            self._active_goal is not None
            and math.hypot(new_goal.x - self._active_goal.x, new_goal.y - self._active_goal.y) < 0.45
        )
        self.global_path = densify_polyline(raw_pts, max_step=0.10)
        self._goal_pose_msg = message.poses[-1]
        self._progress_idx = 0
        self._active_goal = self.global_path[-1]
        self._needs_stop_flush = False
        if not is_same_goal:
            self._rotating_in_place = False
            self._blocked_since = None
            self._best_goal_dist = float('inf')
            self._last_progress_mono = self._mono_clock()
            self.get_logger().info(
                f'[路径跟踪] 收到全局路径，加密后共 {len(self.global_path)} 点，'
                f'终点=({self._active_goal.x:.2f}, {self._active_goal.y:.2f})'
            )
            self._publish_status('tracking', self._active_goal)
        else:
            # 保持 _blocked_since 不清零，确保狭窄通道紧凑余量连续生效直到常规余量真正恢复畅通
            self.get_logger().info(
                f'[路径跟踪] 已刷新全局绕障路径（共 {len(self.global_path)} 点），继续前往 '
                f'({self._active_goal.x:.2f}, {self._active_goal.y:.2f})'
            )

    def _maybe_request_global_replan(self, mono_now: float) -> None:
        if self._active_goal is None:
            return
        if (mono_now - self._last_replan_mono) < self.replan_interval:
            return
        self._last_replan_mono = mono_now
        req = PoseStamped()
        req.header.stamp = self.get_clock().now().to_msg()
        req.header.frame_id = self.global_frame
        req.pose.position.x = float(self._active_goal.x)
        req.pose.position.y = float(self._active_goal.y)
        if self._goal_pose_msg is not None:
            req.pose.orientation = self._goal_pose_msg.pose.orientation
        else:
            req.pose.orientation.w = 1.0
        self.get_logger().info(
            f'[路径跟踪] 局部受阻触发主动重规划 -> ({self._active_goal.x:.2f}, {self._active_goal.y:.2f})'
        )
        self.replan_publisher.publish(req)

    def on_cancel(self, _message: Empty) -> None:
        prev_goal = self._active_goal
        self._clear_active_goal()
        self.get_logger().info('[路径跟踪] 收到取消指令，正在平缓刹停')
        self._publish_status('canceled', prev_goal, 'canceled by request')

    def on_scan(self, message):
        self.scan = message
        self.last_scan_time = self.get_clock().now()

    def on_odom(self, message):
        self.current_speed = message.twist.twist.linear.x
        self.current_angular_speed = message.twist.twist.angular.z

    def lookup_transform(self, target_frame, source_frame):
        try:
            return self.tf_buffer.lookup_transform(
                target_frame, source_frame, rclpy.time.Time())
        except TransformException:
            return None

    def transform_path_to_base(self) -> list[Point]:
        transform = self.lookup_transform(self.base_frame, self.global_frame)
        if transform is None or not self.global_path:
            return []
        rotation = transform.transform.rotation
        translation = transform.transform.translation
        yaw = yaw_from_quaternion(rotation.x, rotation.y, rotation.z, rotation.w)
        cosine = math.cos(yaw)
        sine = math.sin(yaw)
        tx = translation.x
        ty = translation.y
        return [
            Point(tx + cosine * p.x - sine * p.y, ty + sine * p.x + cosine * p.y)
            for p in self.global_path
        ]

    def _update_progress_index(self, path_points: list[Point]) -> int:
        search_end = min(len(path_points), self._progress_idx + 45)
        best_idx = self._progress_idx
        best_d2 = float('inf')
        for idx in range(self._progress_idx, search_end):
            pt = path_points[idx]
            d2 = pt.x * pt.x + pt.y * pt.y
            if d2 < best_d2:
                best_d2 = d2
                best_idx = idx
        self._progress_idx = best_idx
        return best_idx

    def _collect_in_grid_segment(
        self, path_points: list[Point], start_idx: int, grid: LocalGrid, max_arc: float
    ) -> list[Point]:
        if not path_points:
            return []
        seg: list[Point] = [path_points[start_idx]]
        arc = 0.0
        for idx in range(start_idx + 1, len(path_points)):
            prev = path_points[idx - 1]
            curr = path_points[idx]
            if not grid.in_bounds_xy(curr.x, curr.y, margin=self.resolution):
                break
            arc += math.hypot(curr.x - prev.x, curr.y - prev.y)
            seg.append(curr)
            if arc >= max_arc:
                break
        return seg

    def plan_local_trajectory(
        self, path_points: list[Point], grid: LocalGrid, *, allow_wide_lateral: bool = False
    ) -> list[Point]:
        if not path_points:
            return []
        best_idx = self._update_progress_index(path_points)
        horizon_points = self._collect_in_grid_segment(
            path_points, best_idx, grid, self.local_horizon
        )
        direct_chain = [Point(0.0, 0.0), *horizon_points] if horizon_points else []
        if direct_chain and grid.is_polyline_free(direct_chain):
            # 前方全局路径畅通：100% 严格沿全局规划轨迹行驶
            return direct_chain

        # 前方出现实时障碍：主动在更大局部视界内寻找越障汇回点或侧向绕行点
        extended_seg = self._collect_in_grid_segment(path_points, best_idx, grid, 4.5)
        if not extended_seg:
            return []

        path_cells = set()
        for pt in extended_seg:
            cell = grid.cell(pt)
            if cell is not None:
                path_cells.add(cell)

        # 定位第一个受阻点索引，优先选择越过障碍物之后的无碰撞原路径点
        first_blocked = 0
        for idx, pt in enumerate(extended_seg):
            if math.hypot(pt.x, pt.y) > 0.16 and not grid.is_free_point(pt):
                first_blocked = idx
                break

        after_obs = [
            pt
            for pt in extended_seg[first_blocked + 1:]
            if math.hypot(pt.x, pt.y) >= 0.35 and grid.is_free_point(pt)
        ]
        candidate_goals: list[Point] = []
        if after_obs:
            # 先尝试远端汇回点（跨过整个障碍），再尝试中段与首端无碰撞点
            candidate_goals.append(after_obs[-1])
            if len(after_obs) >= 3:
                candidate_goals.append(after_obs[len(after_obs) // 2])
            if after_obs[0] is not after_obs[-1]:
                candidate_goals.append(after_obs[0])
        elif grid.is_free_point(extended_seg[-1]):
            candidate_goals.append(extended_seg[-1])

        # 同时将路径法向左右两侧的安全绕行子目标按优先级并入单次搜索列表（避免多次全图搜索卡顿）
        anchors = [extended_seg[-1]]
        if len(extended_seg) >= 4:
            anchors.append(extended_seg[len(extended_seg) // 2])
        lateral_offsets = (
            (0.30, -0.30, 0.55, -0.55, 0.85, -0.85, 1.15, -1.15, 1.50, -1.50, 1.85, -1.85, 2.20, -2.20)
            if allow_wide_lateral
            else (0.30, -0.30, 0.55, -0.55, 0.85, -0.85, 1.15, -1.15, 1.50, -1.50, 1.80, -1.80)
        )
        for anchor in anchors:
            norm = math.hypot(anchor.x, anchor.y)
            if norm > 1e-3:
                tx, ty = anchor.x / norm, anchor.y / norm
            else:
                tx, ty = 1.0, 0.0
            nx, ny = -ty, tx
            for off in lateral_offsets:
                cand = Point(anchor.x + nx * off, anchor.y + ny * off)
                if grid.in_bounds_xy(cand.x, cand.y, margin=self.resolution) and grid.is_free_point(cand):
                    candidate_goals.append(cand)

        detour = grid.plan_any(Point(0.0, 0.0), candidate_goals, path_cells)
        return cubic_catmull_rom(detour) if detour else []

    def build_grid(self, path_points, *, margin_override: float | None = None):
        del path_points
        grid = LocalGrid(self.resolution, self.local_min_x, self.local_max_x,
                         self.local_min_y, self.local_max_y)
        if self.scan is None or not self.scan.ranges:
            return grid
        transform = self.lookup_transform(self.base_frame, self.scan.header.frame_id)
        if transform is None:
            return grid

        ranges = np.asarray(self.scan.ranges, dtype=np.float32)
        n = len(ranges)
        angles = self.scan.angle_min + np.arange(n, dtype=np.float32) * self.scan.angle_increment
        valid = np.isfinite(ranges) & (ranges >= self.scan.range_min) & (ranges <= self.scan.range_max)
        if not np.any(valid):
            return grid

        r_valid = ranges[valid]
        a_valid = angles[valid]
        sx = r_valid * np.cos(a_valid)
        sy = r_valid * np.sin(a_valid)

        rotation = transform.transform.rotation
        translation = transform.transform.translation
        yaw = yaw_from_quaternion(rotation.x, rotation.y, rotation.z, rotation.w)
        c = math.cos(yaw)
        s = math.sin(yaw)
        bx = translation.x + c * sx - s * sy
        by = translation.y + s * sx + c * sy

        keep = bx > -0.8
        margin = self.obstacle_margin if margin_override is None else float(margin_override)
        obstacle_radius = self.robot_radius + margin
        grid.mark_obstacles_xy(bx[keep], by[keep], obstacle_radius)
        return grid

    def publish_path(self, points, stamp):
        message = Path()
        message.header.frame_id = self.base_frame
        message.header.stamp = stamp
        states = (
            points
            if (points and isinstance(points[0], PathState))
            else build_path_states(points, self.max_speed, self.min_moving_speed)
        )
        for st in states:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = st.x
            pose.pose.position.y = st.y
            pose.pose.orientation.z = math.sin(st.yaw / 2.0)
            pose.pose.orientation.w = math.cos(st.yaw / 2.0)
            message.poses.append(pose)
        self.local_path_publisher.publish(message)

    def _maybe_publish_grid(self, grid: LocalGrid, stamp) -> None:
        mono_now = self._mono_clock()
        if (mono_now - self._last_grid_pub_mono) >= 0.25:
            self.local_grid_publisher.publish(grid.message(self.base_frame, stamp))
            self._last_grid_pub_mono = mono_now

    def limit_rate(self, target, current, acceleration, dt):
        if dt <= 0.0:
            return target
        limit = acceleration * dt
        return current + clamp(target - current, -limit, limit)

    def _select_lookahead_point(self, path_points: list[Point]) -> Point:
        for pt in path_points:
            if math.hypot(pt.x, pt.y) >= self.lookahead:
                return pt
        return path_points[-1]

    def _select_reference_state(
        self, states: list[PathState], arc_ahead: float
    ) -> tuple[PathState, PathState]:
        """返回 (近端对齐状态, 前瞻参考状态)，按弧长单调推进。"""
        near = states[0]
        for st in states:
            if st.s >= 0.15:
                near = st
                break
        else:
            near = states[-1]

        ref = states[-1]
        for st in states:
            if st.s >= arc_ahead:
                ref = st
                break
        return near, ref

    def control_from_path(self, path_points, dt, true_goal_distance=None):
        if not path_points:
            next_speed = self.limit_rate(0.0, self.command_speed,
                                         self.max_deceleration, dt)
            next_angular_speed = self.limit_rate(0.0, self.command_angular_speed,
                                                 self.max_angular_acceleration, dt)
            acc = (next_speed - self.command_speed) / max(dt, 1e-3)
            self.command_speed = next_speed
            self.command_angular_speed = next_angular_speed
            return next_speed, next_angular_speed, acc

        distance_to_goal = (
            float(true_goal_distance)
            if true_goal_distance is not None
            else math.hypot(path_points[-1].x, path_points[-1].y)
        )
        if distance_to_goal < self.goal_tolerance:
            self._rotating_in_place = False
            target_speed = 0.0
            target_angular_speed = 0.0
        else:
            states = (
                path_points
                if isinstance(path_points[0], PathState)
                else build_path_states(
                    path_points,
                    self.max_speed,
                    self.min_moving_speed,
                    goal_distance=distance_to_goal,
                )
            )
            dyn_lookahead = clamp(
                self.lookahead * 0.78 + 0.70 * abs(self.command_speed),
                0.45,
                0.78,
            )
            near, ref = self._select_reference_state(states, dyn_lookahead)

            bearing = math.atan2(ref.y, ref.x)
            abs_bearing = abs(bearing)

            # 仅当目标路径真正位于车体正后方（> ~117°）时才先原地掉头，
            # 且在 |bearing| < ~77° 时即提前切入同步 (v, yaw) 弧线跟踪，数学上彻底杜绝过冲左右摆动
            if abs_bearing > self.rotate_enter_angle:
                self._rotating_in_place = True
            elif abs_bearing < self.rotate_exit_angle:
                self._rotating_in_place = False

            if self._rotating_in_place:
                target_speed = 0.0
                raw_wz = clamp(
                    0.50 * abs_bearing, self.min_in_place_wz, self.max_in_place_wz
                )
                target_angular_speed = math.copysign(raw_wz, bearing)
            else:
                # SE(2) 状态对齐：融合路径切线朝向 ref.yaw、前瞻视线角 bearing、近端横向偏差 e_y
                e_theta = wrap_angle(ref.yaw)
                # 在近端切线坐标系下的有符号横向误差（路径在车左侧为正）
                e_y = near.y * math.cos(near.yaw) - near.x * math.sin(near.yaw)
                v_eff = max(self.min_moving_speed, abs(self.command_speed))
                stanley_term = math.atan2(1.40 * e_y, v_eff + 0.25)
                psi_err = wrap_angle(0.55 * e_theta + 0.45 * bearing + stanley_term)

                # v 与 yaw 同步连续耦合：不停车换向，始终带速度沿圆弧对齐每一个路径状态
                align_cos = max(math.cos(psi_err), 0.0)
                target_speed = max(
                    self.min_moving_speed,
                    ref.v_ref * (0.50 + 0.50 * align_cos),
                )

                # 曲率前馈 (v * kappa) + 状态朝向比例 + 实测角速度阻尼（抑制过冲与摆动）
                omega_raw = (
                    target_speed * ref.curvature
                    + 1.15 * psi_err
                    - 0.15 * self.current_angular_speed
                )
                abs_raw = abs(omega_raw)
                if abs_raw < self.wz_deadband and abs(psi_err) < 0.07:
                    # 对齐在 ±4° 内直接走稳直线，零微摆
                    target_angular_speed = 0.0
                else:
                    # 匹配底盘行进中 robot_bridge 线性衰减后的 MCU 死区：
                    # 将非零纠偏平滑映射到 [moving_wz_floor, max_angular_speed]，确保边走边转即时响应
                    denom = max(self.max_angular_speed - self.wz_deadband, 0.15)
                    ratio = clamp((abs_raw - self.wz_deadband) / denom, 0.0, 1.0)
                    mag = self.moving_wz_floor + (
                        self.max_angular_speed - self.moving_wz_floor
                    ) * ratio
                    target_angular_speed = math.copysign(
                        min(mag, self.max_angular_speed), omega_raw
                    )

        next_speed = self.limit_rate(
            target_speed, self.command_speed,
            self.max_acceleration if abs(target_speed) >= abs(self.command_speed)
            else self.max_deceleration, dt)
        next_angular_speed = self.limit_rate(
            target_angular_speed, self.command_angular_speed,
            self.max_angular_acceleration, dt)
        acceleration = (next_speed - self.command_speed) / max(dt, 1e-3)
        self.command_speed = next_speed
        self.command_angular_speed = next_angular_speed
        return next_speed, next_angular_speed, acceleration

    def publish_decelerating_stop(self, stamp, dt) -> bool:
        """减速并发布速度；若已归零则发出最后一帧零速并返回 True。"""
        speed, angular_speed, _ = self.control_from_path([], dt)
        settled = abs(speed) < 1e-3 and abs(angular_speed) < 1e-3
        if settled:
            speed = 0.0
            angular_speed = 0.0
            self.command_speed = 0.0
            self.command_angular_speed = 0.0
        command = Twist()
        command.linear.x = float(speed)
        command.angular.z = float(angular_speed)
        self.command_publisher.publish(command)
        self.publish_path([], stamp)
        return settled

    def publish_hard_zero(self, stamp) -> None:
        self.command_speed = 0.0
        self.command_angular_speed = 0.0
        self.command_publisher.publish(Twist())
        self.publish_path([], stamp)

    def step(self, dt_override: float | None = None):
        now = self.get_clock().now()
        if dt_override is not None:
            dt = float(dt_override)
        else:
            dt = (now - self.last_step).nanoseconds * 1e-9
            if dt <= 0.0 or dt > 0.5:
                dt = 1.0 / self.control_rate
        self.last_step = now

        if self._active_goal is None:
            if self._needs_stop_flush:
                if self.publish_decelerating_stop(now.to_msg(), dt):
                    self._needs_stop_flush = False
            return

        if (self.scan is None or self.last_scan_time is None or
                (now - self.last_scan_time).nanoseconds * 1e-9 > self.scan_timeout):
            self.publish_decelerating_stop(now.to_msg(), dt)
            return

        path_points = self.transform_path_to_base()
        if not path_points:
            self.publish_decelerating_stop(now.to_msg(), dt)
            return

        true_goal_distance = math.hypot(path_points[-1].x, path_points[-1].y)
        if true_goal_distance < self.goal_tolerance:
            if self.publish_decelerating_stop(now.to_msg(), dt):
                reached_goal = self._active_goal
                self.global_path = []
                self._goal_pose_msg = None
                self._progress_idx = 0
                self._active_goal = None
                self._rotating_in_place = False
                self._needs_stop_flush = False
                self._blocked_since = None
                self.get_logger().info(
                    f'[路径跟踪] 已到达目标点 ({reached_goal.x:.2f}, {reached_goal.y:.2f})'
                )
                self._publish_status('arrived', reached_goal, 'arrived')
            return

        mono_now = self._mono_clock()
        if true_goal_distance < self._best_goal_dist - 0.12:
            self._best_goal_dist = true_goal_distance
            self._last_progress_mono = mono_now
        elif not self._rotating_in_place and (mono_now - self._last_progress_mono) >= 4.0:
            self._last_progress_mono = mono_now
            self._maybe_request_global_replan(mono_now)

        grid = self.build_grid(path_points)
        smooth_points = self.plan_local_trajectory(path_points, grid)
        used_tight_detour = False

        if not smooth_points:
            if self._blocked_since is None:
                self._blocked_since = mono_now
                self.get_logger().warn(
                    f'[路径跟踪] 常规安全边距受阻，等待 {self.detour_timeout:.1f}s 后启动紧凑绕路与全局重规划...'
                )
            elapsed_blocked = mono_now - self._blocked_since
            if elapsed_blocked >= self.detour_timeout:
                self._maybe_request_global_replan(mono_now)
                tight_grid = self.build_grid(
                    path_points, margin_override=self.tight_obstacle_margin
                )
                smooth_points = self.plan_local_trajectory(
                    path_points, tight_grid, allow_wide_lateral=True
                )
                if smooth_points:
                    grid = tight_grid
                    used_tight_detour = True

        if not smooth_points:
            self._maybe_publish_grid(grid, now.to_msg())
            if self._blocked_since is not None and (mono_now - self._blocked_since) >= self.blocked_timeout:
                blocked_goal = self._active_goal
                self.publish_hard_zero(now.to_msg())
                self.global_path = []
                self._goal_pose_msg = None
                self._progress_idx = 0
                self._active_goal = None
                self._rotating_in_place = False
                self._needs_stop_flush = False
                self._blocked_since = None
                self.get_logger().warn('[路径跟踪] 四周通道均完全封死且重规划超时，终止当前目标并刹停')
                self._publish_status('blocked_timeout', blocked_goal, 'local path blocked')
            else:
                self.publish_decelerating_stop(now.to_msg(), dt)
            return

        if not used_tight_detour:
            self._blocked_since = None

        self.publish_path(smooth_points, now.to_msg())
        self._maybe_publish_grid(grid, now.to_msg())
        speed, angular_speed, acceleration = self.control_from_path(
            smooth_points, dt, true_goal_distance=true_goal_distance)
        if used_tight_detour and speed > 0.20:
            speed = 0.20
            self.command_speed = min(self.command_speed, 0.20)
        command = Twist()
        command.linear.x = float(speed)
        command.angular.z = float(angular_speed)
        self.command_publisher.publish(command)
        reference = Float64MultiArray()
        ref_pt = self._select_lookahead_point(smooth_points)
        l_sq = max(ref_pt.x * ref_pt.x + ref_pt.y * ref_pt.y, 0.25 * 0.25)
        reference.data = [
            float(speed),
            float(angular_speed),
            float(acceleration),
            float(2.0 * ref_pt.y / l_sq),
            float(self.current_speed),
            float(self.current_angular_speed),
        ]
        self.reference_publisher.publish(reference)


def main(args=None):
    rclpy.init(args=args)
    node = LocalPathController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.command_publisher.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
