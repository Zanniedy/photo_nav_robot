#!/usr/bin/env python3

import heapq
import math
from dataclasses import dataclass

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformException, TransformListener


@dataclass
class Point:
    x: float
    y: float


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


def cubic_catmull_rom(points, samples_per_segment=4):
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
        self.resolution = resolution
        self.min_x = min_x
        self.max_x = max_x
        self.min_y = min_y
        self.max_y = max_y
        self.width = int(math.ceil((max_x - min_x) / resolution))
        self.height = int(math.ceil((max_y - min_y) / resolution))
        self.occupied = set()

    def cell(self, point):
        column = int(math.floor((point.x - self.min_x) / self.resolution))
        row = int(math.floor((point.y - self.min_y) / self.resolution))
        if row < 0 or row >= self.height or column < 0 or column >= self.width:
            return None
        return row, column

    def center(self, cell):
        row, column = cell
        return Point(
            self.min_x + (column + 0.5) * self.resolution,
            self.min_y + (row + 0.5) * self.resolution,
        )

    def mark_obstacle(self, point, radius):
        cell = self.cell(point)
        if cell is None:
            return
        radius_cells = int(math.ceil(radius / self.resolution))
        row, column = cell
        for row_delta in range(-radius_cells, radius_cells + 1):
            for column_delta in range(-radius_cells, radius_cells + 1):
                if row_delta * row_delta + column_delta * column_delta > radius_cells * radius_cells:
                    continue
                candidate = row + row_delta, column + column_delta
                if 0 <= candidate[0] < self.height and 0 <= candidate[1] < self.width:
                    self.occupied.add(candidate)

    def neighbors(self, cell):
        row, column = cell
        for row_delta, column_delta, cost in (
                (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)):
            candidate = row + row_delta, column + column_delta
            if 0 <= candidate[0] < self.height and 0 <= candidate[1] < self.width:
                yield candidate, cost

    def plan(self, start, goal, path_cells):
        start_cell = self.cell(start)
        goal_cell = self.cell(goal)
        if start_cell is None or goal_cell is None:
            return []
        self.occupied.discard(start_cell)
        self.occupied.discard(goal_cell)
        queue = [(0.0, 0.0, start_cell)]
        parents = {start_cell: None}
        costs = {start_cell: 0.0}
        while queue:
            _, cost, current = heapq.heappop(queue)
            if current == goal_cell:
                break
            if cost > costs[current] + 1e-9:
                continue
            for candidate, step_cost in self.neighbors(current):
                if candidate in self.occupied:
                    continue
                path_penalty = 0.0 if candidate in path_cells else 0.04
                next_cost = cost + step_cost + path_penalty
                if next_cost >= costs.get(candidate, float('inf')):
                    continue
                costs[candidate] = next_cost
                parents[candidate] = current
                center = self.center(candidate)
                heuristic = math.hypot(center.x - goal.x, center.y - goal.y) / self.resolution
                heapq.heappush(queue, (next_cost + heuristic, next_cost, candidate))
        if goal_cell not in parents:
            return []
        cells = []
        current = goal_cell
        while current is not None:
            cells.append(current)
            current = parents[current]
        cells.reverse()
        return [self.center(cell) for cell in cells]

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
        message.data = [100 if (row, column) in self.occupied else 0
                        for row in range(self.height) for column in range(self.width)]
        return message


class LocalPathController(Node):
    def __init__(self):
        super().__init__('local_path_controller')
        self.global_frame = self.declare_parameter('global_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_footprint').value
        self.global_path_topic = self.declare_parameter(
            'global_path_topic', '/planning/global_path').value
        self.local_path_topic = self.declare_parameter(
            'local_path_topic', '/planning/local_path').value
        self.cmd_topic = self.declare_parameter(
            'cmd_topic', '/localization_gate/input_cmd_vel').value
        self.scan_topic = self.declare_parameter('scan_topic', '/scan').value
        self.odom_topic = self.declare_parameter(
            'odom_topic', '/processing/odometry').value
        self.resolution = float(self.declare_parameter('grid_resolution', 0.05).value)
        self.local_min_x = float(self.declare_parameter('local_min_x', -1.0).value)
        self.local_max_x = float(self.declare_parameter('local_max_x', 4.0).value)
        self.local_min_y = float(self.declare_parameter('local_min_y', -2.5).value)
        self.local_max_y = float(self.declare_parameter('local_max_y', 2.5).value)
        self.local_horizon = float(self.declare_parameter('local_horizon', 3.0).value)
        self.robot_radius = float(self.declare_parameter('robot_radius', 0.28).value)
        self.obstacle_margin = float(self.declare_parameter('obstacle_margin', 0.12).value)
        self.max_speed = float(self.declare_parameter('max_speed', 0.30).value)
        self.max_angular_speed = float(self.declare_parameter('max_angular_speed', 0.85).value)
        self.max_acceleration = float(self.declare_parameter('max_acceleration', 0.60).value)
        self.max_deceleration = float(self.declare_parameter('max_deceleration', 0.90).value)
        self.max_angular_acceleration = float(
            self.declare_parameter('max_angular_acceleration', 1.8).value)
        self.lookahead = float(self.declare_parameter('lookahead', 0.65).value)
        self.goal_tolerance = float(self.declare_parameter('goal_tolerance', 0.25).value)
        self.control_rate = float(self.declare_parameter('control_rate', 20.0).value)
        self.scan_timeout = float(self.declare_parameter('scan_timeout', 0.5).value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.global_path = []
        self.scan = None
        self.last_scan_time = None
        self.current_speed = 0.0
        self.current_angular_speed = 0.0
        self.command_speed = 0.0
        self.command_angular_speed = 0.0
        self.last_step = self.get_clock().now()

        self.create_subscription(Path, self.global_path_topic, self.on_global_path, 10)
        self.create_subscription(
            LaserScan, self.scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 10)
        self.local_path_publisher = self.create_publisher(Path, self.local_path_topic, 10)
        self.local_grid_publisher = self.create_publisher(
            OccupancyGrid, '/planning/local_costmap', 10)
        self.reference_publisher = self.create_publisher(
            Float64MultiArray, '/planning/reference_state', 10)
        self.command_publisher = self.create_publisher(Twist, self.cmd_topic, 10)
        self.timer = self.create_timer(1.0 / self.control_rate, self.step)

    def on_global_path(self, message):
        self.global_path = [Point(p.pose.position.x, p.pose.position.y)
                            for p in message.poses]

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

    def transform_path_to_base(self):
        transform = self.lookup_transform(self.base_frame, self.global_frame)
        if transform is None:
            return []
        return [transform_point(point, transform) for point in self.global_path]

    def build_grid(self, path_points):
        grid = LocalGrid(self.resolution, self.local_min_x, self.local_max_x,
                         self.local_min_y, self.local_max_y)
        if self.scan is None:
            return grid
        transform = self.lookup_transform(self.base_frame, self.scan.header.frame_id)
        if transform is None:
            return grid
        obstacle_radius = self.robot_radius + self.obstacle_margin
        angle = self.scan.angle_min
        for distance in self.scan.ranges:
            if math.isfinite(distance) and self.scan.range_min <= distance <= self.scan.range_max:
                point = transform_point(Point(distance * math.cos(angle),
                                              distance * math.sin(angle)), transform)
                if point.x > -0.5:
                    grid.mark_obstacle(point, obstacle_radius)
            angle += self.scan.angle_increment
        return grid

    def select_goal(self, path_points):
        if not path_points:
            return None
        valid = [point for point in path_points
                 if 0.20 <= point.x <= self.local_horizon
                 and self.local_min_y < point.y < self.local_max_y]
        if valid:
            return valid[-1]
        ahead = [point for point in path_points if point.x > 0.05]
        return ahead[-1] if ahead else path_points[-1]

    def publish_path(self, points, stamp):
        message = Path()
        message.header.frame_id = self.base_frame
        message.header.stamp = stamp
        for point in points:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = point.x
            pose.pose.position.y = point.y
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        self.local_path_publisher.publish(message)

    def limit_rate(self, target, current, acceleration, dt):
        if dt <= 0.0:
            return target
        limit = acceleration * dt
        return current + clamp(target - current, -limit, limit)

    def control_from_path(self, path_points, dt):
        if not path_points:
            self.command_speed = self.limit_rate(0.0, self.command_speed,
                                                 self.max_deceleration, dt)
            self.command_angular_speed = self.limit_rate(0.0, self.command_angular_speed,
                                                         self.max_angular_acceleration, dt)
            return 0.0, 0.0, 0.0
        distance_to_goal = math.hypot(path_points[-1].x, path_points[-1].y)
        if distance_to_goal < self.goal_tolerance:
            target_speed = 0.0
            target_angular_speed = 0.0
            curvature = 0.0
        else:
            target = min(path_points, key=lambda point: abs(
                math.hypot(point.x, point.y) - self.lookahead))
            heading_error = math.atan2(target.y, max(target.x, 1e-3))
            curvature = 2.0 * target.y / max(self.lookahead * self.lookahead, 1e-3)
            speed_scale = clamp(1.0 - abs(heading_error) / 1.2, 0.15, 1.0)
            if distance_to_goal < 0.8:
                speed_scale *= clamp(distance_to_goal / 0.8, 0.2, 1.0)
            target_speed = self.max_speed * speed_scale
            target_angular_speed = clamp(target_speed * curvature,
                                         -self.max_angular_speed, self.max_angular_speed)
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

    def publish_zero(self, stamp):
        speed, angular_speed, _ = self.control_from_path(
            [], 1.0 / self.control_rate)
        command = Twist()
        command.linear.x = speed
        command.angular.z = angular_speed
        self.command_publisher.publish(command)
        self.publish_path([], stamp)

    def step(self):
        now = self.get_clock().now()
        dt = (now - self.last_step).nanoseconds * 1e-9
        self.last_step = now
        if dt <= 0.0 or dt > 0.5:
            dt = 1.0 / self.control_rate
        if (self.scan is None or self.last_scan_time is None or
                (now - self.last_scan_time).nanoseconds * 1e-9 > self.scan_timeout):
            self.publish_zero(now.to_msg())
            return
        path_points = self.transform_path_to_base()
        if not path_points:
            self.publish_zero(now.to_msg())
            return
        path_cells = set()
        grid = self.build_grid(path_points)
        for point in path_points:
            cell = grid.cell(point)
            if cell is not None:
                path_cells.add(cell)
        goal = self.select_goal(path_points)
        local_points = grid.plan(Point(0.0, 0.0), goal, path_cells) if goal else []
        if not local_points:
            self.publish_zero(now.to_msg())
            self.local_grid_publisher.publish(grid.message(self.base_frame, now.to_msg()))
            return
        smooth_points = cubic_catmull_rom(local_points)
        self.publish_path(smooth_points, now.to_msg())
        self.local_grid_publisher.publish(grid.message(self.base_frame, now.to_msg()))
        speed, angular_speed, acceleration = self.control_from_path(
            smooth_points, dt)
        command = Twist()
        command.linear.x = speed
        command.angular.z = angular_speed
        self.command_publisher.publish(command)
        reference = Float64MultiArray()
        reference.data = [speed, angular_speed, acceleration,
                          0.0 if not smooth_points else
                          2.0 * smooth_points[min(len(smooth_points) - 1, 2)].y /
                          max(self.lookahead * self.lookahead, 1e-3),
                          self.current_speed, self.current_angular_speed]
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
        rclpy.shutdown()


if __name__ == '__main__':
    main()
