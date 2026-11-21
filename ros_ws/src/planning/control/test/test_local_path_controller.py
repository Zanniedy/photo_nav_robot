import importlib.util
import json
import math
from pathlib import Path
from types import SimpleNamespace

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path as NavPath
import rclpy
from rclpy.context import Context
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty

SCRIPT = Path(__file__).resolve().parents[1] / 'robot_control' / 'local_path_controller.py'
spec = importlib.util.spec_from_file_location('local_path_controller', SCRIPT)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


def _make_tf(tx: float = 0.0, ty: float = 0.0, yaw: float = 0.0) -> TransformStamped:
    tf = TransformStamped()
    tf.transform.translation.x = float(tx)
    tf.transform.translation.y = float(ty)
    tf.transform.rotation.z = math.sin(yaw / 2.0)
    tf.transform.rotation.w = math.cos(yaw / 2.0)
    return tf


def _make_clear_scan(stamp_msg) -> LaserScan:
    scan = LaserScan()
    scan.header.frame_id = 'base_footprint'
    scan.header.stamp = stamp_msg
    scan.angle_min = -math.pi / 2.0
    scan.angle_max = math.pi / 2.0
    scan.angle_increment = math.radians(5.0)
    scan.range_min = 0.1
    scan.range_max = 12.0
    count = int((scan.angle_max - scan.angle_min) / scan.angle_increment) + 1
    scan.ranges = [float('inf')] * count
    return scan


def _make_blocked_wall_scan(stamp_msg, wall_x: float = 0.8) -> LaserScan:
    scan = LaserScan()
    scan.header.frame_id = 'base_footprint'
    scan.header.stamp = stamp_msg
    scan.angle_min = -math.pi / 2.0
    scan.angle_max = math.pi / 2.0
    scan.angle_increment = math.radians(1.0)
    scan.range_min = 0.1
    scan.range_max = 12.0
    ranges = []
    angle = scan.angle_min
    while angle <= scan.angle_max + 1e-9:
        if abs(angle) < math.radians(82.0):
            r = wall_x / max(math.cos(angle), 0.1)
            ranges.append(min(r, 5.0))
        else:
            ranges.append(0.6)
        angle += scan.angle_increment
    scan.ranges = ranges
    return scan


def _make_global_path(points: list[tuple[float, float]]) -> NavPath:
    path = NavPath()
    path.header.frame_id = 'map'
    for x, y in points:
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x = float(x)
        p.pose.position.y = float(y)
        p.pose.orientation.w = 1.0
        path.poses.append(p)
    return path


def _make_harness(blocked_timeout: float = 1.0):
    ctx = Context()
    rclpy.init(context=ctx)
    node = mod.LocalPathController(
        context=ctx,
        parameter_overrides=[Parameter('blocked_timeout', value=float(blocked_timeout))],
    )
    node.timer.cancel()

    robot_xy = [0.0, 0.0]

    def _lookup(target_frame, source_frame):
        if target_frame == 'base_footprint' and source_frame == 'map':
            # map point -> base_footprint when yaw=0 is (p_map - robot_xy)
            return _make_tf(-robot_xy[0], -robot_xy[1], 0.0)
        return _make_tf(0.0, 0.0, 0.0)

    node.lookup_transform = _lookup

    cmds = []
    statuses = []
    node.command_publisher = SimpleNamespace(publish=lambda m: cmds.append((m.linear.x, m.angular.z)))
    node.status_publisher = SimpleNamespace(publish=lambda m: statuses.append(json.loads(m.data)))
    return ctx, node, robot_xy, cmds, statuses


def _teardown(ctx, node):
    node.destroy_node()
    ctx.shutdown()


def test_idle_controller_stays_silent_and_does_not_spam_zero_twist():
    ctx, node, _, cmds, statuses = _make_harness()
    try:
        node.on_scan(_make_clear_scan(node.get_clock().now().to_msg()))
        for _ in range(10):
            node.step(0.05)
        assert cmds == []
        assert statuses == []
    finally:
        _teardown(ctx, node)


def test_tracking_then_arrival_emits_arrived_once_and_returns_to_silence():
    ctx, node, robot_xy, cmds, statuses = _make_harness()
    try:
        node.on_scan(_make_clear_scan(node.get_clock().now().to_msg()))
        node.on_global_path(_make_global_path([(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]))
        assert statuses[-1]['state'] == 'tracking'
        assert (statuses[-1]['goal_x'], statuses[-1]['goal_y']) == (2.0, 0.0)

        for _ in range(5):
            node.step(0.05)
        assert cmds[-1][0] > 0.0

        # Move robot within goal_tolerance (0.25 m) -> even slightly past x=2.0!
        robot_xy[0] = 2.05
        robot_xy[1] = 0.02
        for _ in range(25):
            node.on_scan(_make_clear_scan(node.get_clock().now().to_msg()))
            node.step(0.05)

        arrived_events = [s for s in statuses if s['state'] == 'arrived']
        assert len(arrived_events) == 1
        assert (arrived_events[0]['goal_x'], arrived_events[0]['goal_y']) == (2.0, 0.0)
        assert cmds[-1] == (0.0, 0.0)

        count_after_stop = len(cmds)
        for _ in range(10):
            node.on_scan(_make_clear_scan(node.get_clock().now().to_msg()))
            node.step(0.05)
        assert len(cmds) == count_after_stop
    finally:
        _teardown(ctx, node)


def test_cancel_decelerates_to_zero_once_then_stays_silent():
    ctx, node, _, cmds, statuses = _make_harness()
    try:
        node.on_scan(_make_clear_scan(node.get_clock().now().to_msg()))
        node.on_global_path(_make_global_path([(0.0, 0.0), (2.5, 0.0)]))
        for _ in range(6):
            node.step(0.05)
        assert node.command_speed > 0.05

        node.on_cancel(Empty())
        assert statuses[-1]['state'] == 'canceled'

        for _ in range(25):
            node.step(0.05)
        assert cmds[-1] == (0.0, 0.0)

        count_after_stop = len(cmds)
        for _ in range(10):
            node.step(0.05)
        assert len(cmds) == count_after_stop
    finally:
        _teardown(ctx, node)


def test_blocked_local_grid_aborts_after_blocked_timeout_and_goes_silent():
    ctx, node, _, cmds, statuses = _make_harness(blocked_timeout=0.5)
    try:
        fake_mono = [10.0]
        node._mono_clock = lambda: fake_mono[0]

        node.on_scan(_make_blocked_wall_scan(node.get_clock().now().to_msg(), wall_x=0.7))
        node.on_global_path(_make_global_path([(0.0, 0.0), (2.5, 0.0)]))

        # First 0.3s (< 0.5s timeout): still active, outputs zero/decelerating Twist, not aborted yet
        for _ in range(3):
            fake_mono[0] += 0.1
            node.on_scan(_make_blocked_wall_scan(node.get_clock().now().to_msg(), wall_x=0.7))
            node.step(0.05)
        assert not any(s['state'] == 'blocked_timeout' for s in statuses)
        assert len(cmds) >= 3

        # Advance past 0.5s blocked_timeout -> emits blocked_timeout and goes silent
        fake_mono[0] += 0.3
        node.on_scan(_make_blocked_wall_scan(node.get_clock().now().to_msg(), wall_x=0.7))
        node.step(0.05)
        blocked_events = [s for s in statuses if s['state'] == 'blocked_timeout']
        assert len(blocked_events) == 1
        assert cmds[-1] == (0.0, 0.0)

        count_after_abort = len(cmds)
        for _ in range(5):
            fake_mono[0] += 0.1
            node.on_scan(_make_blocked_wall_scan(node.get_clock().now().to_msg(), wall_x=0.7))
            node.step(0.05)
        assert len(cmds) == count_after_abort
    finally:
        _teardown(ctx, node)


def test_ninety_degree_turn_tracks_with_synchronized_vx_and_wz_without_stopping():
    ctx, node, _, cmds, _ = _make_harness()
    try:
        node.on_scan(_make_clear_scan(node.get_clock().now().to_msg()))
        # Path goes +Y (90 deg to the left): v and yaw must be synchronized (NO stop-and-spin oscillation!)
        node.on_global_path(_make_global_path([(0.0, 0.0), (0.0, 1.0), (0.0, 2.0)]))

        for _ in range(8):
            node.step(0.05)

        vx, wz = cmds[-1]
        assert vx >= 0.14
        assert wz >= 0.42
    finally:
        _teardown(ctx, node)


def test_backward_5m_path_rotates_in_place_without_false_blocking():
    ctx, node, _, cmds, statuses = _make_harness()
    try:
        node.on_scan(_make_clear_scan(node.get_clock().now().to_msg()))
        node.on_global_path(_make_global_path([(0.0, 0.0), (-2.0, 0.0), (-5.0, 0.0)]))

        for _ in range(8):
            node.step(0.05)

        assert not any(s['state'] == 'blocked_timeout' for s in statuses)
        vx, wz = cmds[-1]
        assert abs(vx) < 1e-3
        assert abs(wz) >= 0.45
    finally:
        _teardown(ctx, node)


def test_unobstructed_l_shaped_global_path_does_not_cut_corner():
    ctx, node, _, cmds, _ = _make_harness()
    try:
        node.on_scan(_make_clear_scan(node.get_clock().now().to_msg()))
        # L-shaped corridor: go straight +X to (1.5, 0.0), THEN turn +Y to (1.5, 1.5).
        # Old local A* cut diagonally straight from (0,0) -> (1.5, 1.5)!
        node.on_global_path(_make_global_path([(0.0, 0.0), (0.75, 0.0), (1.5, 0.0), (1.5, 1.5)]))

        for _ in range(8):
            node.step(0.05)

        vx, wz = cmds[-1]
        assert vx >= 0.15
        assert abs(wz) < 0.12
    finally:
        _teardown(ctx, node)


def test_obstacle_covering_horizon_point_actively_detours_around_obstacle():
    ctx, node, _, cmds, statuses = _make_harness(blocked_timeout=3.0)
    try:
        # Reproduce exact live-robot failure: obstacle at (1.80, -0.32) covers the 2.2m horizon point
        # on path (0,0) -> (4.0, -0.60), while the left side (+Y) is completely wide open!
        scan = _make_clear_scan(node.get_clock().now().to_msg())
        angles = [
            scan.angle_min + i * scan.angle_increment
            for i in range(len(scan.ranges))
        ]
        ranges = list(scan.ranges)
        for i, a in enumerate(angles):
            if math.radians(-18.0) <= a <= math.radians(-6.0):
                ranges[i] = 1.82
        scan.ranges = ranges
        node.on_scan(scan)

        local_paths = []
        node.local_path_publisher = SimpleNamespace(
            publish=lambda m: local_paths.append(
                [(p.pose.position.x, p.pose.position.y) for p in m.poses]
            )
        )
        node.on_global_path(_make_global_path([(0.0, 0.0), (2.0, -0.30), (4.0, -0.60)]))

        for _ in range(6):
            node.step(0.05)

        assert not any(s['state'] == 'blocked_timeout' for s in statuses)
        assert local_paths and len(local_paths[-1]) >= 3
        # Detour must swing left (+Y > 0.0) around the obstacle and drive forward
        assert max(y for _, y in local_paths[-1]) > 0.02
        assert cmds[-1][0] > 0.05
    finally:
        _teardown(ctx, node)


def test_local_timeout_triggers_tight_detour_and_global_replan_before_giving_up():
    ctx, node, _, cmds, statuses = _make_harness(blocked_timeout=4.0)
    try:
        fake_mono = [10.0]
        node._mono_clock = lambda: fake_mono[0]
        replans = []
        node.replan_publisher = SimpleNamespace(
            publish=lambda m: replans.append((m.pose.position.x, m.pose.position.y))
        )

        # Narrow doorway at x=1.2m with gap y in [-0.34, +0.34]:
        # Normal inflation (0.26 + 0.10 = 0.36m -> 8 cells) blocks y=0, whereas tight detour (0.26 + 0.02 = 0.28m -> 6 cells) passes!
        scan = LaserScan()
        scan.header.frame_id = 'base_footprint'
        scan.header.stamp = node.get_clock().now().to_msg()
        scan.angle_min = -math.pi / 2.0
        scan.angle_max = math.pi / 2.0
        scan.angle_increment = math.radians(1.0)
        scan.range_min = 0.1
        scan.range_max = 12.0
        ranges = []
        a = scan.angle_min
        while a <= scan.angle_max + 1e-9:
            if abs(a) < math.radians(70.0):
                y_at_door = 1.2 * math.tan(a)
                if abs(y_at_door) >= 0.35:
                    ranges.append(math.hypot(1.2, y_at_door))
                else:
                    ranges.append(float('inf'))
            else:
                ranges.append(float('inf'))
            a += scan.angle_increment
        scan.ranges = ranges

        node.on_scan(scan)
        node.on_global_path(_make_global_path([(0.0, 0.0), (2.5, 0.0)]))

        # Initial step at t=10.0: normal margin blocks -> decelerates, no replan yet
        node.step(0.05)
        assert replans == []

        # Advance past detour_timeout (1.6s) -> triggers global replan AND tight active pass-through!
        fake_mono[0] += 1.7
        for _ in range(6):
            node.on_scan(scan)
            node.step(0.05)

        assert len(replans) >= 1
        assert replans[-1] == (2.5, 0.0)
        assert cmds[-1][0] >= 0.10
        assert not any(s['state'] == 'blocked_timeout' for s in statuses)

        # When the same-goal replanned path arrives back, controller MUST keep moving smoothly
        # with tight margin instead of resetting _blocked_since and slamming brakes for another 1.5s!
        node.on_global_path(_make_global_path([(0.0, 0.0), (2.5, 0.0)]))
        node.on_scan(scan)
        node.step(0.05)
        assert cmds[-1][0] >= 0.10
    finally:
        _teardown(ctx, node)


def test_moderate_curve_steers_continuously_and_publishes_se2_path_states():
    ctx, node, _, cmds, _ = _make_harness()
    try:
        published_paths = []
        node.local_path_publisher = SimpleNamespace(publish=lambda m: published_paths.append(m))
        node.on_scan(_make_clear_scan(node.get_clock().now().to_msg()))
        # 38-deg (~0.66 rad) curve: v and wz are synchronized & wz clears chassis moving deadzone (>=0.42)
        node.on_global_path(_make_global_path([(0.0, 0.0), (0.80, 0.62), (1.80, 1.40)]))
        for _ in range(6):
            node.step(0.05)
        vx_curve, wz_curve = cmds[-1]
        assert vx_curve >= 0.14
        assert 0.42 <= wz_curve <= 0.72
        # Local path poses carry real SE(2) tangent orientations (not default w=1, z=0!)
        assert published_paths and len(published_paths[-1].poses) >= 3
        mid_q = published_paths[-1].poses[len(published_paths[-1].poses) // 2].pose.orientation
        mid_yaw = mod.yaw_from_quaternion(mid_q.x, mid_q.y, mid_q.z, mid_q.w)
        assert abs(mid_yaw - math.atan2(1.40, 1.80)) < 0.15

        # 180-deg directly-behind turnaround rotates gently (<= 0.50 rad/s) and exits early before overshooting 0
        cmds.clear()
        node.on_global_path(_make_global_path([(0.0, 0.0), (-1.5, 0.0), (-3.0, 0.0)]))
        for _ in range(8):
            node.step(0.05)
        vx_spin, wz_spin = cmds[-1]
        assert abs(vx_spin) < 1e-3
        assert 0.45 <= abs(wz_spin) <= 0.50
    finally:
        _teardown(ctx, node)


