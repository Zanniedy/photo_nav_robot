import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path as NavPath
import rclpy
from rclpy.context import Context
from std_msgs.msg import Empty
from tf2_ros import TransformException

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'compute_path_to_goal.py'
spec = importlib.util.spec_from_file_location('compute_path_to_goal', SCRIPT)
mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(mod)


class FakeFuture:
    def __init__(self):
        self._cbs = []
        self._res = None

    def add_done_callback(self, cb):
        self._cbs.append(cb)

    def resolve(self, val):
        self._res = val
        for cb in list(self._cbs):
            cb(self)

    def result(self):
        return self._res


class FakeGoalHandle:
    def __init__(self, accepted=True):
        self.accepted = accepted
        self.canceled = False
        self.result_future = FakeFuture()

    def cancel_goal_async(self):
        self.canceled = True
        return FakeFuture()

    def get_result_async(self):
        return self.result_future


class FakeActionClient:
    def __init__(self, ready=True):
        self.ready = ready
        self.requests = []
        self.send_futures = []

    def wait_for_server(self, timeout_sec=2.0):
        del timeout_sec
        return self.ready

    def send_goal_async(self, req):
        fut = FakeFuture()
        self.requests.append(req)
        self.send_futures.append(fut)
        return fut


def _make_pose(x: float, y: float, frame_id: str = 'map') -> PoseStamped:
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    msg.pose.orientation.w = 1.0
    return msg


def _make_harness():
    ctx = Context()
    rclpy.init(context=ctx)
    node = mod.ComputePathToGoal(context=ctx)

    tf_msg = TransformStamped()
    tf_msg.transform.rotation.w = 1.0
    node.tf_buffer.lookup_transform = lambda target, source, tm: tf_msg

    fake_client = FakeActionClient(ready=True)
    node.action_client = fake_client

    paths = []
    statuses = []
    node.path_publisher = SimpleNamespace(publish=lambda m: paths.append(m))
    node.status_publisher = SimpleNamespace(publish=lambda m: statuses.append(json.loads(m.data)))
    return ctx, node, fake_client, paths, statuses


def _teardown(ctx, node):
    node.destroy_node()
    ctx.shutdown()


def test_new_goal_preempts_in_flight_request():
    ctx, node, client, paths, statuses = _make_harness()
    try:
        node.goal_callback(_make_pose(1.0, 2.0))
        assert len(client.requests) == 1
        assert statuses[-1]['state'] == 'planning'
        assert (statuses[-1]['goal_x'], statuses[-1]['goal_y']) == (1.0, 2.0)

        handle1 = FakeGoalHandle(accepted=True)
        client.send_futures[0].resolve(handle1)

        # Send second goal BEFORE first result finishes -> must NOT be ignored
        node.goal_callback(_make_pose(3.5, -1.5))
        assert len(client.requests) == 2
        assert handle1.canceled is True
        assert statuses[-1]['state'] == 'planning'
        assert (statuses[-1]['goal_x'], statuses[-1]['goal_y']) == (3.5, -1.5)

        # Stale result from goal 1 must be ignored
        stale_path = NavPath()
        stale_path.poses = [_make_pose(1.0, 2.0)]
        handle1.result_future.resolve(
            SimpleNamespace(result=SimpleNamespace(path=stale_path, planning_time=SimpleNamespace(sec=0, nanosec=0)))
        )
        assert paths == []

        # Goal 2 succeeds -> published
        handle2 = FakeGoalHandle(accepted=True)
        client.send_futures[1].resolve(handle2)
        ok_path = NavPath()
        ok_path.poses = [_make_pose(0.0, 0.0), _make_pose(3.5, -1.5)]
        handle2.result_future.resolve(
            SimpleNamespace(result=SimpleNamespace(path=ok_path, planning_time=SimpleNamespace(sec=0, nanosec=1000)))
        )
        assert len(paths) == 1
        assert len(paths[0].poses) == 2
    finally:
        _teardown(ctx, node)


def test_empty_plan_falls_back_to_optimistic_approach_and_tf_failure_emits_plan_failed():
    ctx, node, client, paths, statuses = _make_harness()
    try:
        # 1) Empty path from NavFn on stale static map -> do NOT blindly fail;
        # publish optimistic approach path so real-time /scan verifies reachability on approach!
        node.goal_callback(_make_pose(4.0, 5.0))
        handle = FakeGoalHandle(accepted=True)
        client.send_futures[0].resolve(handle)
        empty_path = NavPath()
        handle.result_future.resolve(
            SimpleNamespace(result=SimpleNamespace(path=empty_path, planning_time=SimpleNamespace(sec=0, nanosec=0)))
        )
        assert len(paths) == 1
        assert len(paths[-1].poses) >= 2
        assert abs(paths[-1].poses[-1].pose.position.x - 4.0) < 1e-3
        assert abs(paths[-1].poses[-1].pose.position.y - 5.0) < 1e-3
        assert statuses[-1]['state'] == 'planning'

        # 2) TF lookup failure still emits plan_failed
        def _raise_tf(*_args):
            raise TransformException('no map->base_footprint')

        node.tf_buffer.lookup_transform = _raise_tf
        node.goal_callback(_make_pose(6.0, 7.0))
        assert len(paths) == 2
        assert paths[-1].poses == []
        assert statuses[-1]['state'] == 'plan_failed'
        assert (statuses[-1]['goal_x'], statuses[-1]['goal_y']) == (6.0, 7.0)
    finally:
        _teardown(ctx, node)


def test_cancel_invalidates_in_flight_and_clears_path():
    ctx, node, client, paths, statuses = _make_harness()
    try:
        node.goal_callback(_make_pose(2.0, 2.0))
        handle = FakeGoalHandle(accepted=True)
        client.send_futures[0].resolve(handle)

        node.cancel_callback(Empty())
        assert handle.canceled is True
        assert paths[-1].poses == []
        assert statuses[-1]['state'] == 'canceled'

        # Late result after cancel is ignored
        late_path = NavPath()
        late_path.poses = [_make_pose(2.0, 2.0)]
        handle.result_future.resolve(
            SimpleNamespace(result=SimpleNamespace(path=late_path, planning_time=SimpleNamespace(sec=0, nanosec=0)))
        )
        assert len(paths) == 1
    finally:
        _teardown(ctx, node)
