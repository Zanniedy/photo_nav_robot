import json
import math
from types import SimpleNamespace

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
import rclpy
from rclpy.context import Context
from std_msgs.msg import Empty, String

from robot_remote.ros_adapter import RosAdapter


def _make_adapter():
    ctx = Context()
    rclpy.init(context=ctx)
    adapter = RosAdapter(context=ctx, spin_in_background=False)
    return ctx, adapter


def _teardown(ctx, adapter):
    adapter.close()
    ctx.shutdown()


def test_ros_adapter_send_goal_publishes_goal_pose_and_matches_goal_status():
    ctx, adapter = _make_adapter()
    try:
        published_goals = []
        published_cancels = []
        adapter._goal_pub = SimpleNamespace(publish=lambda m: published_goals.append(m))
        adapter._cancel_pub = SimpleNamespace(publish=lambda m: published_cancels.append(m))

        # Gate not ready -> immediately fails without publishing goal
        outcomes = []
        adapter.send_goal(1.0, 2.0, 0.5, lambda ok, msg: outcomes.append((ok, msg)))
        assert len(outcomes) == 1 and outcomes[0][0] is False
        assert published_goals == []

        # Gate ready -> publishes PoseStamped to /goal_pose
        adapter._on_gate_status(String(data=json.dumps({'nav_ready': True})))
        outcomes.clear()
        adapter.send_goal(3.0, -1.5, 0.8, lambda ok, msg: outcomes.append((ok, msg)))
        assert len(published_goals) == 1
        g = published_goals[0]
        assert isinstance(g, PoseStamped)
        assert g.header.frame_id == 'map'
        assert (g.pose.position.x, g.pose.position.y) == (3.0, -1.5)

        # Unrelated RViz goal status is ignored
        adapter._on_goal_status(
            String(data=json.dumps({'state': 'arrived', 'goal_x': 9.0, 'goal_y': 9.0}))
        )
        assert outcomes == []

        # Non-terminal tracking status is ignored
        adapter._on_goal_status(
            String(data=json.dumps({'state': 'tracking', 'goal_x': 3.0, 'goal_y': -1.5}))
        )
        assert outcomes == []

        # Matching arrived resolves callback once
        adapter._on_goal_status(
            String(data=json.dumps({'state': 'arrived', 'goal_x': 3.01, 'goal_y': -1.49}))
        )
        assert outcomes == [(True, 'arrived')]

        # NavfnPlanner tolerance-shifted endpoint (e.g. (-1.04,-8.18) -> (-1.29,-8.23), 0.26m offset)
        # must still resolve active patrol waypoint so PatrolRunner advances to point 2!
        outcomes.clear()
        adapter.send_goal(-1.0378, -8.1765, -1.841, lambda ok, msg: outcomes.append((ok, msg)))
        adapter._on_goal_status(
            String(data=json.dumps({'state': 'arrived', 'goal_x': -1.29, 'goal_y': -8.23}))
        )
        assert outcomes == [(True, 'arrived')]

        # Cancel publishes Empty and suppresses subsequent status
        outcomes.clear()
        adapter.send_goal(5.0, 6.0, 0.0, lambda ok, msg: outcomes.append((ok, msg)))
        adapter.cancel_goal()
        assert len(published_cancels) == 1 and isinstance(published_cancels[0], Empty)
        adapter._on_goal_status(
            String(data=json.dumps({'state': 'arrived', 'goal_x': 5.0, 'goal_y': 6.0}))
        )
        assert outcomes == []

        # plan_failed and blocked_timeout resolve False
        adapter.send_goal(-2.0, 4.0, 0.0, lambda ok, msg: outcomes.append((ok, msg)))
        adapter._on_goal_status(
            String(
                data=json.dumps({
                    'state': 'blocked_timeout',
                    'goal_x': -2.0,
                    'goal_y': 4.0,
                    'reason': 'local path blocked',
                })
            )
        )
        assert outcomes == [(False, 'local path blocked')]
    finally:
        _teardown(ctx, adapter)


def test_ros_adapter_home_initial_pose_publishes_once_after_subscriber_settles():
    ctx, adapter = _make_adapter()
    try:
        fake_now = [50.0]
        adapter._clock = lambda: fake_now[0]
        sub_count = [0]
        adapter._count_initialpose_subscribers = lambda: sub_count[0]

        published_init = []
        adapter._initial_pose_pub = SimpleNamespace(publish=lambda m: published_init.append(m))

        adapter.arm_initial_pose(1.5, -2.0, 0.6)

        # No subscriber yet -> does not publish
        adapter.poll_initial_pose_seed()
        assert published_init == []

        # Subscriber appears -> waits 0.3s settle before publishing
        sub_count[0] = 1
        adapter.poll_initial_pose_seed()
        assert published_init == []

        fake_now[0] += 0.2
        adapter.poll_initial_pose_seed()
        assert published_init == []

        fake_now[0] += 0.15
        adapter.poll_initial_pose_seed()
        assert len(published_init) == 1
        msg = published_init[0]
        assert isinstance(msg, PoseWithCovarianceStamped)
        assert msg.header.frame_id == 'map'
        assert (msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z) == (
            1.5,
            -2.0,
            0.0,
        )
        yaw = math.atan2(
            2.0 * msg.pose.pose.orientation.w * msg.pose.pose.orientation.z,
            1.0 - 2.0 * msg.pose.pose.orientation.z ** 2,
        )
        assert abs(yaw - 0.6) < 1e-6

        # Subsequent polls do NOT spam /initialpose again
        fake_now[0] += 1.0
        adapter.poll_initial_pose_seed()
        assert len(published_init) == 1

        # Manual publish_initial_pose publishes immediately with z height and resets nav_ready
        adapter._on_gate_status(String(data=json.dumps({'nav_ready': True})))
        assert adapter.is_nav_ready() is True
        sent = adapter.publish_initial_pose(-19.8, -25.1, 2.4, z=-1.35)
        assert sent is True
        assert adapter.is_nav_ready() is False
        assert len(published_init) == 2
        m2 = published_init[-1]
        assert (m2.pose.pose.position.x, m2.pose.pose.position.y, m2.pose.pose.position.z) == (
            -19.8,
            -25.1,
            -1.35,
        )
    finally:
        _teardown(ctx, adapter)
