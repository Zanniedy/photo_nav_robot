import importlib.util
import json
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'localization_gate_node.py'
spec = importlib.util.spec_from_file_location('localization_gate_node', SCRIPT)
gate_mod = importlib.util.module_from_spec(spec)
spec.loader.exec_module(gate_mod)


def test_parse_localization_state_handles_json_and_backend_plain_text():
    assert gate_mod.parse_localization_state('normal trusted') == ('normal', True, 'normal trusted')
    assert gate_mod.parse_localization_state('normal untrusted') == ('normal', False, 'normal untrusted')
    assert gate_mod.parse_localization_state('lost untrusted') == ('lost', False, 'lost untrusted')
    assert gate_mod.parse_localization_state(
        json.dumps({'state': 'tracking', 'why': 'ok'})
    ) == ('tracking', True, 'ok')
    assert gate_mod.parse_localization_state(
        json.dumps({'state': 'normal', 'trusted': False, 'why': 'deg'})
    ) == ('normal', False, 'deg')


def test_latched_state_does_not_expire_when_state_timeout_zero():
    assert gate_mod.is_state_fresh(last_state_time=10.0, now=25.0, state_timeout=0.0) is True
    assert gate_mod.is_state_fresh(last_state_time=0.0, now=25.0, state_timeout=0.0) is False
    assert gate_mod.is_state_fresh(last_state_time=10.0, now=11.5, state_timeout=2.0) is True
    assert gate_mod.is_state_fresh(last_state_time=10.0, now=12.5, state_timeout=2.0) is False


def test_gate_forwards_immediately_without_idle_zero_spam_and_flushes_zero_on_loss():
    from types import SimpleNamespace
    from geometry_msgs.msg import Twist
    import rclpy
    from rclpy.context import Context
    from std_msgs.msg import String

    ctx = Context()
    rclpy.init(context=ctx)
    node = gate_mod.LocalizationGateNode(context=ctx)
    node.timer.cancel()
    out_cmds = []
    node.cmd_pub = SimpleNamespace(publish=lambda m: out_cmds.append((m.linear.x, m.angular.z)))
    node.status_pub = SimpleNamespace(publish=lambda _m: None)
    try:
        # 1. Idle & unlocalized -> tick does NOT spam zero_twist onto /cmd_vel
        for _ in range(5):
            node._tick()
        assert out_cmds == []

        # 2. Unlocalized -> incoming nav cmd is blocked
        cmd = Twist()
        cmd.linear.x = 0.25
        node._on_cmd(cmd)
        assert out_cmds == []

        # 3. Localized + nav_ready -> incoming nav cmd forwards immediately
        s = String()
        s.data = 'NORMAL trusted'
        node._on_state(s)
        node._nav_ready = True
        node._nav_started = True
        node._on_cmd(cmd)
        assert out_cmds == [(0.25, 0.0)]

        # 4. Localization lost while moving -> flushes a single zero_twist then stays silent
        s_lost = String()
        s_lost.data = 'LOST untrusted'
        node._on_state(s_lost)
        assert out_cmds[-1] == (0.0, 0.0)
        count = len(out_cmds)
        for _ in range(5):
            node._tick()
        assert len(out_cmds) == count
    finally:
        node.destroy_node()
        ctx.shutdown()


def test_direct_mode_tracks_localization_without_nav2_lifecycle():
    from types import SimpleNamespace
    from geometry_msgs.msg import Twist
    import rclpy
    from rclpy.context import Context
    from rclpy.parameter import Parameter
    from std_msgs.msg import String

    ctx = Context()
    rclpy.init(context=ctx)
    node = gate_mod.LocalizationGateNode(context=ctx)
    node.timer.cancel()
    # 模拟 lifecycle_service='' 直通模式
    node._direct_mode = True
    node.lifecycle_client = None
    out_cmds = []
    node.cmd_pub = SimpleNamespace(publish=lambda m: out_cmds.append((m.linear.x, m.angular.z)))
    node.status_pub = SimpleNamespace(publish=lambda _m: None)
    try:
        cmd = Twist()
        cmd.linear.x = 0.20
        cmd.angular.z = 0.30

        # 未定位拦截
        node._on_cmd(cmd)
        assert out_cmds == []

        # 定位通过后无需 Nav2 生命周期握手，直接放行
        s = String()
        s.data = 'NORMAL trusted'
        node._on_state(s)
        assert node._nav_ready is True
        node._on_cmd(cmd)
        assert out_cmds == [(0.20, 0.30)]

        # 定位丢失立刻刷一次零速并关闸
        s_lost = String()
        s_lost.data = 'LOST untrusted'
        node._on_state(s_lost)
        assert node._nav_ready is False
        assert out_cmds[-1] == (0.0, 0.0)
    finally:
        node.destroy_node()
        ctx.shutdown()

