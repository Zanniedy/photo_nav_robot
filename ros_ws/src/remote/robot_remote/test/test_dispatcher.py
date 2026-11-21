import struct
import numpy as np
import pytest

from robot_remote.dispatcher import Dispatcher, GatewayConfig
from robot_remote.map_store import MapStore, SliceConfig, encode_grid_zlib_b64
from robot_remote.protocol import Cmd, ErrCode, SysState, parse_request


class FakeSupervisor:
    def __init__(self):
        self.active = None
        self.crash = None
        self.started_mapping = []
        self.started_nav = []

    def start_mapping(self, staging_dir):
        self.active = 'mapping'
        self.started_mapping.append(staging_dir)

    def start_navigation(self, map_dir, map_yaml):
        self.active = 'navigation'
        self.started_nav.append((map_dir, map_yaml))

    def stop_active(self):
        self.active = None

    def active_group(self):
        return self.active

    def poll_unexpected_exit(self):
        c, self.crash = self.crash, None
        if c is not None:
            self.active = None
        return c


class FakeAdapter:
    def __init__(self):
        self.direct_cmds = []
        self.gated_cmds = []
        self.estop_states = []
        self.pose = (0.0, 0.0, 0.0)
        self.nav_ready = False
        self.live_seq = 0
        self.goals = []
        self.goal_cb = None
        self.canceled = 0
        self.armed_initial_poses = []
        self.published_initial_poses = []
        self.seed_polls = 0

    def arm_initial_pose(self, x, y, yaw, z=0.0):
        self.armed_initial_poses.append((round(x, 4), round(y, 4), round(yaw, 4)))

    def clear_initial_pose(self):
        self.armed_initial_poses.append(None)

    def publish_initial_pose(self, x, y, yaw, z=0.0):
        self.published_initial_poses.append((round(x, 4), round(y, 4), round(yaw, 4), round(z, 4)))
        self.nav_ready = False
        return True

    def poll_initial_pose_seed(self):
        self.seed_polls += 1
        return False

    def publish_direct_cmd_vel(self, vx, wz):
        self.direct_cmds.append((round(vx, 3), round(wz, 3)))

    def publish_gated_cmd_vel(self, vx, wz):
        self.gated_cmds.append((round(vx, 3), round(wz, 3)))

    def set_estop(self, enabled):
        self.estop_states.append(bool(enabled))

    def get_pose(self):
        return self.pose

    def is_nav_ready(self):
        return self.nav_ready

    def get_live_grid(self):
        grid = np.array([[-1, 0], [100, -1]], dtype=np.int8)
        return self.live_seq, {
            'width': 2,
            'height': 2,
            'resolution': 0.05,
            'origin': {'x': -1.0, 'y': -1.0, 'yaw': 0.0},
            'data_b64': encode_grid_zlib_b64(grid),
        }

    def call_save_map(self, staging_dir):
        (staging_dir / 'keyframes.txt').write_text('0 0 0 0 0 0 0 1\n', encoding='utf-8')
        (staging_dir / 'clouds.bin').write_bytes(b'\x01\x02')
        pts = [(0.0, 0.0, 0.5), (1.0, 1.0, 0.8)]
        data = b''.join(struct.pack('<fff', *p) for p in pts)
        header = (
            'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
            f'WIDTH {len(pts)}\nHEIGHT 1\nPOINTS {len(pts)}\nDATA binary\n'
        ).encode('ascii')
        (staging_dir / 'map.pcd').write_bytes(header + data)
        return True, 'ok'

    def send_goal(self, x, y, yaw, on_done):
        self.goals.append((x, y, yaw))
        self.goal_cb = on_done

    def cancel_goal(self):
        self.canceled += 1
        self.goal_cb = None

    def finish_goal(self, ok=True, msg='arrived'):
        cb, self.goal_cb = self.goal_cb, None
        if cb:
            cb(ok, msg)


class ManualClock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += dt


def _call(disp, cmd, data=None, req_id='r1', client_id='c1'):
    raw = {'cmd': int(cmd), 'data': data or {}}
    if req_id is not None:
        raw['req_id'] = req_id
    import json
    return disp.dispatch(parse_request(json.dumps(raw)), client_id=client_id)


def test_mapping_teleop_watchdog_record_and_save(tmp_path):
    clock = ManualClock()
    store = MapStore(tmp_path, SliceConfig(resolution=0.1))
    sup = FakeSupervisor()
    adp = FakeAdapter()
    disp = Dispatcher(store, sup, adp, GatewayConfig(max_vx=0.35, max_wz=0.80, teleop_timeout_s=0.30), clock=clock)

    assert disp.state == SysState.IDLE

    # Save map in IDLE -> INVALID_STATE
    bad = _call(disp, Cmd.SAVE_MAP, {'map_name': 'f1'})
    assert bad['ok'] is False and bad['code'] == ErrCode.INVALID_STATE.value

    # Start mapping
    ack = _call(disp, Cmd.START_MAPPING)
    assert ack['ok'] is True and disp.state == SysState.MAPPING

    # Teleop without req_id returns None and clamps velocity onto direct /cmd_vel
    res = _call(disp, Cmd.TELEOP_VEL, {'vx': 0.9, 'wz': -1.2}, req_id=None)
    assert res is None
    assert adp.direct_cmds[-1] == (0.35, -0.8)

    # Watchdog expires after 300ms -> sends zero twist once
    clock.advance(0.35)
    disp.tick()
    assert adp.direct_cmds[-1] == (0.0, 0.0)

    # Live grid frame emits when seq advances
    adp.live_seq = 1
    mf = disp.poll_live_map_frame()
    assert mf is not None and mf['map_name'] == '_live_mapping'
    assert disp.poll_live_map_frame() is None  # unchanged seq -> no duplicate frame

    # Record point and set home
    adp.pose = (1.5, -0.5, 0.7)
    p1 = _call(disp, Cmd.RECORD_POINT, {'name': '前台'})
    assert p1['ok'] is True and p1['data']['name'] == '前台'
    adp.pose = (0.0, 0.0, 0.0)
    hm = _call(disp, Cmd.SET_HOME, {'use_current_pose': True})
    assert hm['ok'] is True and hm['data']['is_home'] is True

    # Save map transitions back to IDLE and stops mapping group
    saved = _call(disp, Cmd.SAVE_MAP, {'map_name': 'floor1'})
    assert saved['ok'] is True and saved['data']['point_count'] == 2
    assert disp.state == SysState.IDLE and sup.active is None


def test_navigation_patrol_teleop_routing_return_home_and_estop(tmp_path):
    clock = ManualClock()
    store = MapStore(tmp_path, SliceConfig(resolution=0.1))
    sup = FakeSupervisor()
    adp = FakeAdapter()
    disp = Dispatcher(store, sup, adp, GatewayConfig(), clock=clock)

    # Prepare a saved map with 2 points + home
    _call(disp, Cmd.START_MAPPING)
    adp.pose = (1.0, 0.0, 0.0)
    p1 = _call(disp, Cmd.RECORD_POINT, {'name': 'A'})['data']
    adp.pose = (2.0, 0.0, 0.0)
    p2 = _call(disp, Cmd.RECORD_POINT, {'name': 'B'})['data']
    adp.pose = (0.0, 0.0, 0.0)
    _call(disp, Cmd.SET_HOME, {'use_current_pose': True})
    _call(disp, Cmd.SAVE_MAP, {'map_name': 'floor1'})

    # Start nav -> RELOCALIZING
    ack = _call(disp, Cmd.START_NAV, {'map_name': 'floor1'})
    assert ack['ok'] is True and disp.state == SysState.RELOCALIZING
    assert ack['data']['map']['map_name'] == 'floor1'

    # Cannot patrol while RELOCALIZING
    early = _call(disp, Cmd.START_PATROL, {'point_ids': [p1['id'], p2['id']]})
    assert early['ok'] is False and early['code'] == ErrCode.INVALID_STATE.value

    # Localization gate passes -> NAV_READY
    adp.nav_ready = True
    disp.tick()
    assert disp.state == SysState.NAV_READY

    # Teleop in NAV_READY routes to gated topic, and client disconnect zeros it
    _call(disp, Cmd.TELEOP_VEL, {'vx': 0.2, 'wz': 0.1}, req_id=None, client_id='phone1')
    assert adp.gated_cmds[-1] == (0.2, 0.1)
    disp.on_client_disconnect('phone1')
    assert adp.gated_cmds[-1] == (0.0, 0.0)

    # Start patrol -> PATROLLING; teleop rejected while PATROLLING
    pat = _call(disp, Cmd.START_PATROL, {'point_ids': [p1['id'], p2['id']], 'loop': True})
    assert pat['ok'] is True and disp.state == SysState.PATROLLING
    tele_err = _call(disp, Cmd.TELEOP_VEL, {'vx': 0.2, 'wz': 0.0}, req_id='t1')
    assert tele_err['ok'] is False and tele_err['code'] == ErrCode.INVALID_STATE.value

    # Pause & Resume
    assert _call(disp, Cmd.PAUSE_PATROL)['ok'] is True
    assert disp.state == SysState.PATROL_PAUSED
    assert _call(disp, Cmd.RESUME_PATROL)['ok'] is True
    assert disp.state == SysState.PATROLLING

    # Return home preempts patrol
    rh = _call(disp, Cmd.RETURN_HOME)
    assert rh['ok'] is True and disp.state == SysState.RETURNING_HOME
    adp.finish_goal(True)
    disp.tick()
    assert disp.state == SysState.NAV_READY

    # Software E-Stop preempts from any state and restores NAV_READY on release
    assert _call(disp, Cmd.ESTOP)['ok'] is True
    assert disp.state == SysState.ESTOPPED and adp.estop_states[-1] is True
    assert _call(disp, Cmd.ESTOP_RELEASE)['ok'] is True
    assert disp.state == SysState.NAV_READY and adp.estop_states[-1] is False


def test_subprocess_crash_recovers_to_idle(tmp_path):
    store = MapStore(tmp_path)
    sup = FakeSupervisor()
    adp = FakeAdapter()
    disp = Dispatcher(store, sup, adp, GatewayConfig())

    _call(disp, Cmd.START_MAPPING)
    assert disp.state == SysState.MAPPING
    sup.crash = ('mapping', -9)
    disp.tick()
    assert disp.state == SysState.IDLE
    evs = disp.drain_events()
    assert any(e['event'] == 'process_crashed' for e in evs)


def test_record_set_home_and_goto_by_explicit_map_coordinates(tmp_path):
    store = MapStore(tmp_path, SliceConfig(resolution=0.1))
    sup = FakeSupervisor()
    adp = FakeAdapter()
    disp = Dispatcher(store, sup, adp, GatewayConfig())

    _call(disp, Cmd.START_MAPPING)
    # Long-press on map in phone UI records explicit (x, y, yaw) even if robot is at (0,0)
    adp.pose = (0.0, 0.0, 0.0)
    pt = _call(disp, Cmd.RECORD_POINT, {'name': '指点A', 'x': 4.5, 'y': -2.5, 'yaw': 1.2})
    assert pt['ok'] is True and (pt['data']['x'], pt['data']['y']) == (4.5, -2.5)

    hm = _call(disp, Cmd.SET_HOME, {'x': -1.0, 'y': 0.5, 'yaw': 0.0})
    assert hm['ok'] is True and (hm['data']['x'], hm['data']['y']) == (-1.0, 0.5)
    _call(disp, Cmd.SAVE_MAP, {'map_name': 'f1'})

    _call(disp, Cmd.START_NAV, {'map_name': 'f1'})
    adp.nav_ready = True
    disp.tick()

    # Tap-to-go directly to arbitrary (x, y) without point_id
    go = _call(disp, Cmd.GOTO_POINT, {'x': 3.25, 'y': 1.75, 'yaw': 0.5, 'name': '临时选点'})
    assert go['ok'] is True
    assert adp.goals[-1] == (3.25, 1.75, 0.5)


def test_start_nav_arms_home_initial_pose_and_clears_when_no_home_or_stopped(tmp_path):
    store = MapStore(tmp_path, SliceConfig(resolution=0.1))
    sup = FakeSupervisor()
    adp = FakeAdapter()
    disp = Dispatcher(store, sup, adp, GatewayConfig())

    # 1) Map WITH home point
    _call(disp, Cmd.START_MAPPING)
    _call(disp, Cmd.SET_HOME, {'x': -1.25, 'y': 2.5, 'yaw': 0.75})
    _call(disp, Cmd.SAVE_MAP, {'map_name': 'with_home'})

    # 2) Map WITHOUT home point
    _call(disp, Cmd.START_MAPPING)
    _call(disp, Cmd.RECORD_POINT, {'name': 'P1', 'x': 1.0, 'y': 1.0, 'yaw': 0.0})
    _call(disp, Cmd.SAVE_MAP, {'map_name': 'no_home'})

    ack = _call(disp, Cmd.START_NAV, {'map_name': 'with_home'})
    assert ack['ok'] is True
    assert adp.armed_initial_poses[-1] == (-1.25, 2.5, 0.75)

    disp.tick()
    assert adp.seed_polls >= 1

    _call(disp, Cmd.STOP_NAV)
    assert adp.armed_initial_poses[-1] is None

    ack2 = _call(disp, Cmd.START_NAV, {'map_name': 'no_home'})
    assert ack2['ok'] is True
    assert adp.armed_initial_poses[-1] is None


def test_manual_set_initial_pose_uses_keyframe_z_and_emits_sync_events(tmp_path):
    store = MapStore(tmp_path, SliceConfig(resolution=0.1))
    sup = FakeSupervisor()
    adp = FakeAdapter()
    disp = Dispatcher(store, sup, adp, GatewayConfig())

    _call(disp, Cmd.START_MAPPING)
    _call(disp, Cmd.RECORD_POINT, {'name': 'P1', 'x': 1.0, 'y': 1.0, 'yaw': 0.0})
    _call(disp, Cmd.SAVE_MAP, {'map_name': 'drift_map'})
    # Write a realistic keyframes.txt with z drift at (-20, -25, -1.35)
    (tmp_path / 'drift_map' / 'keyframes.txt').write_text(
        '0 1.0 0 0.0 0.0 0.0 0 0 0 1 100\n'
        '1 2.0 0 -20.0 -25.0 -1.35 0 0 0 1 100\n',
        encoding='utf-8',
    )
    disp.drain_events()

    # Load nav -> RELOCALIZING
    ack = _call(disp, Cmd.START_NAV, {'map_name': 'drift_map'})
    assert ack['ok'] is True and disp.state == SysState.RELOCALIZING

    # Can mark points directly on map & teleop while RELOCALIZING, emitting data_synced
    rec = _call(disp, Cmd.RECORD_POINT, {'name': '远端点', 'x': -19.5, 'y': -24.8, 'yaw': 0.0})
    assert rec['ok'] is True
    evs = disp.drain_events()
    assert any(e.get('event') == 'data_synced' and e.get('map_name') == 'drift_map' for e in evs)

    tele = _call(disp, Cmd.TELEOP_VEL, {'vx': 0.15, 'wz': 0.4}, req_id='t_reloc')
    assert tele['ok'] is True

    # Manual SET_INITIAL_POSE near (-20, -25) automatically fills z=-1.35 from nearest keyframe
    init_ack = _call(disp, Cmd.SET_INITIAL_POSE, {'x': -19.8, 'y': -25.1, 'yaw': 2.5})
    assert init_ack['ok'] is True
    assert init_ack['data']['z'] == -1.35
    assert adp.published_initial_poses[-1] == (-19.8, -25.1, 2.5, -1.35)
    assert disp.state == SysState.RELOCALIZING

    # Once NAV_READY, re-sending SET_INITIAL_POSE resets back to RELOCALIZING
    adp.nav_ready = True
    disp.tick()
    assert disp.state == SysState.NAV_READY
    reinit = _call(disp, Cmd.SET_INITIAL_POSE, {'x': 0.1, 'y': 0.2, 'yaw': 0.0})
    assert reinit['ok'] is True
    assert reinit['data']['z'] == 0.0
    assert disp.state == SysState.RELOCALIZING

