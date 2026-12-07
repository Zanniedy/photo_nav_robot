from dataclasses import dataclass, field
import math
import threading
import time
from typing import Any, Callable

from robot_remote.map_store import MapStore, SliceConfig
from robot_remote.patrol_greeter import GreetConfig, PatrolGreeter
from robot_remote.patrol_runner import PatrolRunner, RunnerMode
from robot_remote.protocol import (
    Cmd,
    CommandError,
    ErrCode,
    RequestEnvelope,
    SysState,
    make_ack,
    make_diagnostics,
    make_event,
    make_map_frame,
    make_path_frame,
    make_status,
    require_finite_float,
    validate_identifier,
)


def _clamp(val: float, limit: float) -> float:
    return max(-limit, min(limit, val))


@dataclass(frozen=True)
class GatewayConfig:
    max_vx: float = 0.28
    max_wz: float = 0.50
    root_max_vx: float = 1.50
    root_max_wz: float = 3.00
    teleop_timeout_s: float = 0.30
    maps_root: str = '~/max_robot/maps'
    slice_cfg: SliceConfig = field(default_factory=SliceConfig)


class Dispatcher:
    def __init__(
        self,
        store: MapStore,
        supervisor: Any,
        adapter: Any,
        config: GatewayConfig | None = None,
        clock: Callable[[], float] = time.monotonic,
    ):
        self.store = store
        self.supervisor = supervisor
        self.adapter = adapter
        self.config = config or GatewayConfig()
        self._clock = clock
        self._lock = threading.RLock()

        self._state = SysState.IDLE
        self._estopped = False
        self._current_map: str | None = None
        self._events: list[dict[str, Any]] = []
        self._last_live_grid_seq: int = -1
        self._last_nav_pgm_mtime_ns: int | None = None
        self._last_path_seq: int = -1
        self._last_path_non_empty: bool = False
        self._track_mode: bool = True
        self._track_recording: bool = False
        self._track_record_pts: list[list[float]] = []

        # 遥控状态与 300ms 看门狗
        self._teleop_active = False
        self._teleop_channel = 'direct'  # 'direct' | 'gated'
        self._teleop_client: str | None = None
        self._last_teleop_ts = 0.0

        self.runner = PatrolRunner(adapter, self._on_runner_event, lock=self._lock)
        self.greeter = PatrolGreeter(
            adapter=adapter,
            runner=self.runner,
            cfg=GreetConfig(),
            on_event=self._on_greeter_event,
            clock=self._clock,
            log=lambda msg: print(msg, flush=True),
        )

    @property
    def state(self) -> SysState:
        with self._lock:
            return self._state

    def _set_state_locked(self, next_state: SysState) -> None:
        if next_state != self._state:
            prev = self._state
            self._state = next_state
            self._events.append(
                make_event('state_changed', prev=prev.value, state=next_state.value)
            )

    def _on_runner_event(self, event_name: str, payload: dict[str, Any]) -> None:
        with self._lock:
            self._events.append(make_event(event_name, **payload))
            self._sync_nav_state_locked()

    def _on_greeter_event(self, event_name: str, payload: dict[str, Any]) -> None:
        with self._lock:
            self._events.append(make_event(event_name, **payload))

    def _require_state_locked(self, allowed: set[SysState]) -> None:
        if self._state not in allowed:
            raise CommandError(
                ErrCode.INVALID_STATE,
                f'当前状态 {self._state.value} 不允许执行该命令',
            )

    def _stop_teleop_locked(self) -> None:
        if not self._teleop_active:
            return
        ch = self._teleop_channel
        self._teleop_active = False
        self._teleop_client = None
        if ch == 'raw_u' and hasattr(self.adapter, 'publish_raw_u'):
            self.adapter.publish_raw_u(0.0, 0.0)
        elif ch == 'gated':
            self.adapter.publish_gated_cmd_vel(0.0, 0.0)
        else:
            self.adapter.publish_direct_cmd_vel(0.0, 0.0)

    def on_client_disconnect(self, client_id: str) -> None:
        with self._lock:
            if self._teleop_active and self._teleop_client == client_id:
                self._stop_teleop_locked()

    def tick(self) -> None:
        with self._lock:
            now = self._clock()
            if self._teleop_active and (now - self._last_teleop_ts) > self.config.teleop_timeout_s:
                self._stop_teleop_locked()

            crashed = self.supervisor.poll_unexpected_exit()
            if crashed is not None:
                group_name, rc = crashed
                self._stop_teleop_locked()
                self._track_recording = False
                self._track_record_pts.clear()
                self.greeter.cancel('process_crashed', resume_patrol=False)
                self.runner.stop('process_crashed')
                self.adapter.clear_initial_pose()
                self._current_map = None
                if not self._estopped:
                    self._set_state_locked(SysState.IDLE)
                self._events.append(
                    make_event('process_crashed', group=group_name, returncode=rc)
                )
                return

            if self._state in (
                SysState.RELOCALIZING,
                SysState.NAV_READY,
                SysState.PATROLLING,
                SysState.PATROL_PAUSED,
                SysState.RETURNING_HOME,
            ):
                nav_ready = bool(self.adapter.is_nav_ready())
                if not nav_ready and self._state == SysState.RELOCALIZING:
                    self.adapter.poll_initial_pose_seed()
                if not nav_ready and self.greeter.is_active():
                    self.greeter.cancel('localization_lost', resume_patrol=False)
                self.runner.on_localization_changed(nav_ready)
                self.greeter.tick(
                    patrol_active=(self.runner.mode == RunnerMode.PATROL and not self._estopped),
                    nav_ready=(nav_ready and not self._estopped),
                )
                if self._track_recording and nav_ready and not self._estopped:
                    pose = self.adapter.get_pose()
                    if pose is not None:
                        px, py = round(float(pose[0]), 3), round(float(pose[1]), 3)
                        if not self._track_record_pts or math.hypot(
                            px - self._track_record_pts[-1][0],
                            py - self._track_record_pts[-1][1],
                        ) >= 0.40:
                            if len(self._track_record_pts) < 1000:
                                self._track_record_pts.append([px, py])
                self._sync_nav_state_locked()

    def _sync_nav_state_locked(self) -> None:
        if self._estopped:
            return
        if self.supervisor.active_group() != 'navigation':
            return
        if self.greeter.is_active():
            self._set_state_locked(SysState.PATROLLING)
            return
        rmode = self.runner.mode
        if rmode == RunnerMode.RETURNING_HOME:
            self._set_state_locked(SysState.RETURNING_HOME)
        elif rmode in (RunnerMode.PATROL, RunnerMode.GOTO):
            self._set_state_locked(SysState.PATROLLING)
        elif rmode == RunnerMode.PAUSED:
            self._set_state_locked(SysState.PATROL_PAUSED)
        else:
            if self.adapter.is_nav_ready():
                self._set_state_locked(SysState.NAV_READY)
            else:
                self._set_state_locked(SysState.RELOCALIZING)

    def status_frame(self) -> dict[str, Any]:
        with self._lock:
            localized = (
                bool(self.adapter.is_nav_ready())
                if self.supervisor.active_group() == 'navigation'
                else (self._state == SysState.MAPPING and self.adapter.get_pose() is not None)
            )
            return make_status(
                state=self._state,
                map_name=self._current_map,
                pose=self.adapter.get_pose(),
                localized=localized,
                estopped=self._estopped,
                task=self.runner.snapshot(),
                track_mode=self._track_mode,
                track_recording=self._track_recording,
                track_record_points=self._track_record_pts[-120:] if self._track_recording else [],
            )

    def diagnostics_frame(self) -> dict[str, Any]:
        with self._lock:
            active_group = self.supervisor.active_group()
            estopped = self._estopped
        getter = getattr(self.adapter, 'get_diagnostics', None)
        modules: list[dict[str, Any]] = []
        if callable(getter):
            modules = list(getter(active_group=active_group, estopped=estopped))
        errors = [m for m in modules if m.get('status') == 'error']
        warns = [m for m in modules if m.get('status') == 'warn']
        if errors:
            overall = 'error'
            names = '、'.join(str(m.get('name', m.get('id', ''))) for m in errors[:2])
            summary = f'{len(errors)} 项异常：{names}'
        elif warns:
            overall = 'warn'
            names = '、'.join(str(m.get('name', m.get('id', ''))) for m in warns[:2])
            summary = f'{len(warns)} 项注意：{names}'
        else:
            overall = 'ok'
            active_cnt = sum(1 for m in modules if m.get('status') == 'ok')
            summary = f'运行正常（{active_cnt}/{len(modules)} 项活跃）'
        return make_diagnostics(
            overall=overall,
            summary=summary,
            modules=modules,
            ts=time.time(),
        )

    def current_path_frame(self) -> dict[str, Any]:
        with self._lock:
            active_nav = self.supervisor.active_group() == 'navigation'
        getter = getattr(self.adapter, 'get_plan_paths', None)
        if not active_nav or not callable(getter):
            return make_path_frame([], [])
        _, g_pts, l_pts = getter()
        return make_path_frame(g_pts, l_pts)

    def poll_path_frame(self) -> dict[str, Any] | None:
        with self._lock:
            active_nav = self.supervisor.active_group() == 'navigation'
            getter = getattr(self.adapter, 'get_plan_paths', None)
            if not active_nav or not callable(getter):
                if self._last_path_non_empty:
                    self._last_path_non_empty = False
                    return make_path_frame([], [])
                return None
            seq, g_pts, l_pts = getter()
            if seq == self._last_path_seq:
                return None
            self._last_path_seq = seq
            self._last_path_non_empty = bool(g_pts or l_pts)
            return make_path_frame(g_pts, l_pts)

    def drain_events(self) -> list[dict[str, Any]]:
        with self._lock:
            out = list(self._events)
            self._events.clear()
            return out

    def _read_current_pgm_mtime_ns_locked(self) -> int | None:
        if not self._current_map:
            return None
        try:
            pgm = self.store.maps_root / self._current_map / 'map.pgm'
            return pgm.stat().st_mtime_ns if pgm.is_file() else None
        except OSError:
            return None

    def poll_live_map_frame(self) -> dict[str, Any] | None:
        with self._lock:
            if self._state == SysState.MAPPING:
                live = self.adapter.get_live_grid()
                if live is None:
                    return None
                seq, grid_dict = live
                if seq == self._last_live_grid_seq:
                    return None
                self._last_live_grid_seq = seq
                pts, home_id = self.store.list_draft()
                return make_map_frame(
                    map_name='_live_mapping',
                    width=grid_dict['width'],
                    height=grid_dict['height'],
                    resolution=grid_dict['resolution'],
                    origin=grid_dict['origin'],
                    data_b64=grid_dict['data_b64'],
                    points=pts,
                    home_point_id=home_id,
                    routes=[],
                )
            if (
                self._current_map
                and self._state
                in (
                    SysState.NAV_READY,
                    SysState.PATROLLING,
                    SysState.PATROL_PAUSED,
                    SysState.RETURNING_HOME,
                )
            ):
                mtime = self._read_current_pgm_mtime_ns_locked()
                if mtime is not None and mtime != self._last_nav_pgm_mtime_ns:
                    self._last_nav_pgm_mtime_ns = mtime
                    try:
                        return self._bundle_to_map_frame(
                            self.store.get_map_bundle(self._current_map)
                        )
                    except Exception:  # noqa: BLE001
                        return None
            return None

    def dispatch(
        self,
        env: RequestEnvelope,
        client_id: str = 'default',
    ) -> dict[str, Any] | None:
        try:
            with self._lock:
                data = self._handle_locked(env, client_id)
                if env.cmd == Cmd.TELEOP_VEL and env.req_id is None:
                    return None
                return make_ack(env.cmd, env.req_id, ok=True, code=ErrCode.OK, data=data)
        except CommandError as exc:
            return make_ack(env.cmd, env.req_id, ok=False, code=exc.code, msg=exc.msg)
        except Exception as exc:  # noqa: BLE001
            return make_ack(
                env.cmd,
                env.req_id,
                ok=False,
                code=ErrCode.INTERNAL_ERROR,
                msg=str(exc),
            )

    def _extract_optional_coords(self, d: dict[str, Any]) -> tuple[float, float, float] | None:
        if d.get('x') is not None and d.get('y') is not None:
            x = require_finite_float(d, 'x')
            y = require_finite_float(d, 'y')
            yaw = require_finite_float(d, 'yaw') if d.get('yaw') is not None else 0.0
            return (x, y, yaw)
        return None

    def _require_pose_locked(self) -> tuple[float, float, float]:
        pose = self.adapter.get_pose()
        if pose is None:
            raise CommandError(ErrCode.POSE_UNAVAILABLE, '当前无法获取有效机器人位姿')
        return pose

    def _bundle_to_map_frame(self, bundle: dict[str, Any]) -> dict[str, Any]:
        return make_map_frame(
            map_name=bundle['map_name'],
            width=bundle['width'],
            height=bundle['height'],
            resolution=bundle['resolution'],
            origin=bundle['origin'],
            data_b64=bundle['data_b64'],
            points=bundle['points'],
            home_point_id=bundle['home_point_id'],
            routes=bundle['routes'],
            track=bundle.get('track'),
        )

    def _handle_locked(self, env: RequestEnvelope, client_id: str) -> dict[str, Any]:
        cmd = env.cmd
        d = env.data

        if cmd == Cmd.GET_STATUS:
            return self.status_frame()

        if cmd == Cmd.GET_DIAGNOSTICS:
            return self.diagnostics_frame()

        if cmd == Cmd.ESTOP:
            self._stop_teleop_locked()
            self.greeter.cancel('estop', resume_patrol=False)
            self.runner.stop('estop')
            self.adapter.clear_initial_pose()
            if self.supervisor.active_group() == 'mapping':
                self.supervisor.stop_active()
            self._estopped = True
            self.adapter.set_estop(True)
            self.adapter.publish_direct_cmd_vel(0.0, 0.0)
            self._set_state_locked(SysState.ESTOPPED)
            self._events.append(make_event('estop_changed', estopped=True))
            return {'state': self._state.value}

        if cmd == Cmd.ESTOP_RELEASE:
            self._require_state_locked({SysState.ESTOPPED})
            self._estopped = False
            self.adapter.set_estop(False)
            if self.supervisor.active_group() == 'navigation':
                self._set_state_locked(
                    SysState.NAV_READY if self.adapter.is_nav_ready() else SysState.RELOCALIZING
                )
            else:
                self._current_map = None
                self._set_state_locked(SysState.IDLE)
            self._events.append(make_event('estop_changed', estopped=False))
            return {'state': self._state.value}

        if self._estopped:
            raise CommandError(ErrCode.ESTOPPED, '处于急停锁死状态，请先解除急停')

        if cmd == Cmd.TELEOP_VEL:
            self._require_state_locked({
                SysState.IDLE,
                SysState.MAPPING,
                SysState.RELOCALIZING,
                SysState.NAV_READY,
                SysState.PATROL_PAUSED,
            })
            if bool(d.get('raw_u', False)) and hasattr(self.adapter, 'publish_raw_u'):
                u_vy = _clamp(require_finite_float(d, 'vx'), 1.0)
                u_wz = _clamp(require_finite_float(d, 'wz'), 1.0)
                self.adapter.publish_raw_u(u_vy, u_wz)
                self._teleop_active = (u_vy != 0.0 or u_wz != 0.0)
                self._teleop_channel = 'raw_u'
                self._teleop_client = client_id
                self._last_teleop_ts = self._clock()
                return {'vx': u_vy, 'wz': u_wz, 'raw_u': True}
            is_root = bool(d.get('root_debug', False))
            lim_vx = self.config.root_max_vx if is_root else self.config.max_vx
            lim_wz = self.config.root_max_wz if is_root else self.config.max_wz
            vx = _clamp(require_finite_float(d, 'vx'), lim_vx)
            wz = _clamp(require_finite_float(d, 'wz'), lim_wz)
            channel = 'gated' if (not is_root and self._state in (SysState.NAV_READY, SysState.PATROL_PAUSED)) else 'direct'
            if channel == 'gated':
                self.adapter.publish_gated_cmd_vel(vx, wz)
            else:
                self.adapter.publish_direct_cmd_vel(vx, wz)
            self._teleop_active = (vx != 0.0 or wz != 0.0)
            self._teleop_channel = channel
            self._teleop_client = client_id
            self._last_teleop_ts = self._clock()
            return {'vx': vx, 'wz': wz}

        if cmd == Cmd.START_MAPPING:
            self._require_state_locked({SysState.IDLE})
            self._stop_teleop_locked()
            self.store.clear_draft()
            staging = self.store.reset_staging()
            self._last_live_grid_seq = -1
            self.supervisor.start_mapping(staging)
            self._current_map = None
            self._set_state_locked(SysState.MAPPING)
            return {'state': self._state.value}

        if cmd == Cmd.RECORD_POINT:
            self._require_state_locked({
                SysState.IDLE,
                SysState.MAPPING,
                SysState.RELOCALIZING,
                SysState.NAV_READY,
                SysState.PATROL_PAUSED,
            })
            explicit_pose = self._extract_optional_coords(d)
            pose = explicit_pose if explicit_pose is not None else self._require_pose_locked()
            name = str(d.get('name', '') or '')
            note = str(d.get('note', '') or '')
            is_home = bool(d.get('is_home', False))
            target_map = str(d.get('map_name') or '').strip()
            if self._state == SysState.MAPPING and not target_map:
                pt = self.store.record_draft_point(name, pose[0], pose[1], pose[2], note, is_home)
                self._events.append(make_event('data_synced', map_name='_live_mapping', reason='record_point'))
                return pt
            mname = target_map or (self._current_map or '')
            if not mname:
                raise CommandError(ErrCode.BAD_REQUEST, '空闲态录点需指定 map_name')
            pt = self.store.record_map_point(
                mname, name, pose[0], pose[1], pose[2], note, is_home
            )
            self._events.append(make_event('data_synced', map_name=mname, reason='record_point'))
            return pt

        if cmd == Cmd.DELETE_POINT:
            self._require_state_locked({
                SysState.IDLE,
                SysState.MAPPING,
                SysState.RELOCALIZING,
                SysState.NAV_READY,
                SysState.PATROL_PAUSED,
            })
            pid = str(d.get('point_id', '') or '').strip()
            if not pid:
                raise CommandError(ErrCode.BAD_REQUEST, '缺少 point_id')
            target_map = d.get('map_name')
            if self._state == SysState.MAPPING and not target_map:
                self.store.delete_draft_point(pid)
                self._events.append(make_event('data_synced', map_name='_live_mapping', reason='delete_point'))
                return {'deleted': pid}
            mname = str(target_map or self._current_map or '').strip()
            if not mname:
                raise CommandError(ErrCode.BAD_REQUEST, '请指定 map_name')
            self.store.delete_map_point(mname, pid)
            self._events.append(make_event('data_synced', map_name=mname, reason='delete_point'))
            return {'deleted': pid}

        if cmd == Cmd.SET_HOME:
            self._require_state_locked({
                SysState.IDLE,
                SysState.MAPPING,
                SysState.RELOCALIZING,
                SysState.NAV_READY,
                SysState.PATROL_PAUSED,
            })
            pid = str(d.get('point_id', '') or '').strip() or None
            explicit_pose = self._extract_optional_coords(d)
            use_pose = bool(d.get('use_current_pose', False))
            pose = explicit_pose if explicit_pose is not None else (
                self._require_pose_locked() if use_pose else None
            )
            target_map = d.get('map_name')
            if self._state == SysState.MAPPING and not target_map:
                res = self.store.set_draft_home(point_id=pid, pose=pose)
                self._events.append(make_event('data_synced', map_name='_live_mapping', reason='set_home'))
                return res
            mname = str(target_map or self._current_map or '').strip()
            if not mname:
                raise CommandError(ErrCode.BAD_REQUEST, '请指定 map_name')
            res = self.store.set_map_home(mname, point_id=pid, pose=pose)
            self._events.append(make_event('data_synced', map_name=mname, reason='set_home'))
            return res

        if cmd == Cmd.SAVE_MAP:
            self._require_state_locked({SysState.MAPPING})
            map_name = validate_identifier(d.get('map_name'), 'map_name')
            self._stop_teleop_locked()
            self.adapter.publish_direct_cmd_vel(0.0, 0.0)
            self._set_state_locked(SysState.SAVING_MAP)
            ok_save, save_msg = self.adapter.call_save_map(self.store.staging_dir)
            if not ok_save:
                self._set_state_locked(SysState.MAPPING)
                raise CommandError(ErrCode.SAVE_FAILED, f'保存 3D 地图包失败: {save_msg}')
            try:
                summary = self.store.finalize_staging_map(map_name)
            except Exception:
                self._set_state_locked(SysState.MAPPING)
                raise
            self.supervisor.stop_active()
            self._set_state_locked(SysState.IDLE)
            self._events.append(make_event('data_synced', map_name=map_name, reason='save_map'))
            return summary

        if cmd == Cmd.CANCEL_MAPPING:
            self._require_state_locked({SysState.MAPPING})
            self._stop_teleop_locked()
            self.adapter.publish_direct_cmd_vel(0.0, 0.0)
            self.supervisor.stop_active()
            self.store.clear_draft()
            self._set_state_locked(SysState.IDLE)
            return {'state': self._state.value}

        if cmd == Cmd.LIST_MAPS:
            return {'maps': self.store.list_maps()}

        if cmd == Cmd.START_NAV:
            self._require_state_locked({SysState.IDLE})
            map_name = validate_identifier(d.get('map_name'), 'map_name')
            mdir = self.store.require_valid_nav_map(map_name)
            bundle = self.store.get_map_bundle(map_name)
            self._stop_teleop_locked()
            home_id = bundle.get('home_point_id')
            home_pt = next(
                (
                    p
                    for p in bundle.get('points', [])
                    if (home_id and p.get('id') == home_id) or p.get('is_home')
                ),
                None,
            )
            if home_pt is not None:
                hx = float(home_pt['x'])
                hy = float(home_pt['y'])
                hyaw = float(home_pt.get('yaw', 0.0))
                hz = self.store.estimate_map_z(mdir.name, hx, hy)
                self.adapter.arm_initial_pose(hx, hy, hyaw, z=hz)
            else:
                self.adapter.clear_initial_pose()
            self.supervisor.start_navigation(mdir, mdir / 'map.yaml')
            self._current_map = mdir.name
            self._last_nav_pgm_mtime_ns = self._read_current_pgm_mtime_ns_locked()
            self._track_recording = False
            self._track_record_pts.clear()
            track_cfg = bundle.get('track') or {}
            self._track_mode = bool(track_cfg.get('enabled', True))
            pub_mode = getattr(self.adapter, 'publish_track_mode', None)
            if callable(pub_mode):
                pub_mode(self._track_mode)
            self._set_state_locked(
                SysState.NAV_READY if self.adapter.is_nav_ready() else SysState.RELOCALIZING
            )
            return {
                'state': self._state.value,
                'map_name': mdir.name,
                'map': self._bundle_to_map_frame(bundle),
            }

        if cmd == Cmd.STOP_NAV:
            self._require_state_locked({
                SysState.RELOCALIZING,
                SysState.NAV_READY,
                SysState.PATROLLING,
                SysState.PATROL_PAUSED,
                SysState.RETURNING_HOME,
            })
            self._stop_teleop_locked()
            self._track_recording = False
            self._track_record_pts.clear()
            self.greeter.cancel('stop_nav', resume_patrol=False)
            self.runner.stop('stop_nav')
            self.adapter.clear_initial_pose()
            self.supervisor.stop_active()
            self._current_map = None
            self._last_nav_pgm_mtime_ns = None
            self._set_state_locked(SysState.IDLE)
            return {'state': self._state.value}

        if cmd == Cmd.GET_MAP_DATA:
            req_map = d.get('map_name')
            if req_map:
                return self._bundle_to_map_frame(self.store.get_map_bundle(str(req_map)))
            if self._state == SysState.MAPPING:
                live = self.adapter.get_live_grid()
                pts, hid = self.store.list_draft()
                if live is None:
                    return make_map_frame(
                        map_name='_live_mapping',
                        width=0,
                        height=0,
                        resolution=self.store.slice_cfg.resolution,
                        origin={'x': 0.0, 'y': 0.0, 'yaw': 0.0},
                        data_b64='',
                        points=pts,
                        home_point_id=hid,
                        routes=[],
                    )
                _, g = live
                return make_map_frame(
                    map_name='_live_mapping',
                    width=g['width'],
                    height=g['height'],
                    resolution=g['resolution'],
                    origin=g['origin'],
                    data_b64=g['data_b64'],
                    points=pts,
                    home_point_id=hid,
                    routes=[],
                )
            if self._current_map:
                return self._bundle_to_map_frame(self.store.get_map_bundle(self._current_map))
            raise CommandError(ErrCode.BAD_REQUEST, '当前无活动地图，请指定 map_name')

        if cmd == Cmd.SAVE_ROUTE:
            mname = str(d.get('map_name') or self._current_map or '').strip()
            if not mname:
                raise CommandError(ErrCode.BAD_REQUEST, '请指定 map_name')
            rname = str(d.get('name', '') or '')
            pids = d.get('point_ids')
            if not isinstance(pids, list):
                raise CommandError(ErrCode.BAD_REQUEST, 'point_ids 必须是列表')
            loop = bool(d.get('loop', True))
            rid = str(d['route_id']).strip() if d.get('route_id') else None
            res = self.store.save_route(mname, rname, pids, loop=loop, route_id=rid)
            self._events.append(make_event('data_synced', map_name=mname, reason='save_route'))
            return res

        if cmd == Cmd.DELETE_ROUTE:
            mname = str(d.get('map_name') or self._current_map or '').strip()
            rid = str(d.get('route_id', '') or '').strip()
            if not mname or not rid:
                raise CommandError(ErrCode.BAD_REQUEST, '需提供 map_name 与 route_id')
            self.store.delete_route(mname, rid)
            self._events.append(make_event('data_synced', map_name=mname, reason='delete_route'))
            return {'deleted': rid}

        if cmd == Cmd.DELETE_MAP:
            if self._state in (SysState.MAPPING, SysState.SAVING_MAP):
                raise CommandError(ErrCode.INVALID_STATE, '建图或保存中不支持删除地图')
            mname = validate_identifier(d.get('map_name'), 'map_name')
            if self._current_map == mname:
                raise CommandError(ErrCode.INVALID_STATE, f'地图 {mname} 正在导航使用中，请先退出当前导航地图再删除')
            res = self.store.delete_map(mname)
            self._events.append(make_event('data_synced', map_name=mname, reason='delete_map'))
            return res

        if cmd == Cmd.SET_INITIAL_POSE:
            self._require_state_locked({
                SysState.RELOCALIZING,
                SysState.NAV_READY,
                SysState.PATROL_PAUSED,
            })
            x = require_finite_float(d, 'x')
            y = require_finite_float(d, 'y')
            yaw = require_finite_float(d, 'yaw') if d.get('yaw') is not None else 0.0
            self._stop_teleop_locked()
            if self._state == SysState.PATROL_PAUSED:
                self.runner.stop('reinitialize')
            z = self.store.estimate_map_z(self._current_map, x, y)
            sent = self.adapter.publish_initial_pose(x, y, yaw, z=z)
            self._set_state_locked(
                SysState.NAV_READY if self.adapter.is_nav_ready() else SysState.RELOCALIZING
            )
            return {
                'state': self._state.value,
                'x': round(x, 4),
                'y': round(y, 4),
                'z': round(z, 4),
                'yaw': round(yaw, 4),
                'published': bool(sent),
            }

        if cmd == Cmd.SAVE_TRACK:
            mname = str(d.get('map_name') or self._current_map or '').strip()
            if not mname:
                raise CommandError(ErrCode.BAD_REQUEST, '请指定 map_name')
            nodes = d.get('nodes')
            edges = d.get('edges')
            if not isinstance(nodes, list) or not isinstance(edges, list):
                raise CommandError(ErrCode.BAD_REQUEST, 'nodes 与 edges 必须是列表')
            enabled_arg = d.get('enabled') if isinstance(d.get('enabled'), bool) else None
            corridor_arg = (
                require_finite_float(d, 'corridor_half_width')
                if d.get('corridor_half_width') is not None
                else None
            )
            track = self.store.save_track(
                mname, nodes, edges, enabled=enabled_arg, corridor_half_width=corridor_arg
            )
            if mname == self._current_map:
                self._track_mode = bool(track['enabled'])
                pub_mode = getattr(self.adapter, 'publish_track_mode', None)
                if callable(pub_mode):
                    pub_mode(self._track_mode)
                pub_reload = getattr(self.adapter, 'publish_tracks_reload', None)
                if callable(pub_reload):
                    pub_reload()
            self._events.append(make_event('data_synced', map_name=mname, reason='save_track'))
            return {'map_name': mname, 'track': track}

        if cmd == Cmd.AUTO_GEN_TRACK:
            mname = str(d.get('map_name') or self._current_map or '').strip()
            if not mname:
                raise CommandError(ErrCode.BAD_REQUEST, '请指定 map_name')
            spacing = (
                require_finite_float(d, 'spacing') if d.get('spacing') is not None else 0.75
            )
            loop_dist = (
                require_finite_float(d, 'loop_connect_dist')
                if d.get('loop_connect_dist') is not None
                else 1.40
            )
            track = self.store.auto_generate_track(
                mname, spacing=spacing, loop_connect_dist=loop_dist
            )
            if mname == self._current_map:
                self._track_mode = bool(track['enabled'])
                pub_mode = getattr(self.adapter, 'publish_track_mode', None)
                if callable(pub_mode):
                    pub_mode(self._track_mode)
                pub_reload = getattr(self.adapter, 'publish_tracks_reload', None)
                if callable(pub_reload):
                    pub_reload()
            self._events.append(make_event('data_synced', map_name=mname, reason='auto_gen_track'))
            return {'map_name': mname, 'track': track}

        if cmd == Cmd.SET_TRACK_MODE:
            if not isinstance(d.get('enabled'), bool):
                raise CommandError(ErrCode.BAD_REQUEST, 'enabled 必须是布尔值')
            enabled = bool(d['enabled'])
            corridor_arg = (
                require_finite_float(d, 'corridor_half_width')
                if d.get('corridor_half_width') is not None
                else None
            )
            mname = str(d.get('map_name') or self._current_map or '').strip()
            track = None
            if mname:
                track = self.store.set_track_mode(
                    mname, enabled, corridor_half_width=corridor_arg
                )
            self._track_mode = enabled
            pub_mode = getattr(self.adapter, 'publish_track_mode', None)
            if callable(pub_mode):
                pub_mode(self._track_mode)
            if corridor_arg is not None:
                pub_reload = getattr(self.adapter, 'publish_tracks_reload', None)
                if callable(pub_reload):
                    pub_reload()
            if mname:
                self._events.append(make_event('data_synced', map_name=mname, reason='set_track_mode'))
            return {'enabled': self._track_mode, 'track': track}

        if cmd == Cmd.START_TRACK_RECORD:
            self._require_state_locked({SysState.NAV_READY, SysState.PATROL_PAUSED})
            if not self.adapter.is_nav_ready():
                raise CommandError(ErrCode.LOCALIZATION_LOST, '3D 重定位未就绪，无法录轨')
            if not self._current_map:
                raise CommandError(ErrCode.BAD_REQUEST, '当前无活动地图')
            pose = self.adapter.get_pose()
            self._track_record_pts = (
                [[round(float(pose[0]), 3), round(float(pose[1]), 3)]]
                if pose is not None
                else []
            )
            self._track_recording = True
            return {
                'recording': True,
                'point_count': len(self._track_record_pts),
            }

        if cmd == Cmd.STOP_TRACK_RECORD:
            save = bool(d.get('save', True))
            replace = bool(d.get('replace', False))
            pts = list(self._track_record_pts)
            self._track_recording = False
            self._track_record_pts.clear()
            if not save:
                return {'recording': False, 'saved': False, 'point_count': len(pts)}
            mname = str(d.get('map_name') or self._current_map or '').strip()
            if not mname:
                raise CommandError(ErrCode.BAD_REQUEST, '当前无活动地图')
            # 收尾时把当前位姿也补进末尾点
            pose = self.adapter.get_pose()
            if pose is not None:
                px, py = round(float(pose[0]), 3), round(float(pose[1]), 3)
                if not pts or math.hypot(px - pts[-1][0], py - pts[-1][1]) >= 0.15:
                    pts.append([px, py])
            track = self.store.merge_recorded_track(mname, pts, replace=replace)
            if mname == self._current_map:
                self._track_mode = bool(track['enabled'])
                pub_mode = getattr(self.adapter, 'publish_track_mode', None)
                if callable(pub_mode):
                    pub_mode(self._track_mode)
                pub_reload = getattr(self.adapter, 'publish_tracks_reload', None)
                if callable(pub_reload):
                    pub_reload()
            self._events.append(make_event('data_synced', map_name=mname, reason='record_track'))
            return {'recording': False, 'saved': True, 'track': track}

        if cmd == Cmd.GOTO_POINT:
            self._require_state_locked({SysState.NAV_READY, SysState.PATROL_PAUSED})
            if not self.adapter.is_nav_ready():
                raise CommandError(ErrCode.LOCALIZATION_LOST, '3D 重定位未就绪')
            assert self._current_map is not None
            explicit_pose = self._extract_optional_coords(d)
            if explicit_pose is not None:
                pt = {
                    'id': '_tap_goal',
                    'name': str(d.get('name') or '地图选点').strip() or '地图选点',
                    'x': explicit_pose[0],
                    'y': explicit_pose[1],
                    'yaw': explicit_pose[2],
                }
            else:
                pid = str(d.get('point_id', '') or '').strip()
                if not pid:
                    raise CommandError(ErrCode.BAD_REQUEST, '缺少 point_id 或目标坐标 x/y')
                pt = self.store.get_point(self._current_map, pid)
            self._stop_teleop_locked()
            snap = self.runner.start_goto(pt)
            self._set_state_locked(SysState.PATROLLING)
            return snap

        if cmd == Cmd.START_PATROL:
            self._require_state_locked({SysState.NAV_READY})
            if not self.adapter.is_nav_ready():
                raise CommandError(ErrCode.LOCALIZATION_LOST, '3D 重定位未就绪')
            assert self._current_map is not None
            rid = str(d['route_id']).strip() if d.get('route_id') else None
            pids = d.get('point_ids') if isinstance(d.get('point_ids'), list) else None
            loop_arg = d.get('loop') if isinstance(d.get('loop'), bool) else None
            pts, loop, resolved_rid = self.store.resolve_patrol_points(
                self._current_map, route_id=rid, point_ids=pids, loop=loop_arg
            )
            self._stop_teleop_locked()
            snap = self.runner.start_patrol(pts, loop=loop, route_id=resolved_rid)
            self._set_state_locked(SysState.PATROLLING)
            return snap

        if cmd == Cmd.PAUSE_PATROL:
            self._require_state_locked({SysState.PATROLLING})
            if self.greeter.is_active():
                self.greeter.cancel('user_pause', resume_patrol=False)
                snap = self.runner.snapshot() or {}
            else:
                snap = self.runner.pause()
            self._set_state_locked(SysState.PATROL_PAUSED)
            return snap

        if cmd == Cmd.RESUME_PATROL:
            self._require_state_locked({SysState.PATROL_PAUSED})
            if not self.adapter.is_nav_ready():
                raise CommandError(ErrCode.LOCALIZATION_LOST, '3D 重定位未就绪')
            self._stop_teleop_locked()
            snap = self.runner.resume()
            self._set_state_locked(SysState.PATROLLING)
            return snap

        if cmd == Cmd.STOP_TASK:
            self._require_state_locked({
                SysState.PATROLLING,
                SysState.PATROL_PAUSED,
                SysState.RETURNING_HOME,
            })
            self._stop_teleop_locked()
            self.greeter.cancel('stop_task', resume_patrol=False)
            self.runner.stop('stop_task')
            self._set_state_locked(
                SysState.NAV_READY if self.adapter.is_nav_ready() else SysState.RELOCALIZING
            )
            return {'state': self._state.value}

        if cmd == Cmd.RETURN_HOME:
            self._require_state_locked({
                SysState.NAV_READY,
                SysState.PATROLLING,
                SysState.PATROL_PAUSED,
            })
            if not self.adapter.is_nav_ready():
                raise CommandError(ErrCode.LOCALIZATION_LOST, '3D 重定位未就绪')
            assert self._current_map is not None
            home_pt = self.store.get_home_point(self._current_map)
            self._stop_teleop_locked()
            self.greeter.cancel('return_home', resume_patrol=False)
            snap = self.runner.start_return_home(home_pt)
            self._set_state_locked(SysState.RETURNING_HOME)
            return snap

        if cmd == Cmd.INTERACTION_HEARTBEAT:
            sid = str(d.get('session_id', '') or '').strip() or None
            ext = require_finite_float(d, 'extend_s') if d.get('extend_s') is not None else None
            res = self.greeter.heartbeat_external(session_id=sid, extend_s=ext)
            if res.get('accepted'):
                return {'alive': True, 'interaction_state': 'waiting_external', **res}
            # 未指定 session_id 时，5001 兼作常驻保活心跳帧，空闲期也返回 ok=True 防止误判脱机
            if sid is None:
                snap = self.greeter.snapshot()
                return {
                    'alive': True,
                    'accepted': False,
                    'interaction_state': snap.get('state', 'idle'),
                    'session_id': snap.get('session_id'),
                    'remaining_timeout_s': snap.get('remaining_timeout_s', 0.0),
                }
            raise CommandError(ErrCode.INVALID_STATE, str(res.get('reason', '无活动交互会话')))

        if cmd == Cmd.INTERACTION_DONE:
            sid = str(d.get('session_id', '') or '').strip() or None
            status = str(d.get('status', 'ok') or 'ok').strip()
            message = str(d.get('message', '') or '').strip()
            res = self.greeter.complete_external(session_id=sid, status=status, message=message)
            if not res.get('accepted'):
                raise CommandError(ErrCode.INVALID_STATE, str(res.get('reason', '无活动交互会话')))
            self._sync_nav_state_locked()
            return res

        if cmd == Cmd.SET_LED:
            mode = str(d.get('mode', 'text') or 'text').strip().lower()
            if mode == 'eyes':
                self.adapter.publish_led_eyes()
                return {'mode': 'eyes'}
            text = str(d.get('text', '') or '').strip()
            if not text:
                raise CommandError(ErrCode.BAD_REQUEST, 'mode=text 时必须提供非空 text')
            color = d.get('color')
            if isinstance(color, list) and len(color) == 3:
                rgb = [max(0, min(255, int(c))) for c in color]
                import json
                self.adapter.publish_led_text(json.dumps({'text': text, 'color': rgb}, ensure_ascii=False))
                return {'mode': 'text', 'text': text, 'color': rgb}
            self.adapter.publish_led_text(text)
            return {'mode': 'text', 'text': text}

        if cmd == Cmd.GET_INTERACTION_STATUS:
            return self.greeter.snapshot()

        raise CommandError(ErrCode.UNKNOWN_CMD, f'未处理的命令码: {int(cmd)}')
