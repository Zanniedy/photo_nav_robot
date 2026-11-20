from enum import Enum
import threading
from typing import Any, Callable

from robot_remote.protocol import CommandError, ErrCode


class RunnerMode(str, Enum):
    IDLE = 'IDLE'
    GOTO = 'GOTO'
    PATROL = 'PATROL'
    PAUSED = 'PAUSED'
    RETURNING_HOME = 'RETURNING_HOME'


class PatrolRunner:
    def __init__(
        self,
        nav: Any,
        on_event: Callable[[str, dict[str, Any]], None],
        lock: Any = None,
    ):
        self._nav = nav
        self._on_event = on_event
        self._lock = lock if lock is not None else threading.RLock()
        self._mode = RunnerMode.IDLE
        self._points: list[dict[str, Any]] = []
        self._route_id: str | None = None
        self._loop = False
        self._current_index = 0
        self._suspended_by_localization = False
        self._goal_seq = 0
        self._goal_in_flight = False

    @property
    def mode(self) -> RunnerMode:
        with self._lock:
            return self._mode

    @property
    def suspended_by_localization(self) -> bool:
        with self._lock:
            return self._suspended_by_localization

    def start_goto(self, point: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            self._cancel_in_flight_locked()
            self._mode = RunnerMode.GOTO
            self._points = [dict(point)]
            self._route_id = None
            self._loop = False
            self._current_index = 0
            self._suspended_by_localization = False
            snap = self.snapshot()
            self._dispatch_current_locked()
            return snap or {}

    def start_patrol(
        self,
        points: list[dict[str, Any]],
        loop: bool,
        route_id: str | None = None,
    ) -> dict[str, Any]:
        if not points:
            raise CommandError(ErrCode.BAD_REQUEST, '巡逻点列表不能为空')
        with self._lock:
            self._cancel_in_flight_locked()
            self._mode = RunnerMode.PATROL
            self._points = [dict(p) for p in points]
            self._route_id = route_id
            self._loop = bool(loop)
            self._current_index = 0
            self._suspended_by_localization = False
            snap = self.snapshot()
            self._dispatch_current_locked()
            return snap or {}

    def pause(self) -> dict[str, Any]:
        with self._lock:
            if self._mode not in (RunnerMode.PATROL, RunnerMode.GOTO):
                raise CommandError(ErrCode.INVALID_STATE, f'当前任务状态不支持暂停: {self._mode.value}')
            self._cancel_in_flight_locked()
            self._mode = RunnerMode.PAUSED
            self._suspended_by_localization = False
            return self.snapshot() or {}

    def resume(self) -> dict[str, Any]:
        with self._lock:
            if self._mode != RunnerMode.PAUSED:
                raise CommandError(ErrCode.INVALID_STATE, '当前没有已暂停的巡逻任务')
            self._mode = RunnerMode.PATROL if len(self._points) > 1 or self._route_id or self._loop else RunnerMode.GOTO
            self._suspended_by_localization = False
            snap = self.snapshot()
            self._dispatch_current_locked()
            return snap or {}

    def start_return_home(self, home_point: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            self._cancel_in_flight_locked()
            self._mode = RunnerMode.RETURNING_HOME
            self._points = [dict(home_point)]
            self._route_id = None
            self._loop = False
            self._current_index = 0
            self._suspended_by_localization = False
            snap = self.snapshot()
            self._dispatch_current_locked()
            return snap or {}

    def stop(self, reason: str = 'stopped') -> None:
        del reason
        with self._lock:
            if self._mode != RunnerMode.IDLE:
                self._cancel_in_flight_locked()
            self._reset_locked()

    def on_localization_changed(self, nav_ready: bool) -> None:
        with self._lock:
            active_moving = self._mode in (
                RunnerMode.GOTO,
                RunnerMode.PATROL,
                RunnerMode.RETURNING_HOME,
            )
            if not active_moving:
                self._suspended_by_localization = False
                return

            if not nav_ready and not self._suspended_by_localization:
                self._suspended_by_localization = True
                self._cancel_in_flight_locked()
                self._on_event('localization_lost', {'task': self.snapshot()})
            elif nav_ready and self._suspended_by_localization:
                self._suspended_by_localization = False
                self._on_event('localization_recovered', {'task': self.snapshot()})
                self._dispatch_current_locked()

    def snapshot(self) -> dict[str, Any] | None:
        with self._lock:
            if self._mode == RunnerMode.IDLE or not self._points:
                return None
            target = self._points[self._current_index]
            kind_map = {
                RunnerMode.GOTO: 'goto',
                RunnerMode.PATROL: 'patrol',
                RunnerMode.PAUSED: 'patrol_paused',
                RunnerMode.RETURNING_HOME: 'return_home',
            }
            return {
                'kind': kind_map.get(self._mode, self._mode.value.lower()),
                'route_id': self._route_id,
                'current_index': self._current_index,
                'total': len(self._points),
                'target_point_id': target['id'],
                'target_name': target['name'],
                'loop': self._loop,
                'suspended_by_localization': self._suspended_by_localization,
            }

    def _cancel_in_flight_locked(self) -> None:
        self._goal_seq += 1
        if self._goal_in_flight:
            self._goal_in_flight = False
            self._nav.cancel_goal()

    def _reset_locked(self) -> None:
        self._mode = RunnerMode.IDLE
        self._points = []
        self._route_id = None
        self._loop = False
        self._current_index = 0
        self._suspended_by_localization = False
        self._goal_in_flight = False

    def _dispatch_current_locked(self) -> None:
        if self._suspended_by_localization or not self._points:
            return
        self._goal_seq += 1
        seq = self._goal_seq
        self._goal_in_flight = True
        pt = self._points[self._current_index]

        def _done(ok: bool, msg: str) -> None:
            self._handle_goal_done(seq, ok, msg)

        self._nav.send_goal(float(pt['x']), float(pt['y']), float(pt.get('yaw', 0.0)), _done)

    def _handle_goal_done(self, seq: int, ok: bool, msg: str) -> None:
        with self._lock:
            if seq != self._goal_seq or self._suspended_by_localization:
                return
            self._goal_in_flight = False
            if self._mode == RunnerMode.IDLE or not self._points:
                return

            reached = self._points[self._current_index]
            if not ok:
                failed_mode = self._mode
                self._reset_locked()
                self._on_event(
                    'nav_failed',
                    {
                        'mode': failed_mode.value,
                        'point_id': reached['id'],
                        'point_name': reached['name'],
                        'reason': msg,
                    },
                )
                return

            if self._mode == RunnerMode.RETURNING_HOME:
                self._reset_locked()
                self._on_event(
                    'home_arrived',
                    {'point_id': reached['id'], 'point_name': reached['name']},
                )
                return

            if self._mode == RunnerMode.GOTO:
                self._reset_locked()
                self._on_event(
                    'point_arrived',
                    {'point_id': reached['id'], 'point_name': reached['name']},
                )
                return

            if self._mode == RunnerMode.PATROL:
                self._on_event(
                    'point_arrived',
                    {
                        'point_id': reached['id'],
                        'point_name': reached['name'],
                        'index': self._current_index,
                        'total': len(self._points),
                    },
                )
                next_idx = self._current_index + 1
                if next_idx < len(self._points):
                    self._current_index = next_idx
                    self._dispatch_current_locked()
                elif self._loop:
                    self._current_index = 0
                    self._dispatch_current_locked()
                else:
                    route_id = self._route_id
                    self._reset_locked()
                    self._on_event('patrol_completed', {'route_id': route_id})
