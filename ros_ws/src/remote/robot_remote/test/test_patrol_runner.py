import pytest

from robot_remote.patrol_runner import PatrolRunner, RunnerMode
from robot_remote.protocol import CommandError, ErrCode


class FakeGoalPort:
    def __init__(self):
        self.goals = []
        self.canceled = 0
        self._cb = None

    def send_goal(self, x, y, yaw, on_done):
        self.goals.append((x, y, yaw))
        self._cb = on_done

    def cancel_goal(self):
        self.canceled += 1
        self._cb = None

    def finish(self, ok=True, msg='arrived'):
        cb, self._cb = self._cb, None
        if cb is not None:
            cb(ok, msg)


def test_loop_patrol_pause_resume_and_return_home_preempt():
    port = FakeGoalPort()
    events = []
    runner = PatrolRunner(port, lambda ev, d: events.append((ev, d)))
    pts = [
        {'id': 'p1', 'name': 'A', 'x': 1.0, 'y': 0.0, 'yaw': 0.0},
        {'id': 'p2', 'name': 'B', 'x': 2.0, 'y': 0.0, 'yaw': 1.57},
    ]

    runner.start_patrol(pts, loop=True, route_id='r1')
    assert runner.mode == RunnerMode.PATROL
    assert port.goals[-1] == (1.0, 0.0, 0.0)

    port.finish(True)
    assert runner.snapshot()['current_index'] == 1
    assert port.goals[-1] == (2.0, 0.0, 1.57)

    # Loop wraps around to index 0
    port.finish(True)
    assert runner.snapshot()['current_index'] == 0

    # Pause cancels in-flight goal and keeps index 0
    runner.pause()
    assert runner.mode == RunnerMode.PAUSED
    assert port.canceled == 1

    # Resume re-sends index 0
    runner.resume()
    assert runner.mode == RunnerMode.PATROL
    assert port.goals[-1] == (1.0, 0.0, 0.0)

    # Return home preempts patrol immediately
    home = {'id': 'h1', 'name': '充电桩', 'x': 0.0, 'y': 0.0, 'yaw': 0.0}
    runner.start_return_home(home)
    assert runner.mode == RunnerMode.RETURNING_HOME
    assert port.goals[-1] == (0.0, 0.0, 0.0)
    port.finish(True)
    assert runner.mode == RunnerMode.IDLE
    assert any(ev == 'home_arrived' for ev, _ in events)


def test_non_loop_patrol_completes_and_goto_failure_resets():
    port = FakeGoalPort()
    events = []
    runner = PatrolRunner(port, lambda ev, d: events.append((ev, d)))
    pts = [{'id': 'p1', 'name': 'A', 'x': 1.0, 'y': 0.0, 'yaw': 0.0}]

    runner.start_patrol(pts, loop=False)
    port.finish(True)
    assert runner.mode == RunnerMode.IDLE
    assert any(ev == 'patrol_completed' for ev, _ in events)

    runner.start_goto(pts[0])
    assert runner.mode == RunnerMode.GOTO
    port.finish(False, 'aborted')
    assert runner.mode == RunnerMode.IDLE
    assert any(ev == 'nav_failed' for ev, _ in events)


def test_localization_loss_suspends_and_resumes_current_target():
    port = FakeGoalPort()
    events = []
    runner = PatrolRunner(port, lambda ev, d: events.append((ev, d)))
    pts = [
        {'id': 'p1', 'name': 'A', 'x': 1.0, 'y': 0.0, 'yaw': 0.0},
        {'id': 'p2', 'name': 'B', 'x': 2.0, 'y': 0.0, 'yaw': 0.0},
    ]
    runner.start_patrol(pts, loop=False)
    runner.on_localization_changed(False)
    assert runner.suspended_by_localization is True
    assert port.canceled == 1

    runner.on_localization_changed(True)
    assert runner.suspended_by_localization is False
    assert port.goals[-1] == (1.0, 0.0, 0.0)


def test_invalid_pause_raises():
    port = FakeGoalPort()
    runner = PatrolRunner(port, lambda ev, d: None)
    with pytest.raises(CommandError) as exc:
        runner.pause()
    assert exc.value.code == ErrCode.INVALID_STATE
