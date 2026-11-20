# RDK X5 Mobile Task Gateway Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build the low-overhead RDK X5 task gateway (`mobile_gateway`) on the `mid70` stack that routes integer command codes over a single WebSocket (`:8765`) to orchestrate online mapping with teleop, waypoint/home recording, atomic 3D+2D map saving, 3D relocalization, patrol/goto/return-home execution, software e-stop, and `--mock` hardware-free testing for the Flutter mobile app.

**Architecture:** Implement a modular single-process gateway inside `ros_ws/src/remote/robot_remote` using system Python 3.10 (`asyncio` + `websockets` + `numpy` + `zlib` + a single `rclpy` node), completely eliminating `rosbridge_server` and FastAPI overhead. Keep hardware (`mid70.launch.py` + static TFs + `/scan` projection) resident, supervise mutually exclusive `mapping` and `navigation` subprocess groups via `start_new_session=True`, route teleop Twist cleanly around `localization_gate_node` with a 300ms watchdog, and fix `localization_gate_node.py` to handle `TRANSIENT_LOCAL` `/zhao_lio/backend/state`.

**Tech Stack:** ROS 2 Humble (`/usr/bin/python3` 3.10), `rclpy`, `websockets` (9.1, system-installed), `numpy`, `PyYAML`, `zlib`, `pytest`.

**Spec:** `docs/superpowers/specs/2026-11-19-mobile-task-gateway-design.md`

## Global Constraints

- **Python interpreter & build isolation:** Host machine has Miniconda Python 3.14 on default `PATH` which breaks ROS 2 Humble `rclpy` and `colcon`. Always run tests and builds with `/usr/bin/python3` and clean PATH (`env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "source /opt/ros/humble/setup.bash && ..."`).
- **Backward compatibility:** Keep existing `robot_remote/contract.py`, `robot_remote/node.py` (`remote_node`), `test_contract.py`, `test_ros_remote.py`, and `robot_bringup/config/contracts.yaml` intact so all pre-existing layout and contract tests continue to pass.
- **Battery telemetry:** Fixed `battery_pct: 100` in all status frames; no low-battery auto-trigger; manual `SET_HOME (1006)` and `RETURN_HOME (4006)` fully supported.
- **Low-overhead 2D map wire encoding:** `OccupancyGrid` `int8` row-major array (`-1` unknown -> `255`, `0` free -> `0`, `100` occupied -> `100`) compressed with `zlib.compress(..., level=6)` and Base64-encoded (`encoding: "zlib_u8_b64"`). Push every 3.0s during `MAPPING` when updated; push once on `START_NAV` or `GET_MAP_DATA (3003)`.
- **Git commits:** The working tree on branch `mid70` already contains uncommitted user changes. Do NOT run `git commit` unless explicitly requested by the user.

---

## Planned File Map

- Modify: `ros_ws/src/planning/robot_nav/scripts/localization_gate_node.py` — Subscribe to `/zhao_lio/backend/state` with `TRANSIENT_LOCAL` QoS, reject `"untrusted"` states, and avoid false 2.0s expiry on latched `NORMAL` state.
- Create: `ros_ws/src/planning/robot_nav/test/test_localization_gate.py` — Unit tests for `localization_gate_node.py` state parsing and latched state retention.
- Create: `ros_ws/src/remote/robot_remote/robot_remote/protocol.py` — Command codes (`Cmd`), system states (`SysState`), error codes (`ErrCode`), request validation, and downlink frame builders.
- Create: `ros_ws/src/remote/robot_remote/test/test_protocol.py` — Unit tests for protocol parsing, NaN/Inf rejection, and frame serialization.
- Create: `ros_ws/src/remote/robot_remote/robot_remote/map_store.py` — PCD reader (ASCII + binary), Z-slice 3D-to-2D trinary grid projection, PGM/YAML writer, `zlib_u8_b64` codec, draft waypoint store, and `points.json` (points, home point, routes) atomic store.
- Create: `ros_ws/src/remote/robot_remote/test/test_map_store.py` — Unit tests for PCD projection, `zlib_u8_b64` round-trip, draft merging, home point, and routes CRUD.
- Create: `ros_ws/src/remote/robot_remote/robot_remote/patrol_runner.py` — Pure Python navigation/patrol/return-home state machine with localization-loss suspension and automatic resume.
- Create: `ros_ws/src/remote/robot_remote/test/test_patrol_runner.py` — Unit tests for single-point goto, single/loop patrol, pause/resume, return-home preemption, and localization drop/recovery.
- Create: `ros_ws/src/remote/robot_remote/robot_remote/proc_supervisor.py` — POSIX process-group supervisor (`start_new_session=True`, `SIGINT` -> `SIGTERM` -> `SIGKILL`) for mutually exclusive `mapping` and `navigation` sessions.
- Create: `ros_ws/src/remote/robot_remote/robot_remote/dispatcher.py` — Top-level 9-state machine, 20-command router, 300ms teleop watchdog, dual-topic velocity routing (`/cmd_vel` vs `/localization_gate/input_cmd_vel`), and status/map snapshot builder.
- Create: `ros_ws/src/remote/robot_remote/test/test_dispatcher.py` — Unit tests for all state transitions, illegal-state guards, teleop routing & watchdog timeout, map saving workflow, and e-stop preemption.
- Create: `ros_ws/src/remote/robot_remote/robot_remote/ros_adapter.py` — Single `rclpy` node (`mobile_gateway_ros`) implementing `RobotAdapter` for real robot operation.
- Create: `ros_ws/src/remote/robot_remote/robot_remote/mock_adapter.py` — Hardware-free kinematic + live grid + Nav2 simulator implementing `RobotAdapter` for `--mock` mode and Flutter app testing.
- Create: `ros_ws/src/remote/robot_remote/robot_remote/gateway_node.py` — `asyncio` + `websockets` server (`ws://0.0.0.0:8765`), periodic 10Hz tick / 4Hz status / 3s live map loops, and CLI (`--mock`, `--config`, `--port`).
- Create: `ros_ws/src/remote/robot_remote/test/test_ws_gateway.py` — End-to-end WebSocket client test driving the complete `mapping -> teleop -> record points -> set home -> save map -> start nav -> relocalize -> patrol -> pause/resume -> return home -> estop` lifecycle.
- Create: `ros_ws/src/remote/robot_remote/config/gateway.yaml` — Default gateway runtime parameters.
- Create: `ros_ws/src/remote/robot_remote/launch/mapping_session.launch.py` — Subprocess launch for `zhao_lio` (`mapping` mode, `map_publish_period:=2.5`) + `map_3d_to_2d`.
- Create: `ros_ws/src/remote/robot_remote/launch/nav_session.launch.py` — Subprocess launch for `zhao_lio` (`localization` mode) + `nav2.launch.py` (`safety_gate:=true`).
- Create: `ros_ws/src/remote/robot_remote/launch/mobile_gateway.launch.py` — Top-level RDK X5 entry launching resident `mid70.launch.py`, static TFs, `/scan` projection, and `mobile_gateway`.
- Modify: `ros_ws/src/bringup/robot_bringup/launch/mid70.launch.py` — Add `start_remote` launch argument (default `'true'`) so `mobile_gateway.launch.py` can disable the placeholder `remote_node` cleanly without affecting existing launch files.
- Modify: `ros_ws/src/remote/robot_remote/package.xml` & `ros_ws/src/remote/robot_remote/setup.py` — Register `mobile_gateway` console script, runtime dependencies, and `config/` + `launch/` data files.

---

### Task 1: Fix `localization_gate_node.py` `TRANSIENT_LOCAL` State & Trusted Parsing

**Files:**
- Modify: `ros_ws/src/planning/robot_nav/scripts/localization_gate_node.py`
- Create: `ros_ws/src/planning/robot_nav/test/test_localization_gate.py`

**Interfaces:**
- Produces:
  - `parse_localization_state(raw: str) -> tuple[str, bool, str]` returning `(state_name, is_localized, reason)` where strings containing `"untrusted"` (e.g. `"normal untrusted"`) return `is_localized=False`.
  - `LocalizationGateNode` subscribing to `state_topic` with `TRANSIENT_LOCAL` QoS when `state_transient_local:=true` (default `True` when `state_topic == '/zhao_lio/backend/state'`, else configurable `state_timeout:=0.0` for latched topics so a stable `normal trusted` state never falsely times out after 2s).

- [ ] **Step 1: Write the failing test**

Create `ros_ws/src/planning/robot_nav/test/test_localization_gate.py`:

```python
import importlib.util
import json
from pathlib import Path
import time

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
```

- [ ] **Step 2: Run test to verify it fails**

Run:
```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "source /opt/ros/humble/setup.bash && /usr/bin/python3 -m pytest ros_ws/src/planning/robot_nav/test/test_localization_gate.py -v"
```
Expected: FAIL with `AttributeError: module 'localization_gate_node' has no attribute 'parse_localization_state'`.

- [ ] **Step 3: Implement `parse_localization_state`, `is_state_fresh`, and `TRANSIENT_LOCAL` QoS**

Update `ros_ws/src/planning/robot_nav/scripts/localization_gate_node.py`:
- Add `from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy`.
- Add pure functions `parse_localization_state(raw: str) -> tuple[str, bool, str]` and `is_state_fresh(last_state_time: float, now: float, state_timeout: float) -> bool`:
  ```python
  def parse_localization_state(raw: str) -> tuple[str, bool, str]:
      text = (raw or '').strip()
      trusted = True
      try:
          payload = json.loads(text)
          if not isinstance(payload, dict):
              raise ValueError('not object')
          state = str(payload.get('state', 'lost')).lower()
          reason = str(payload.get('why', ''))
          if payload.get('trusted') is False:
              trusted = False
      except (TypeError, ValueError, json.JSONDecodeError):
          words = text.lower().split()
          state = words[0] if words else 'lost'
          reason = text
          if 'untrusted' in words:
              trusted = False
      return state, (trusted and state in LOCALIZED_STATES), reason


  def is_state_fresh(last_state_time: float, now: float, state_timeout: float) -> bool:
      if last_state_time <= 0.0:
          return False
      if state_timeout <= 0.0:
          return True
      return (now - last_state_time) <= state_timeout
  ```
- In `LocalizationGateNode.__init__`:
  - Declare `state_transient_local` (default `True` if `state_topic == '/zhao_lio/backend/state'` else `False`) and default `state_timeout` to `0.0` when `state_topic == '/zhao_lio/backend/state'` (still overridable via parameter `-1.0` sentinel or explicit float). Specifically: declare `state_timeout` with default `-1.0`; if `< 0`, resolve to `0.0` when `state_transient_local` is `True` else `2.0`.
  - When `state_transient_local` is `True`, subscribe to `state_topic` using `QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)`.
  - Use `parse_localization_state(message.data)` in `_on_state` and `is_state_fresh(self._last_state_time, now, self.state_timeout)` in `_tick`.

- [ ] **Step 4: Run test to verify it passes**

Run:
```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "source /opt/ros/humble/setup.bash && /usr/bin/python3 -m pytest ros_ws/src/planning/robot_nav/test/test_localization_gate.py -v"
```
Expected: PASS (2 passed).

---

### Task 2: Wire Protocol & Command Code Definitions (`protocol.py`)

**Files:**
- Create: `ros_ws/src/remote/robot_remote/robot_remote/protocol.py`
- Create: `ros_ws/src/remote/robot_remote/test/test_protocol.py`

**Interfaces:**
- Produces:
  - `Cmd(IntEnum)`: `GET_STATUS=100`, `START_MAPPING=1001`, `RECORD_POINT=1002`, `DELETE_POINT=1003`, `SAVE_MAP=1004`, `CANCEL_MAPPING=1005`, `SET_HOME=1006`, `TELEOP_VEL=2001`, `LIST_MAPS=3000`, `START_NAV=3001`, `STOP_NAV=3002`, `GET_MAP_DATA=3003`, `SAVE_ROUTE=3004`, `DELETE_ROUTE=3005`, `DELETE_MAP=3006`, `GOTO_POINT=4001`, `START_PATROL=4002`, `PAUSE_PATROL=4003`, `RESUME_PATROL=4004`, `STOP_TASK=4005`, `RETURN_HOME=4006`, `ESTOP=9001`, `ESTOP_RELEASE=9002`.
  - `SysState(str, Enum)`: `IDLE`, `MAPPING`, `SAVING_MAP`, `RELOCALIZING`, `NAV_READY`, `PATROLLING`, `PATROL_PAUSED`, `RETURNING_HOME`, `ESTOPPED`.
  - `ErrCode(str, Enum)`: `OK`, `BAD_REQUEST`, `UNKNOWN_CMD`, `INVALID_STATE`, `NOT_FOUND`, `POSE_UNAVAILABLE`, `HOME_NOT_SET`, `LOCALIZATION_LOST`, `SAVE_FAILED`, `ESTOPPED`, `INTERNAL_ERROR`.
  - `CommandError(Exception)`: attributes `code: ErrCode`, `msg: str`.
  - `RequestEnvelope`: `@dataclass(frozen=True)` with `cmd: Cmd`, `req_id: str | None`, `data: dict`.
  - `parse_request(raw: str) -> RequestEnvelope`
  - `validate_identifier(name: str, field: str = 'map_name') -> str`
  - `make_ack(cmd: int, req_id: str | None, ok: bool = True, code: ErrCode = ErrCode.OK, msg: str = '', data: dict | None = None) -> dict`
  - `make_status(...) -> dict`, `make_event(event: str, **payload) -> dict`, `make_map_frame(...) -> dict`, `dumps_json(obj: dict) -> str`

- [ ] **Step 1: Write the failing test**

Create `ros_ws/src/remote/robot_remote/test/test_protocol.py`:

```python
import json
import pytest

from robot_remote.protocol import (
    Cmd,
    CommandError,
    ErrCode,
    SysState,
    make_ack,
    make_event,
    parse_request,
    validate_identifier,
)


def test_parse_valid_request_and_teleop_without_req_id():
    env = parse_request('{"cmd": 1002, "req_id": "r1", "data": {"name": "前台"}}')
    assert env.cmd == Cmd.RECORD_POINT
    assert env.req_id == 'r1'
    assert env.data == {'name': '前台'}

    tele = parse_request('{"cmd": 2001, "data": {"vx": 0.2, "wz": -0.1}}')
    assert tele.cmd == Cmd.TELEOP_VEL
    assert tele.req_id is None


@pytest.mark.parametrize('raw,expected_code', [
    ('{bad', ErrCode.BAD_REQUEST),
    ('[]', ErrCode.BAD_REQUEST),
    ('{"cmd": 9999}', ErrCode.UNKNOWN_CMD),
    ('{"cmd": "1001"}', ErrCode.BAD_REQUEST),
    ('{"cmd": 2001, "data": {"vx": NaN, "wz": 0}}', ErrCode.BAD_REQUEST),
    ('{"cmd": 1001, "data": []}', ErrCode.BAD_REQUEST),
])
def test_parse_invalid_requests_raise_command_error(raw, expected_code):
    with pytest.raises(CommandError) as exc:
        parse_request(raw)
    assert exc.value.code == expected_code


def test_validate_identifier_rejects_traversal():
    assert validate_identifier('floor_1-a') == 'floor_1-a'
    for bad in ('', '../etc', 'a/b', 'floor 1', '.hidden'):
        with pytest.raises(CommandError) as exc:
            validate_identifier(bad)
        assert exc.value.code == ErrCode.BAD_REQUEST


def test_ack_and_event_envelopes():
    ack = make_ack(Cmd.START_MAPPING, 'req-9', ok=True, data={'state': SysState.MAPPING.value})
    assert ack['type'] == 'ack' and ack['ok'] is True and ack['code'] == 'OK'
    ev = make_event('home_arrived', point_id='pt_01')
    assert json.loads(json.dumps(ev)) == {'type': 'event', 'event': 'home_arrived', 'point_id': 'pt_01'}
```

- [ ] **Step 2: Run test to verify it fails**

Run:
```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin /usr/bin/python3 -m pytest ros_ws/src/remote/robot_remote/test/test_protocol.py -v
```
Expected: FAIL with `ModuleNotFoundError: No module named 'robot_remote.protocol'`.

- [ ] **Step 3: Implement `protocol.py`**

Create `ros_ws/src/remote/robot_remote/robot_remote/protocol.py` implementing all enums, `CommandError`, `RequestEnvelope`, `parse_request` (rejecting non-finite `NaN`/`Infinity`, non-bool `int` check `isinstance(raw_cmd, int) and not isinstance(raw_cmd, bool)`, max message length 65536), `validate_identifier` (`^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$`), and downlink builders (`make_ack`, `make_status`, `make_event`, `make_map_frame`, `dumps_json`).

- [ ] **Step 4: Run test to verify it passes**

Run:
```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin PYTHONPATH=ros_ws/src/remote/robot_remote /usr/bin/python3 -m pytest ros_ws/src/remote/robot_remote/test/test_protocol.py -v
```
Expected: PASS.

---

### Task 3: Map Package, PCD-to-2D Grid Projection, `zlib_u8_b64` Codec & Store (`map_store.py`)

**Files:**
- Create: `ros_ws/src/remote/robot_remote/robot_remote/map_store.py`
- Create: `ros_ws/src/remote/robot_remote/test/test_map_store.py`

**Interfaces:**
- Consumes: `CommandError`, `ErrCode`, `validate_identifier` from `robot_remote.protocol`.
- Produces:
  - `SliceConfig(ground_z: float = 0.0, z_min: float = 0.10, z_max: float = 1.50, resolution: float = 0.05, padding_cells: int = 4)`
  - `encode_grid_zlib_b64(cells_int8: np.ndarray) -> str`
  - `decode_grid_zlib_b64(data_b64: str, width: int, height: int) -> np.ndarray`
  - `read_pcd_xyz(path: Path) -> np.ndarray` (supports ASCII & binary float32/float64 PCDs)
  - `project_points_to_grid(xyz: np.ndarray, cfg: SliceConfig) -> tuple[np.ndarray, float, float]` returning `(cells_int8[H, W], origin_x, origin_y)`
  - `write_pgm_and_yaml(directory: Path, cells_int8: np.ndarray, resolution: float, origin_x: float, origin_y: float, origin_yaw: float = 0.0) -> None`
  - `read_pgm_and_yaml(directory: Path) -> dict` returning `{width, height, resolution, origin: {x, y, yaw}, cells_int8}`
  - `MapStore(maps_root: str | Path, slice_cfg: SliceConfig | None = None)` with methods:
    - `staging_dir` property (`<maps_root>/_staging`), `reset_staging() -> Path`
    - Draft CRUD: `clear_draft()`, `list_draft() -> tuple[list[dict], str | None]`, `record_draft_point(name, x, y, yaw, note='', is_home=False) -> dict`, `delete_draft_point(point_id) -> None`, `set_draft_home(point_id=None, pose=None) -> dict`
    - Map CRUD: `finalize_staging_map(map_name: str) -> dict`, `list_maps() -> list[dict]`, `require_valid_nav_map(map_name: str) -> Path`, `get_map_bundle(map_name: str) -> dict`, `delete_map(map_name: str) -> None`
    - Saved-map Point & Route CRUD: `record_map_point(map_name, name, x, y, yaw, note='', is_home=False) -> dict`, `delete_map_point(map_name, point_id) -> None`, `set_map_home(map_name, point_id=None, pose=None) -> dict`, `get_point(map_name, point_id) -> dict`, `get_home_point(map_name) -> dict`, `save_route(map_name, name, point_ids, loop=True, route_id=None) -> dict`, `delete_route(map_name, route_id) -> None`, `resolve_patrol_points(map_name, route_id=None, point_ids=None, loop=None) -> tuple[list[dict], bool, str | None]`

- [ ] **Step 1: Write the failing test**

Create `ros_ws/src/remote/robot_remote/test/test_map_store.py`:

```python
import struct
import numpy as np
import pytest

from robot_remote.map_store import (
    MapStore,
    SliceConfig,
    decode_grid_zlib_b64,
    encode_grid_zlib_b64,
    read_pcd_xyz,
)
from robot_remote.protocol import CommandError, ErrCode


def _write_binary_pcd(path, pts):
    data = b''.join(struct.pack('<fff', *p) for p in pts)
    header = (
        'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
        f'WIDTH {len(pts)}\nHEIGHT 1\nPOINTS {len(pts)}\nDATA binary\n'
    ).encode('ascii')
    path.write_bytes(header + data)


def test_zlib_grid_codec_round_trip():
    grid = np.array([[-1, 0, 100], [100, -1, 0]], dtype=np.int8)
    encoded = encode_grid_zlib_b64(grid)
    restored = decode_grid_zlib_b64(encoded, width=3, height=2)
    assert np.array_equal(grid, restored)


def test_finalize_staging_map_projects_pcd_and_merges_draft_points(tmp_path):
    store = MapStore(tmp_path, SliceConfig(ground_z=0.0, z_min=0.1, z_max=1.5, resolution=0.1))
    staging = store.reset_staging()
    (staging / 'keyframes.txt').write_text('0 0 0 0 0 0 0 1\n', encoding='utf-8')
    (staging / 'clouds.bin').write_bytes(b'\x00\x01')
    _write_binary_pcd(staging / 'map.pcd', [
        (0.0, 0.0, 0.5),
        (1.0, 0.5, 0.8),
        (0.5, 0.5, 0.02),  # ground point below z_min -> filtered out
    ])

    p1 = store.record_draft_point('', 0.2, 0.3, 0.0)
    assert p1['name'] == '点1'
    home = store.record_draft_point('充电桩', 0.0, 0.0, 1.57, is_home=True)
    assert home['is_home'] is True

    summary = store.finalize_staging_map('floor1')
    assert summary['map_name'] == 'floor1'
    assert summary['point_count'] == 2
    assert summary['has_home'] is True

    bundle = store.get_map_bundle('floor1')
    assert bundle['encoding'] == 'zlib_u8_b64'
    cells = decode_grid_zlib_b64(bundle['data_b64'], bundle['width'], bundle['height'])
    assert int((cells == 100).sum()) == 2
    assert bundle['home_point_id'] == home['id']


def test_routes_and_delete_point_cascade(tmp_path):
    store = MapStore(tmp_path)
    staging = store.reset_staging()
    (staging / 'keyframes.txt').write_text('0\n', encoding='utf-8')
    (staging / 'clouds.bin').write_bytes(b'x')
    _write_binary_pcd(staging / 'map.pcd', [(0.0, 0.0, 0.5)])
    a = store.record_draft_point('A', 1.0, 0.0, 0.0, is_home=True)
    b = store.record_draft_point('B', 2.0, 0.0, 0.0)
    store.finalize_staging_map('m1')

    rt = store.save_route('m1', '日巡', [a['id'], b['id']], loop=True)
    pts, loop, rid = store.resolve_patrol_points('m1', route_id=rt['id'])
    assert [p['name'] for p in pts] == ['A', 'B'] and loop is True and rid == rt['id']

    store.delete_map_point('m1', a['id'])
    bundle = store.get_map_bundle('m1')
    assert bundle['home_point_id'] is None
    assert bundle['routes'][0]['point_ids'] == [b['id']]
    with pytest.raises(CommandError) as exc:
        store.get_home_point('m1')
    assert exc.value.code == ErrCode.HOME_NOT_SET
```

- [ ] **Step 2: Run test to verify it fails**

Run:
```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin PYTHONPATH=ros_ws/src/remote/robot_remote /usr/bin/python3 -m pytest ros_ws/src/remote/robot_remote/test/test_map_store.py -v
```
Expected: FAIL with `ModuleNotFoundError: No module named 'robot_remote.map_store'`.

- [ ] **Step 3: Implement `map_store.py`**

Create `ros_ws/src/remote/robot_remote/robot_remote/map_store.py`:
- `encode_grid_zlib_b64`: cast `np.int8` array to `np.uint8` (`-1` becomes `255` via two's complement `cells.astype(np.uint8).tobytes()`), `zlib.compress(raw, level=6)`, `base64.b64encode(...).decode('ascii')`.
- `decode_grid_zlib_b64`: `zlib.decompress(base64.b64decode(data_b64))` -> `np.frombuffer(..., dtype=np.uint8).astype(np.int8).reshape(height, width)`.
- `read_pcd_xyz`: parse `FIELDS`, `SIZE`, `TYPE`, `COUNT`, `POINTS`, `DATA` (`ascii` and `binary`), extract finite `(x, y, z)` rows as `np.ndarray` shape `(N, 3)` `float32`.
- `project_points_to_grid`: filter `ground_z + z_min <= z <= ground_z + z_max`; align grid origin to `resolution` with `padding_cells` margin; mark hit cells `100` and others `-1` (`np.int8`).
- `write_pgm_and_yaml` / `read_pgm_and_yaml`: write/read binary `P5` PGM (`100 -> 0`, `0 -> 254`, `-1 -> 205`, vertically flipped `np.flipud` per ROS `map_server` convention) and `map.yaml` (`mode: trinary`, `occupied_thresh: 0.65`, `free_thresh: 0.196`).
- Atomic `points.json` writes via `.points.json.tmp` + `os.replace`; atomic directory swap in `finalize_staging_map` so an existing map is cleanly replaced without half-written files.

- [ ] **Step 4: Run test to verify it passes**

Run:
```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin PYTHONPATH=ros_ws/src/remote/robot_remote /usr/bin/python3 -m pytest ros_ws/src/remote/robot_remote/test/test_map_store.py -v
```
Expected: PASS.

---

### Task 4: Navigation, Patrol & Return-Home Runner (`patrol_runner.py`)

**Files:**
- Create: `ros_ws/src/remote/robot_remote/robot_remote/patrol_runner.py`
- Create: `ros_ws/src/remote/robot_remote/test/test_patrol_runner.py`

**Interfaces:**
- Consumes: `CommandError`, `ErrCode` from `robot_remote.protocol`.
- Produces:
  - `NavGoalPort` protocol: `send_goal(x: float, y: float, yaw: float, on_done: Callable[[bool, str], None]) -> None` and `cancel_goal() -> None`.
  - `RunnerMode(str, Enum)`: `IDLE`, `GOTO`, `PATROL`, `PAUSED`, `RETURNING_HOME`.
  - `PatrolRunner(nav: NavGoalPort, on_event: Callable[[str, dict], None])` with methods:
    - `mode: RunnerMode`, `suspended_by_localization: bool`
    - `start_goto(point: dict) -> dict`
    - `start_patrol(points: list[dict], loop: bool, route_id: str | None = None) -> dict`
    - `pause() -> dict`
    - `resume() -> dict`
    - `start_return_home(home_point: dict) -> dict`
    - `stop(reason: str = 'stopped') -> None`
    - `on_localization_changed(nav_ready: bool) -> None`
    - `snapshot() -> dict | None`

- [ ] **Step 1: Write the failing test**

Create `ros_ws/src/remote/robot_remote/test/test_patrol_runner.py`:

```python
from robot_remote.patrol_runner import PatrolRunner, RunnerMode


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

    # Stale callback ignored; recovering re-dispatches p1
    runner.on_localization_changed(True)
    assert runner.suspended_by_localization is False
    assert port.goals[-1] == (1.0, 0.0, 0.0)
```

- [ ] **Step 2: Run test to verify it fails**

Run:
```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin PYTHONPATH=ros_ws/src/remote/robot_remote /usr/bin/python3 -m pytest ros_ws/src/remote/robot_remote/test/test_patrol_runner.py -v
```
Expected: FAIL with `ModuleNotFoundError: No module named 'robot_remote.patrol_runner'`.

- [ ] **Step 3: Implement `patrol_runner.py`**

Create `ros_ws/src/remote/robot_remote/robot_remote/patrol_runner.py` with monotonic generation token `_goal_seq` so stale callbacks from canceled/preempted Nav2 goals are deterministically ignored, emitting `point_arrived`, `patrol_completed`, `home_arrived`, `nav_failed`, `localization_lost`, and `localization_recovered` events.

- [ ] **Step 4: Run test to verify it passes**

Run:
```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin PYTHONPATH=ros_ws/src/remote/robot_remote /usr/bin/python3 -m pytest ros_ws/src/remote/robot_remote/test/test_patrol_runner.py -v
```
Expected: PASS.

---

### Task 5: Subprocess Supervisor (`proc_supervisor.py`) & Command Dispatcher (`dispatcher.py`)

**Files:**
- Create: `ros_ws/src/remote/robot_remote/robot_remote/proc_supervisor.py`
- Create: `ros_ws/src/remote/robot_remote/robot_remote/dispatcher.py`
- Create: `ros_ws/src/remote/robot_remote/test/test_dispatcher.py`

**Interfaces:**
- Consumes: `protocol.py`, `map_store.py`, `patrol_runner.py`.
- Produces:
  - `ProcessSupervisor`:
    - `start_mapping(staging_dir: Path) -> None`
    - `start_navigation(map_dir: Path, map_yaml: Path) -> None`
    - `stop_active() -> None`
    - `active_group() -> str | None` (`'mapping'` | `'navigation'` | `None`)
    - `poll_unexpected_exit() -> tuple[str, int] | None`
  - `RobotAdapter` interface (duck-typed for `RosAdapter` & `MockAdapter`):
    - `publish_direct_cmd_vel(vx: float, wz: float) -> None`
    - `publish_gated_cmd_vel(vx: float, wz: float) -> None`
    - `set_estop(enabled: bool) -> None`
    - `get_pose() -> tuple[float, float, float] | None`
    - `is_nav_ready() -> bool`
    - `get_live_grid() -> tuple[int, dict] | None` returning `(seq, {width, height, resolution, origin, data_b64})`
    - `call_save_map(staging_dir: Path) -> tuple[bool, str]`
    - `send_goal(x: float, y: float, yaw: float, on_done: Callable[[bool, str], None]) -> None`
    - `cancel_goal() -> None`
  - `GatewayConfig` dataclass (`max_vx=0.35`, `max_wz=0.80`, `teleop_timeout_s=0.30`, `maps_root='~/max_robot/maps'`, `slice_cfg=SliceConfig()`).
  - `Dispatcher(store: MapStore, supervisor, adapter, config: GatewayConfig, clock=time.monotonic)`:
    - `state: SysState`
    - `dispatch(env: RequestEnvelope, client_id: str = 'default') -> dict | None` (returns `ack` dict, or `None` when `TELEOP_VEL` succeeds with `req_id is None`)
    - `on_client_disconnect(client_id: str) -> None`
    - `tick() -> None` (enforces 300ms teleop watchdog, syncs `RELOCALIZING <-> NAV_READY` and `PATROLLING <-> NAV_READY`, handles unexpected subprocess crash)
    - `status_frame() -> dict`
    - `drain_events() -> list[dict]`
    - `poll_live_map_frame() -> dict | None`

- [ ] **Step 1: Write the failing test**

Create `ros_ws/src/remote/robot_remote/test/test_dispatcher.py` covering:
1. Full mapping -> teleop -> watchdog 300ms zero-stop -> record point -> set home -> save map -> idle lifecycle.
2. Illegal commands per state returning `ErrCode.INVALID_STATE` (e.g., `SAVE_MAP` in `IDLE`, `TELEOP_VEL` in `PATROLLING`, `START_MAPPING` in `NAV_READY`).
3. Dual-channel teleop routing (`IDLE`/`MAPPING` calls `publish_direct_cmd_vel`, `NAV_READY`/`PATROL_PAUSED` calls `publish_gated_cmd_vel`, disconnect immediately zeros velocity).
4. Navigation relocalization gate (`START_NAV` enters `RELOCALIZING`, transitions to `NAV_READY` when `adapter.is_nav_ready()` turns `True`, runs `START_PATROL` -> `PAUSE_PATROL` -> `RESUME_PATROL` -> `RETURN_HOME` -> `ESTOP` -> `ESTOP_RELEASE`).
5. Subprocess crash recovery (`poll_unexpected_exit` resets state to `IDLE` and queues `process_crashed` event).

- [ ] **Step 2: Run test to verify it fails**

Run:
```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin PYTHONPATH=ros_ws/src/remote/robot_remote /usr/bin/python3 -m pytest ros_ws/src/remote/robot_remote/test/test_dispatcher.py -v
```
Expected: FAIL with `ModuleNotFoundError: No module named 'robot_remote.dispatcher'`.

- [ ] **Step 3: Implement `proc_supervisor.py` and `dispatcher.py`**

Implement `ProcessSupervisor` (using `subprocess.Popen(..., start_new_session=True)` and `os.killpg` escalation `SIGINT` 4s -> `SIGTERM` 2s -> `SIGKILL`) and `Dispatcher` routing all 20 command codes cleanly.

- [ ] **Step 4: Run test to verify it passes**

Run:
```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin PYTHONPATH=ros_ws/src/remote/robot_remote /usr/bin/python3 -m pytest ros_ws/src/remote/robot_remote/test/test_dispatcher.py -v
```
Expected: PASS.

---

### Task 6: ROS Adapter (`ros_adapter.py`), Mock Adapter (`mock_adapter.py`), WebSocket Server (`gateway_node.py`) & E2E Tests

**Files:**
- Create: `ros_ws/src/remote/robot_remote/robot_remote/ros_adapter.py`
- Create: `ros_ws/src/remote/robot_remote/robot_remote/mock_adapter.py`
- Create: `ros_ws/src/remote/robot_remote/robot_remote/gateway_node.py`
- Create: `ros_ws/src/remote/robot_remote/test/test_ws_gateway.py`

**Interfaces:**
- Consumes: `protocol.py`, `map_store.py`, `proc_supervisor.py`, `dispatcher.py`.
- Produces:
  - `RosAdapter`: single `rclpy` node (`mobile_gateway_ros`) spinning on a background daemon thread (`MultiThreadedExecutor`), subscribing to `/localization_gate/status` (`String` JSON), `/map2d` (`OccupancyGrid` `TRANSIENT_LOCAL` encoded via `encode_grid_zlib_b64`), TF `map -> base_footprint` (with fallback to `/zhao_lio/backend/pose`), publishing `/cmd_vel`, `/localization_gate/input_cmd_vel`, `/robot/estop` (`TRANSIENT_LOCAL`), calling `/zhao_lio/backend/save_map` (`std_srvs/Trigger`), and driving `/navigate_to_pose` (`nav2_msgs/NavigateToPose` ActionClient).
  - `MockAdapter` + `MockSupervisor`: deterministic in-memory simulator (integrates `(vx, wz)` into robot pose at 20Hz, expands synthetic room occupancy grid during mapping, writes synthetic `keyframes.txt` + `clouds.bin` + binary `map.pcd` on `call_save_map`, transitions `is_nav_ready` to `True` 0.5s after `START_NAV`, and moves robot smoothly along `send_goal` targets).
  - `GatewayServer(dispatcher: Dispatcher, host: str = '0.0.0.0', port: int = 8765, status_hz: float = 4.0, map_interval_s: float = 3.0)` with `start()` / `stop()` async methods and `main()` CLI supporting `--mock`, `--host`, `--port`, `--maps-root`, `--config`.

- [ ] **Step 1: Write the failing E2E WebSocket test**

Create `ros_ws/src/remote/robot_remote/test/test_ws_gateway.py`:
- Spin up `GatewayServer` on an ephemeral port (`port=0`) backed by `MockAdapter` + `MockSupervisor` + temporary `maps_root`.
- Connect real `websockets.connect(...)` client and execute the complete mobile app journey:
  1. Receive initial `status` (`state == "IDLE"`, `battery_pct == 100`).
  2. Send `1001 START_MAPPING`, send `2001 TELEOP_VEL` (`vx=0.3, wz=0.1`), verify robot pose updates and live `type == "map"` frame arrives with valid `zlib_u8_b64` grid.
  3. Send `1002 RECORD_POINT` (`"前台"`), `1006 SET_HOME` (`use_current_pose=True`), `1004 SAVE_MAP` (`"office"`).
  4. Send `3000 LIST_MAPS` and `3001 START_NAV` (`"office"`), receive static `map` frame, wait for `state == "NAV_READY"`.
  5. Send `3004 SAVE_ROUTE` (`"routeA"`), `4002 START_PATROL`, `4003 PAUSE_PATROL`, `4004 RESUME_PATROL`, `4006 RETURN_HOME`, wait for `home_arrived` event and `state == "NAV_READY"`.
  6. Send `9001 ESTOP` -> verify `state == "ESTOPPED"` and `estopped == True` -> send `9002 ESTOP_RELEASE` -> verify `state == "NAV_READY"`.

- [ ] **Step 2: Run test to verify it fails**

Run:
```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin PYTHONPATH=ros_ws/src/remote/robot_remote /usr/bin/python3 -m pytest ros_ws/src/remote/robot_remote/test/test_ws_gateway.py -v
```
Expected: FAIL with `ModuleNotFoundError: No module named 'robot_remote.gateway_node'`.

- [ ] **Step 3: Implement `ros_adapter.py`, `mock_adapter.py`, and `gateway_node.py`**

Implement all three modules cleanly using `websockets.serve`, thread-safe callback marshaling (`loop.call_soon_threadsafe` or thread-safe event lock inside `Dispatcher`), and graceful shutdown.

- [ ] **Step 4: Run test to verify it passes**

Run:
```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin PYTHONPATH=ros_ws/src/remote/robot_remote /usr/bin/python3 -m pytest ros_ws/src/remote/robot_remote/test/test_ws_gateway.py -v
```
Expected: PASS.

---

### Task 7: ROS 2 Launch Files, Config, Packaging & Full Workspace Build Verification

**Files:**
- Create: `ros_ws/src/remote/robot_remote/config/gateway.yaml`
- Create: `ros_ws/src/remote/robot_remote/launch/mapping_session.launch.py`
- Create: `ros_ws/src/remote/robot_remote/launch/nav_session.launch.py`
- Create: `ros_ws/src/remote/robot_remote/launch/mobile_gateway.launch.py`
- Modify: `ros_ws/src/bringup/robot_bringup/launch/mid70.launch.py`
- Modify: `ros_ws/src/remote/robot_remote/package.xml`
- Modify: `ros_ws/src/remote/robot_remote/setup.py`

**Interfaces:**
- Consumes: `gateway_node:main` from `robot_remote`, `processing.launch.py` and `mid70.launch.py` from `robot_bringup`, `nav2.launch.py` and `pointcloud_to_laserscan_direct.py` from `robot_nav`, `mapper` from `map_3d_to_2d`.
- Produces:
  - `ros2 run robot_remote mobile_gateway --mock` (standalone hardware-free server for Flutter app development)
  - `ros2 launch robot_remote mobile_gateway.launch.py` (full RDK X5 integrated system entry)

- [ ] **Step 1: Add `start_remote` flag to `mid70.launch.py` and create config + 3 launch files**

1. In `ros_ws/src/bringup/robot_bringup/launch/mid70.launch.py`, declare `start_remote` (`default_value='true'`, `choices=['true', 'false']`) and only append `Node(package='robot_remote', executable='remote_node', ...)` when `start_remote == 'true'`.
2. Create `ros_ws/src/remote/robot_remote/config/gateway.yaml` with `host: "0.0.0.0"`, `port: 8765`, `maps_root: "~/max_robot/maps"`, `max_vx: 0.35`, `max_wz: 0.80`, `teleop_timeout_s: 0.30`, `status_hz: 4.0`, `map_interval_s: 3.0`, `slice: {ground_z: 0.0, z_min: 0.10, z_max: 1.50, resolution: 0.05}`, plus `calibration_file: "~/max_robot/config/extrinsics_valid.yaml"`.
3. Create `mapping_session.launch.py`: includes `robot_bringup/processing.launch.py` (`enabled:=true`, `backend_mode:=mapping`, `publish_tf:=true`, plus extra `zhao_lio` overrides `map_publish_period:=2.5`, `backend.save_dir:=<staging_dir>`) and `map_3d_to_2d` `mapper` node (`/zhao_lio/map -> /map2d`). Note: also pass `map_publish_period` and `backend.save_dir` cleanly via temporary override YAML or launch params! Check `processing.launch.py` — if `processing.launch.py` doesn't expose `save_dir` / `map_publish_period` yet, add optional `backend_save_dir` (default `''`) and `map_publish_period` (default `'0.0'`) arguments to `ros_ws/src/bringup/robot_bringup/launch/processing.launch.py` (backward-compatible defaults so all existing callers behave identically!).
4. Create `nav_session.launch.py`: includes `robot_bringup/processing.launch.py` (`enabled:=true`, `backend_mode:=localization`, `backend_map_path:=<map_dir>`, `publish_tf:=true`) and `robot_nav/nav2.launch.py` (`use_sim_time:=false`, `map:=<map_yaml>`, `safety_gate:=true`, `localization_state_topic:=/zhao_lio/backend/state`, `launch_rviz:=false`).
5. Create `mobile_gateway.launch.py`: includes `mid70.launch.py` (`start_lidar:=true`, `start_bridge:=true`, `confirm_chassis_io:=true`, `drive_cmd_vel:=/cmd_vel`, `cmd_wz_closed_loop:=false`, `cmd_vx_adapt:=false`, `start_remote:=false`), static TFs (`base_footprint -> base_link -> imu_link -> mid70_link`), `pointcloud_to_laserscan_direct.py` (`/input/lidar -> /scan`), and `mobile_gateway` node.
6. Update `package.xml` and `setup.py` to install `config/*.yaml`, `launch/*.launch.py`, and console script `mobile_gateway = robot_remote.gateway_node:main`.

- [ ] **Step 2: Build packages with `colcon` using system Python 3.10**

Run:
```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "source /opt/ros/humble/setup.bash && cd ros_ws && colcon --log-base log_mid70 build --build-base build_mid70 --install-base install_mid70 --packages-select robot_interfaces robot_remote robot_bringup robot_nav --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3"
```
Expected: `Summary: 4 packages finished` with 0 errors.

- [ ] **Step 3: Run the complete regression & integration test suite**

Run:
```bash
env -i HOME="$HOME" PATH=/usr/bin:/bin bash -c "source /opt/ros/humble/setup.bash && source ros_ws/install_mid70/setup.bash && ROS_DOMAIN_ID=179 ROBOT_RUN_ROS_TESTS=1 /usr/bin/python3 -m pytest ros_ws/src/remote/robot_remote/test ros_ws/src/planning/robot_nav/test/test_localization_gate.py ros_ws/src/bringup/robot_bringup/test/test_layout.py -v"
```
Expected: All tests PASS (including pre-existing `test_contract.py`, `test_ros_remote.py`, `test_layout.py` and all new unit + WebSocket E2E tests).
