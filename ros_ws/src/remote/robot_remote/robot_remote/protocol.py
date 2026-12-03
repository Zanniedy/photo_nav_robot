from dataclasses import dataclass
from enum import Enum, IntEnum
import json
import math
import re
from typing import Any

MAX_MESSAGE_BYTES = 65536
_IDENT_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$')
_RESERVED_NAMES = frozenset({'_staging', '_live_mapping'})


class Cmd(IntEnum):
    GET_STATUS = 100
    GET_DIAGNOSTICS = 101
    START_MAPPING = 1001
    RECORD_POINT = 1002
    DELETE_POINT = 1003
    SAVE_MAP = 1004
    CANCEL_MAPPING = 1005
    SET_HOME = 1006
    TELEOP_VEL = 2001
    LIST_MAPS = 3000
    START_NAV = 3001
    STOP_NAV = 3002
    GET_MAP_DATA = 3003
    SAVE_ROUTE = 3004
    DELETE_ROUTE = 3005
    DELETE_MAP = 3006
    SET_INITIAL_POSE = 3007
    SAVE_TRACK = 3008
    AUTO_GEN_TRACK = 3009
    SET_TRACK_MODE = 3010
    START_TRACK_RECORD = 3011
    STOP_TRACK_RECORD = 3012
    GOTO_POINT = 4001
    START_PATROL = 4002
    PAUSE_PATROL = 4003
    RESUME_PATROL = 4004
    STOP_TASK = 4005
    RETURN_HOME = 4006
    INTERACTION_HEARTBEAT = 5001
    INTERACTION_DONE = 5002
    SET_LED = 5003
    GET_INTERACTION_STATUS = 5004
    ESTOP = 9001
    ESTOP_RELEASE = 9002


class SysState(str, Enum):
    IDLE = 'IDLE'
    MAPPING = 'MAPPING'
    SAVING_MAP = 'SAVING_MAP'
    RELOCALIZING = 'RELOCALIZING'
    NAV_READY = 'NAV_READY'
    PATROLLING = 'PATROLLING'
    PATROL_PAUSED = 'PATROL_PAUSED'
    RETURNING_HOME = 'RETURNING_HOME'
    ESTOPPED = 'ESTOPPED'


class ErrCode(str, Enum):
    OK = 'OK'
    BAD_REQUEST = 'BAD_REQUEST'
    UNKNOWN_CMD = 'UNKNOWN_CMD'
    INVALID_STATE = 'INVALID_STATE'
    NOT_FOUND = 'NOT_FOUND'
    POSE_UNAVAILABLE = 'POSE_UNAVAILABLE'
    HOME_NOT_SET = 'HOME_NOT_SET'
    LOCALIZATION_LOST = 'LOCALIZATION_LOST'
    SAVE_FAILED = 'SAVE_FAILED'
    ESTOPPED = 'ESTOPPED'
    INTERNAL_ERROR = 'INTERNAL_ERROR'


class CommandError(Exception):
    def __init__(self, code: ErrCode, msg: str):
        super().__init__(msg)
        self.code = code
        self.msg = msg


@dataclass(frozen=True)
class RequestEnvelope:
    cmd: Cmd
    req_id: str | None
    data: dict[str, Any]


def _reject_non_finite(constant: str) -> None:
    raise ValueError(f'non-finite JSON constant: {constant}')


def _ensure_finite(value: Any) -> None:
    if isinstance(value, float) and not math.isfinite(value):
        raise CommandError(ErrCode.BAD_REQUEST, '浮点数必须有限')
    if isinstance(value, dict):
        for item in value.values():
            _ensure_finite(item)
    elif isinstance(value, list):
        for item in value:
            _ensure_finite(item)


def parse_request(raw: str | bytes) -> RequestEnvelope:
    if isinstance(raw, bytes):
        if len(raw) > MAX_MESSAGE_BYTES:
            raise CommandError(ErrCode.BAD_REQUEST, '消息体超过最大长度')
        try:
            text = raw.decode('utf-8')
        except UnicodeDecodeError as exc:
            raise CommandError(ErrCode.BAD_REQUEST, '消息必须是合法 UTF-8') from exc
    elif isinstance(raw, str):
        if len(raw.encode('utf-8')) > MAX_MESSAGE_BYTES:
            raise CommandError(ErrCode.BAD_REQUEST, '消息体超过最大长度')
        text = raw
    else:
        raise CommandError(ErrCode.BAD_REQUEST, '不支持的消息类型')

    try:
        payload = json.loads(text, parse_constant=_reject_non_finite)
    except (ValueError, RecursionError) as exc:
        raise CommandError(ErrCode.BAD_REQUEST, f'JSON 解析失败: {exc}') from exc

    if not isinstance(payload, dict):
        raise CommandError(ErrCode.BAD_REQUEST, '顶层消息必须是 JSON 对象')

    raw_cmd = payload.get('cmd')
    if not isinstance(raw_cmd, int) or isinstance(raw_cmd, bool):
        raise CommandError(ErrCode.BAD_REQUEST, 'cmd 必须是整型命令码')

    try:
        cmd = Cmd(raw_cmd)
    except ValueError as exc:
        raise CommandError(ErrCode.UNKNOWN_CMD, f'未知命令码: {raw_cmd}') from exc

    req_id = payload.get('req_id')
    if req_id is not None:
        if not isinstance(req_id, str) or len(req_id) > 128:
            raise CommandError(ErrCode.BAD_REQUEST, 'req_id 必须是长度不超过 128 的字符串')

    data = payload.get('data')
    if data is None:
        data = {}
    elif not isinstance(data, dict):
        raise CommandError(ErrCode.BAD_REQUEST, 'data 必须是 JSON 对象')

    _ensure_finite(data)
    return RequestEnvelope(cmd=cmd, req_id=req_id, data=data)


def validate_identifier(name: Any, field: str = 'map_name') -> str:
    if not isinstance(name, str):
        raise CommandError(ErrCode.BAD_REQUEST, f'{field} 必须是字符串')
    cleaned = name.strip()
    if cleaned in _RESERVED_NAMES or not _IDENT_RE.match(cleaned):
        raise CommandError(
            ErrCode.BAD_REQUEST,
            f'{field} 不合法（仅限字母数字开头，允许字母数字/_/-，最长 64）: {name!r}',
        )
    return cleaned


def require_finite_float(data: dict[str, Any], key: str) -> float:
    val = data.get(key)
    if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
        raise CommandError(ErrCode.BAD_REQUEST, f'{key} 必须是有限数值')
    return float(val)


def make_ack(
    cmd: int | Cmd,
    req_id: str | None,
    ok: bool = True,
    code: ErrCode = ErrCode.OK,
    msg: str = '',
    data: dict[str, Any] | None = None,
) -> dict[str, Any]:
    return {
        'type': 'ack',
        'cmd': int(cmd),
        'req_id': req_id,
        'ok': bool(ok),
        'code': code.value if isinstance(code, ErrCode) else str(code),
        'msg': msg,
        'data': data if data is not None else {},
    }


def make_status(
    state: SysState,
    map_name: str | None,
    pose: tuple[float, float, float] | None,
    localized: bool,
    estopped: bool,
    task: dict[str, Any] | None,
    *,
    track_mode: bool = True,
    track_recording: bool = False,
    track_record_points: list[list[float]] | None = None,
) -> dict[str, Any]:
    pose_dict = None
    if pose is not None:
        pose_dict = {
            'x': round(float(pose[0]), 4),
            'y': round(float(pose[1]), 4),
            'yaw': round(float(pose[2]), 4),
        }
    return {
        'type': 'status',
        'state': state.value if isinstance(state, SysState) else str(state),
        'map_name': map_name,
        'pose': pose_dict,
        'localized': bool(localized),
        'battery_pct': 100,
        'estopped': bool(estopped),
        'task': task,
        'track_mode': bool(track_mode),
        'track_recording': bool(track_recording),
        'track_record_points': list(track_record_points or []),
    }


def make_map_frame(
    map_name: str,
    width: int,
    height: int,
    resolution: float,
    origin: dict[str, float],
    data_b64: str,
    points: list[dict[str, Any]],
    home_point_id: str | None,
    routes: list[dict[str, Any]],
    track: dict[str, Any] | None = None,
) -> dict[str, Any]:
    return {
        'type': 'map',
        'map_name': map_name,
        'width': int(width),
        'height': int(height),
        'resolution': float(resolution),
        'origin': {
            'x': float(origin['x']),
            'y': float(origin['y']),
            'yaw': float(origin.get('yaw', 0.0)),
        },
        'encoding': 'zlib_u8_b64',
        'data_b64': data_b64,
        'points': points,
        'home_point_id': home_point_id,
        'routes': routes,
        'track': track if track is not None else {
            'version': 1,
            'enabled': True,
            'corridor_half_width': 0.75,
            'nodes': [],
            'edges': [],
        },
    }


def make_event(event: str, **payload: Any) -> dict[str, Any]:
    out: dict[str, Any] = {'type': 'event', 'event': event}
    out.update(payload)
    return out


def make_diagnostics(
    overall: str,
    summary: str,
    modules: list[dict[str, Any]],
    ts: float,
) -> dict[str, Any]:
    return {
        'type': 'diagnostics',
        'ts': round(float(ts), 3),
        'overall': str(overall),
        'summary': str(summary),
        'modules': modules,
    }


def make_path_frame(
    global_pts: list[list[float]],
    local_pts: list[list[float]],
) -> dict[str, Any]:
    return {
        'type': 'path',
        'global': global_pts,
        'local': local_pts,
    }


def dumps_json(obj: dict[str, Any]) -> str:
    return json.dumps(obj, ensure_ascii=False, separators=(',', ':'), allow_nan=False)
