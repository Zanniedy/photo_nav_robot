import json
import pytest

from robot_remote.protocol import (
    Cmd,
    CommandError,
    ErrCode,
    SysState,
    make_ack,
    make_event,
    make_map_frame,
    make_status,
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
    ('{"cmd": true}', ErrCode.BAD_REQUEST),
    ('{"cmd": 2001, "data": {"vx": NaN, "wz": 0}}', ErrCode.BAD_REQUEST),
    ('{"cmd": 1001, "data": []}', ErrCode.BAD_REQUEST),
    ('{"cmd": 1001, "req_id": 123}', ErrCode.BAD_REQUEST),
])
def test_parse_invalid_requests_raise_command_error(raw, expected_code):
    with pytest.raises(CommandError) as exc:
        parse_request(raw)
    assert exc.value.code == expected_code


def test_validate_identifier_rejects_traversal():
    assert validate_identifier('floor_1-a') == 'floor_1-a'
    for bad in ('', '../etc', 'a/b', 'floor 1', '.hidden', '_staging'):
        with pytest.raises(CommandError) as exc:
            validate_identifier(bad)
        assert exc.value.code == ErrCode.BAD_REQUEST


def test_ack_status_map_and_event_envelopes():
    ack = make_ack(Cmd.START_MAPPING, 'req-9', ok=True, data={'state': SysState.MAPPING.value})
    assert ack['type'] == 'ack' and ack['ok'] is True and ack['code'] == 'OK'

    st = make_status(
        state=SysState.IDLE,
        map_name=None,
        pose=(1.2, -0.5, 0.3),
        localized=False,
        estopped=False,
        task=None,
    )
    assert st['type'] == 'status'
    assert st['battery_pct'] == 100
    assert st['pose'] == {'x': 1.2, 'y': -0.5, 'yaw': 0.3}

    mf = make_map_frame(
        map_name='floor1',
        width=10,
        height=8,
        resolution=0.05,
        origin={'x': 0.0, 'y': 0.0, 'yaw': 0.0},
        data_b64='abc',
        points=[],
        home_point_id=None,
        routes=[],
    )
    assert mf['type'] == 'map' and mf['encoding'] == 'zlib_u8_b64'

    ev = make_event('home_arrived', point_id='pt_01')
    assert json.loads(json.dumps(ev)) == {'type': 'event', 'event': 'home_arrived', 'point_id': 'pt_01'}
