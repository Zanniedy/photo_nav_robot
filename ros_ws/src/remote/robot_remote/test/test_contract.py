import pytest

from robot_remote.contract import rejection_reason


@pytest.mark.parametrize('task_type,target', [('goto', 'room'), ('patrol', 'route'), ('cancel', '')])
def test_valid_request_is_still_rejected_without_backend(task_type, target):
    assert rejection_reason('request-1', task_type, target, '{}').startswith('not_configured')


@pytest.mark.parametrize('request_id,task_type,target,payload,expected', [
    ('', 'goto', 'room', '{}', 'invalid_request_id'),
    ('request', 'cmd_vel', '', '{}', 'unsupported_task_type'),
    ('request', 'goto', '', '{}', 'invalid_target'),
    ('request', 'goto', 'room', '{', 'invalid_parameters_json'),
    ('request', 'goto', 'room', '{"speed":NaN}', 'invalid_parameters_json'),
    ('request', 'goto', 'room', '[]', 'parameters_must_be_object'),
    ('request', 'goto', 'room', ' ' * 4097, 'parameters_too_large'),
])
def test_invalid_requests(request_id, task_type, target, payload, expected):
    assert rejection_reason(request_id, task_type, target, payload) == expected
