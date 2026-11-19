import json


def rejection_reason(request_id, task_type, target, parameters_json):
    if not request_id.strip() or len(request_id) > 128:
        return 'invalid_request_id'
    if task_type not in ('goto', 'patrol', 'cancel'):
        return 'unsupported_task_type'
    if len(target) > 256 or (task_type != 'cancel' and not target.strip()):
        return 'invalid_target'
    if len(parameters_json) > 4096:
        return 'parameters_too_large'
    try:
        parameters = json.loads(parameters_json or '{}', parse_constant=reject_constant)
    except (ValueError, RecursionError):
        return 'invalid_parameters_json'
    if not isinstance(parameters, dict):
        return 'parameters_must_be_object'
    return 'not_configured: no planner/task backend is connected'


def reject_constant(value):
    raise ValueError(f'non-finite JSON constant: {value}')
