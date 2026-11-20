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
