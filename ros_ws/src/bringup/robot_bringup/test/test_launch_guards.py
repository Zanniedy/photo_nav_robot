import importlib.util
from pathlib import Path

import pytest
from launch import LaunchContext


PACKAGE = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location('mid70_launch', PACKAGE / 'launch/mid70.launch.py')
LAUNCH = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(LAUNCH)


def context(**overrides):
    result = LaunchContext()
    result.launch_configurations.update({
        'input_config': str(PACKAGE / 'config/input.yaml'),
        'driver_config': str(PACKAGE / 'config/mid70.example.json'),
        'bridge_config': '',
        'start_lidar': 'false',
        'start_bridge': 'false',
        'confirm_chassis_io': 'false',
        **overrides,
    })
    return result


def test_default_launch_only_creates_input_and_remote():
    assert len(LAUNCH.launch_nodes(context())) == 2


def test_chassis_requires_explicit_confirmation():
    with pytest.raises(ValueError, match='confirm_chassis_io'):
        LAUNCH.launch_nodes(context(start_bridge='true'))


def test_example_broadcast_code_cannot_start_hardware():
    with pytest.raises(ValueError, match='broadcast code'):
        LAUNCH.launch_nodes(context(start_lidar='true'))
