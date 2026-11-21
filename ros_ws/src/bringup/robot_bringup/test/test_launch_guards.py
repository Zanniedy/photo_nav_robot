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


def test_mid70_hardware_validates_extrinsics_and_builds_single_root_tf(tmp_path):
    hw_spec = importlib.util.spec_from_file_location(
        'mid70_hardware_launch', PACKAGE / 'launch/mid70_hardware.launch.py'
    )
    hw_launch = importlib.util.module_from_spec(hw_spec)
    hw_spec.loader.exec_module(hw_launch)

    # Uncalibrated example yaml must be rejected
    bad_ctx = LaunchContext()
    bad_ctx.launch_configurations.update({
        'calibration_file': str(PACKAGE / 'config/extrinsics.example.yaml'),
        'enable_scan_projection': 'true',
    })
    with pytest.raises(ValueError, match='calibrated'):
        hw_launch.build_hardware_support_nodes(bad_ctx)

    # Valid extrinsics produces 3 static TFs + 1 scan projection node
    valid_yaml = tmp_path / 'extrinsics_valid.yaml'
    valid_yaml.write_text(
        'calibration:\n'
        '  valid: true\n'
        '  parent_frame: imu_link\n'
        '  child_frame: mid70_link\n'
        '  convention: p_imu = R_imu_lidar * p_lidar + t_imu_lidar\n'
        '  translation_m: [0.1, 0.0, 1.2]\n'
        '  quaternion_xyzw: [0.0, 0.0, 0.0, 1.0]\n',
        encoding='utf-8',
    )
    ok_ctx = LaunchContext()
    ok_ctx.launch_configurations.update({
        'calibration_file': str(valid_yaml),
        'enable_scan_projection': 'true',
    })
    support_nodes = hw_launch.build_hardware_support_nodes(ok_ctx)
    assert len(support_nodes) == 4
