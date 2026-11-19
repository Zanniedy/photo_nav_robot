import importlib.util
from pathlib import Path

import pytest
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location('processing_launch', PACKAGE / 'launch/processing.launch.py')
LAUNCH = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(LAUNCH)


def calibration_file(tmp_path, **overrides):
    document = yaml.safe_load((PACKAGE / 'config/extrinsics.example.yaml').read_text())
    document['calibration'].update(valid=True, **overrides)
    path = tmp_path / 'calibration.yaml'
    path.write_text(yaml.safe_dump(document))
    return str(path)


def test_uncalibrated_template_is_rejected():
    with pytest.raises(ValueError, match='not calibrated'):
        LAUNCH.load_extrinsics(str(PACKAGE / 'config/extrinsics.example.yaml'))


def test_transform_direction_and_rotation(tmp_path):
    half_sqrt = 0.5 ** 0.5
    result = LAUNCH.load_extrinsics(calibration_file(
        tmp_path, translation_m=[1.0, 2.0, 3.0],
        quaternion_xyzw=[0.0, 0.0, half_sqrt, half_sqrt]))
    assert result['extrinsic_T'] == [1.0, 2.0, 3.0]
    assert result['extrinsic_R'] == pytest.approx([0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0])


@pytest.mark.parametrize('overrides', [
    {'parent_frame': 'base_link'},
    {'translation_m': [float('nan'), 0.0, 0.0]},
    {'translation_m': [0.0]},
    {'quaternion_xyzw': [0.0, 0.0, 0.0, 0.0]},
    {'convention': 'inverse'},
])
def test_rejects_invalid_calibration(tmp_path, overrides):
    with pytest.raises(ValueError):
        LAUNCH.load_extrinsics(calibration_file(tmp_path, **overrides))


def test_chassis_acceleration_is_not_scaled_as_g():
    config = yaml.safe_load((PACKAGE / 'config/zhao_lio.yaml').read_text())['zhao_lio']['ros__parameters']
    assert config['acc_norm'] == config['gravity_norm'] == 9.81
    assert config['lidar_type'] == 'pointcloud2'
    assert config['publish_tf'] is False
    assert config['body_frame'] == 'imu_link'
    assert config['backend.mode'] == ''
    assert config['map_save_dir'] == ''
