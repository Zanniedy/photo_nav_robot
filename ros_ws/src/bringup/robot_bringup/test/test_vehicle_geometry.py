import importlib.util
import math
from pathlib import Path

import pytest
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
GEO_SPEC = importlib.util.spec_from_file_location(
    'vehicle_geometry', PACKAGE / 'launch/vehicle_geometry.py'
)
GEO = importlib.util.module_from_spec(GEO_SPEC)
GEO_SPEC.loader.exec_module(GEO)


def _write_calibration(tmp_path: Path, translation_m=None, quaternion_xyzw=None) -> str:
    doc = {
        'calibration': {
            'valid': True,
            'parent_frame': 'imu_link',
            'child_frame': 'mid70_link',
            'convention': 'p_imu = R_imu_lidar * p_lidar + t_imu_lidar',
            'translation_m': [0.0, 0.0, 0.85] if translation_m is None else translation_m,
            'quaternion_xyzw': [0.0, 0.0, 0.0, 1.0] if quaternion_xyzw is None else quaternion_xyzw,
        }
    }
    path = tmp_path / 'extrinsics_valid.yaml'
    path.write_text(yaml.safe_dump(doc), encoding='utf-8')
    return str(path)


def test_calibrated_vehicle_geometry_config_is_valid_and_closed(tmp_path):
    cal_path = _write_calibration(tmp_path)
    geo_path = str(PACKAGE / 'config/vehicle_geometry.yaml')

    vt = GEO.load_vehicle_transforms(cal_path, geometry_file=geo_path)

    assert vt.geometry_enabled is True
    assert vt.base_to_imu.translation == pytest.approx([-0.0110, 0.0814, 0.0])
    assert vt.base_to_lidar.translation == pytest.approx([0.0890, 0.0314, 1.20])
    # 闭环校验: T_base_imu * T_imu_base == I 且 T_base_imu * T_imu_lidar == T_base_lidar
    eye = vt.base_to_imu.compose(vt.imu_to_base)
    assert eye.translation == pytest.approx([0.0, 0.0, 0.0], abs=1e-6)
    assert eye.quaternion_xyzw == pytest.approx([0.0, 0.0, 0.0, 1.0], abs=1e-6)
    recomposed = vt.base_to_imu.compose(vt.imu_to_lidar)
    assert recomposed.translation == pytest.approx(vt.base_to_lidar.translation, abs=1e-6)
    assert recomposed.quaternion_xyzw == pytest.approx(vt.base_to_lidar.quaternion_xyzw, abs=1e-6)
    # 含 2.46° IMU 倾角在 1.20m 杆高上的投影后，推导出的 t_imu_lidar 约为 (+0.1320, +0.0016, +1.1979)
    assert vt.imu_to_lidar.translation == pytest.approx([0.1320, 0.0016, 1.1979], abs=2e-3)


def test_convention_a_prior_preserves_calibration_rotation_when_null(tmp_path):
    # 验证当 lidar_in_base.quaternion_xyzw / z 为 null 时，沿用 extrinsics_valid.yaml 的旋转与 Z
    q_cal = [0.0, 0.0, math.sin(0.25), math.cos(0.25)]
    cal_path = _write_calibration(tmp_path, translation_m=[0.12, -0.02, 0.85], quaternion_xyzw=q_cal)
    geo_yaml = tmp_path / 'prior_a.yaml'
    geo_yaml.write_text(
        yaml.safe_dump({
            'vehicle_geometry': {
                'enabled': True,
                'imu_in_base': {'translation_m': [-0.04, 0.08, 0.0], 'quaternion_xyzw': [0.0, 0.0, 0.0, 1.0]},
                'lidar_in_base': {'translation_m': [0.06, 0.03, None], 'quaternion_xyzw': None},
                'override_imu_to_lidar_translation': True,
            }
        }),
        encoding='utf-8',
    )

    vt = GEO.load_vehicle_transforms(cal_path, geometry_file=str(geo_yaml))
    assert vt.imu_to_base.translation == pytest.approx([0.04, -0.08, 0.0])
    assert vt.imu_to_lidar.translation == pytest.approx([0.10, -0.05, 0.85])
    assert vt.imu_to_lidar.quaternion_xyzw == pytest.approx(q_cal)
    assert vt.base_to_lidar.quaternion_xyzw == pytest.approx(q_cal)


def test_pure_inplace_rotation_produces_zero_base_translation(tmp_path):
    cal_path = _write_calibration(tmp_path)
    geo_path = str(PACKAGE / 'config/vehicle_geometry.yaml')
    vt = GEO.load_vehicle_transforms(cal_path, geometry_file=geo_path)

    for deg in (0.0, 45.0, 90.0, 180.0, 270.0):
        rad = math.radians(deg)
        q_w = [0.0, 0.0, math.sin(rad / 2.0), math.cos(rad / 2.0)]
        t_world_base_true = GEO.RigidTransform([0.0, 0.0, 0.0], q_w)
        t_world_imu = t_world_base_true.compose(vt.base_to_imu)
        t_world_base_recovered = t_world_imu.compose(vt.imu_to_base)
        assert t_world_base_recovered.translation == pytest.approx([0.0, 0.0, 0.0], abs=1e-6)


def test_non_identity_imu_rotation_stays_algebraically_closed(tmp_path):
    half_sqrt = 0.5 ** 0.5
    q_imu_lidar_cal = [0.0, math.sin(0.1), 0.0, math.cos(0.1)]
    cal_path = _write_calibration(tmp_path, translation_m=[0.0, 0.0, 0.5], quaternion_xyzw=q_imu_lidar_cal)

    geo_yaml = tmp_path / 'geo.yaml'
    geo_yaml.write_text(
        yaml.safe_dump({
            'vehicle_geometry': {
                'enabled': True,
                'imu_in_base': {
                    'translation_m': [-0.04, 0.08, 0.10],
                    'quaternion_xyzw': [0.0, 0.0, half_sqrt, half_sqrt],
                },
                'lidar_in_base': {
                    'translation_m': [0.06, 0.03, 0.60],
                    'quaternion_xyzw': None,
                },
                'override_imu_to_lidar_translation': True,
            }
        }),
        encoding='utf-8',
    )

    vt = GEO.load_vehicle_transforms(cal_path, geometry_file=str(geo_yaml))
    eye = vt.base_to_imu.compose(vt.imu_to_base)
    assert eye.translation == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)
    assert eye.quaternion_xyzw == pytest.approx([0.0, 0.0, 0.0, 1.0], abs=1e-9)

    recomposed = vt.base_to_imu.compose(vt.imu_to_lidar)
    assert recomposed.translation == pytest.approx(vt.base_to_lidar.translation, abs=1e-9)
    assert recomposed.quaternion_xyzw == pytest.approx(vt.base_to_lidar.quaternion_xyzw, abs=1e-9)
    assert vt.imu_to_lidar.quaternion_xyzw == pytest.approx(q_imu_lidar_cal, abs=1e-9)


def test_disabled_geometry_falls_back_to_legacy_zero_lever_arm(tmp_path):
    cal_path = _write_calibration(tmp_path, translation_m=[0.1, 0.2, 0.3])
    geo_yaml = tmp_path / 'geo_off.yaml'
    geo_yaml.write_text(yaml.safe_dump({'vehicle_geometry': {'enabled': False}}), encoding='utf-8')

    vt = GEO.load_vehicle_transforms(cal_path, geometry_file=str(geo_yaml))
    assert vt.geometry_enabled is False
    assert vt.imu_to_base.translation == [0.0, 0.0, 0.0]
    assert vt.imu_to_lidar.translation == [0.1, 0.2, 0.3]
    assert vt.base_to_lidar.translation == [0.1, 0.2, 0.3]
