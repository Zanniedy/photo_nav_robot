"""整车刚体几何与外参统一解析模块（以差速底盘旋转中心 base_link 为原点）。

变换约定（与 extrinsics.example.yaml 保持一致）：
  T_A_B = (R_A_B, t_A_B) 表示 p_A = R_A_B * p_B + t_A_B，
  即 B 坐标系原点在 A 坐标系下的坐标为 t_A_B；
  对应 ROS static_transform_publisher 的 (parent=A, child=B, t_A_B, q_A_B)。

对外输出自洽的整车变换集合：
  - imu_to_base  : T_{imu, base}  （给 static_transform_publisher imu_link -> base_link）
  - base_to_imu  : T_{base, imu}  （IMU 相对旋转中心的杆臂）
  - imu_to_lidar : T_{imu, lidar} （给 static_transform_publisher imu_link -> mid70_link 与 zhao_lio）
  - base_to_lidar: T_{base, lidar}（给 /scan 投影输出到 base_link）
  - base_to_footprint_z_m         （给 static_transform_publisher base_link -> base_footprint）
"""

import math
import os
from dataclasses import dataclass
from typing import Any, Optional, Tuple, List

import yaml


@dataclass(frozen=True)
class RigidTransform:
    translation: List[float]       # [x, y, z] in meters
    quaternion_xyzw: List[float]   # [qx, qy, qz, qw] unit quaternion

    def rotation_matrix(self) -> List[float]:
        """返回 3x3 行优先旋转矩阵（长度为 9 的 list）。"""
        qx, qy, qz, qw = self.quaternion_xyzw
        return [
            1.0 - 2.0 * (qy * qy + qz * qz),
            2.0 * (qx * qy - qz * qw),
            2.0 * (qx * qz + qy * qw),
            2.0 * (qx * qy + qz * qw),
            1.0 - 2.0 * (qx * qx + qz * qz),
            2.0 * (qy * qz - qx * qw),
            2.0 * (qx * qz - qy * qw),
            2.0 * (qy * qz + qx * qw),
            1.0 - 2.0 * (qx * qx + qy * qy),
        ]

    def rotate_vec(self, vec: List[float]) -> List[float]:
        r = self.rotation_matrix()
        x, y, z = vec
        return [
            r[0] * x + r[1] * y + r[2] * z,
            r[3] * x + r[4] * y + r[5] * z,
            r[6] * x + r[7] * y + r[8] * z,
        ]

    def inverse(self) -> 'RigidTransform':
        qx, qy, qz, qw = self.quaternion_xyzw
        q_inv = [-qx, -qy, -qz, qw]
        inv_rot = RigidTransform([0.0, 0.0, 0.0], q_inv)
        neg_t = [-self.translation[0], -self.translation[1], -self.translation[2]]
        return RigidTransform(inv_rot.rotate_vec(neg_t), q_inv)

    def compose(self, other: 'RigidTransform') -> 'RigidTransform':
        """计算 self * other：若 self = T_A_B, other = T_B_C，则返回 T_A_C。"""
        rotated = self.rotate_vec(other.translation)
        t_ac = [
            self.translation[0] + rotated[0],
            self.translation[1] + rotated[1],
            self.translation[2] + rotated[2],
        ]
        q_ac = quat_multiply(self.quaternion_xyzw, other.quaternion_xyzw)
        return RigidTransform(t_ac, q_ac)


@dataclass(frozen=True)
class VehicleTransforms:
    origin_frame: str
    footprint_frame: str
    imu_frame: str
    lidar_frame: str
    base_to_footprint_z_m: float
    base_to_imu: RigidTransform
    imu_to_base: RigidTransform
    imu_to_lidar: RigidTransform
    base_to_lidar: RigidTransform
    geometry_enabled: bool


def quat_multiply(q1: List[float], q2: List[float]) -> List[float]:
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    q = [
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    ]
    norm = math.sqrt(sum(v * v for v in q))
    if norm < 1e-12:
        raise ValueError('degenerate quaternion product')
    if q[3] < 0.0:
        norm = -norm
    return [v / norm for v in q]


def _is_finite_number(value: Any) -> bool:
    return type(value) in (int, float) and math.isfinite(value)


def _validate_vec3(value: Any, name: str) -> List[float]:
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f'{name} needs three values')
    if not all(_is_finite_number(v) for v in value):
        raise ValueError(f'{name} must be finite numeric values')
    return [float(v) for v in value]


def _validate_quat(value: Any, name: str) -> List[float]:
    if not isinstance(value, list) or len(value) != 4:
        raise ValueError(f'{name} needs four values')
    if not all(_is_finite_number(v) for v in value):
        raise ValueError(f'{name} must be finite numeric values')
    q = [float(v) for v in value]
    if abs(sum(v * v for v in q) - 1.0) > 1e-6:
        raise ValueError(f'{name} must be normalized')
    return q


def _load_validated_calibration_doc(path: str) -> Tuple[dict, RigidTransform]:
    expanded = os.path.expanduser(path)
    with open(expanded, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    if not isinstance(document, dict) or not isinstance(document.get('calibration'), dict):
        raise ValueError('calibration mapping is required')
    calibration = document['calibration']
    if calibration.get('valid') is not True:
        raise ValueError('extrinsics are not calibrated; hardware TF and processing stay disabled')
    if (calibration.get('parent_frame') != 'imu_link'
            or calibration.get('child_frame') != 'mid70_link'):
        raise ValueError('extrinsics must map mid70_link into imu_link')
    if calibration.get('convention') != 'p_imu = R_imu_lidar * p_lidar + t_imu_lidar':
        raise ValueError('unexpected extrinsic transform convention')
    translation = _validate_vec3(calibration.get('translation_m'), 'translation_m')
    quaternion = _validate_quat(calibration.get('quaternion_xyzw'), 'quaternion_xyzw')
    return document, RigidTransform(translation, quaternion)


def resolve_default_geometry_path(package_share_dir: Optional[str] = None) -> str:
    """优先使用板端 ~/max_robot/config/vehicle_geometry.yaml，其次回退到包内默认配置。"""
    board_cfg = os.path.expanduser('~/max_robot/config/vehicle_geometry.yaml')
    if os.path.isfile(board_cfg):
        return board_cfg
    candidates = []
    if package_share_dir:
        candidates.append(os.path.join(package_share_dir, 'config', 'vehicle_geometry.yaml'))
    candidates.append(
        os.path.normpath(
            os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'vehicle_geometry.yaml')
        )
    )
    for cand in candidates:
        if os.path.isfile(cand):
            return cand
    return ''


def _load_geometry_section(
    calibration_doc: dict,
    geometry_file: Optional[str],
) -> Optional[dict]:
    if geometry_file is not None:
        stripped = str(geometry_file).strip()
        if not stripped:
            return None
        expanded = os.path.expanduser(stripped)
        if not os.path.isfile(expanded):
            raise FileNotFoundError(f'vehicle geometry config not found: {expanded}')
        with open(expanded, encoding='utf-8') as stream:
            geo_doc = yaml.safe_load(stream)
        if not isinstance(geo_doc, dict) or not isinstance(geo_doc.get('vehicle_geometry'), dict):
            raise ValueError('vehicle_geometry mapping is required')
        return geo_doc['vehicle_geometry']

    embedded = calibration_doc.get('vehicle_geometry')
    if isinstance(embedded, dict):
        return embedded
    return None


def load_vehicle_transforms(
    calibration_file: str,
    geometry_file: Optional[str] = None,
) -> VehicleTransforms:
    """联合解析外参标定文件与整车几何配置，返回自洽的全套刚体变换。"""
    document, cal_imu_to_lidar = _load_validated_calibration_doc(calibration_file)
    geo = _load_geometry_section(document, geometry_file)

    identity = RigidTransform([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0])
    if geo is None or geo.get('enabled', True) is not True:
        return VehicleTransforms(
            origin_frame='base_link',
            footprint_frame='base_footprint',
            imu_frame='imu_link',
            lidar_frame='mid70_link',
            base_to_footprint_z_m=-0.9,
            base_to_imu=identity,
            imu_to_base=identity,
            imu_to_lidar=cal_imu_to_lidar,
            base_to_lidar=cal_imu_to_lidar,
            geometry_enabled=False,
        )

    origin_frame = str(geo.get('origin_frame', 'base_link')).strip() or 'base_link'
    footprint_frame = str(geo.get('footprint_frame', 'base_footprint')).strip() or 'base_footprint'
    imu_frame = str(geo.get('imu_frame', 'imu_link')).strip() or 'imu_link'
    lidar_frame = str(geo.get('lidar_frame', 'mid70_link')).strip() or 'mid70_link'

    z_fp = geo.get('base_to_footprint_z_m', -0.9)
    if not _is_finite_number(z_fp):
        raise ValueError('base_to_footprint_z_m must be finite numeric')
    base_to_footprint_z = float(z_fp)

    imu_cfg = geo.get('imu_in_base')
    if not isinstance(imu_cfg, dict):
        raise ValueError('vehicle_geometry.imu_in_base mapping is required')
    t_base_imu = _validate_vec3(imu_cfg.get('translation_m'), 'imu_in_base.translation_m')
    q_base_imu_raw = imu_cfg.get('quaternion_xyzw')
    q_base_imu = (
        [0.0, 0.0, 0.0, 1.0]
        if q_base_imu_raw is None
        else _validate_quat(q_base_imu_raw, 'imu_in_base.quaternion_xyzw')
    )
    base_to_imu = RigidTransform(t_base_imu, q_base_imu)
    imu_to_base = base_to_imu.inverse()

    # 若未覆盖 imu->lidar，直接用 base_to_imu * cal_imu_to_lidar 推导 base_to_lidar
    cal_base_to_lidar = base_to_imu.compose(cal_imu_to_lidar)
    lidar_cfg = geo.get('lidar_in_base')
    override_t = bool(geo.get('override_imu_to_lidar_translation', True))

    if isinstance(lidar_cfg, dict) and override_t:
        raw_t = lidar_cfg.get('translation_m')
        if not isinstance(raw_t, list) or len(raw_t) != 3:
            raise ValueError('lidar_in_base.translation_m needs three values')
        resolved_t: list[float] = []
        for idx, val in enumerate(raw_t):
            if val is None:
                resolved_t.append(cal_base_to_lidar.translation[idx])
            elif _is_finite_number(val):
                resolved_t.append(float(val))
            else:
                raise ValueError('lidar_in_base.translation_m entries must be finite numbers or null')

        raw_q = lidar_cfg.get('quaternion_xyzw')
        if raw_q is None:
            # 保持当前外参旋转（R_imu_lidar 不变 -> R_base_lidar = R_base_imu * R_imu_lidar）
            resolved_q = cal_base_to_lidar.quaternion_xyzw
        else:
            resolved_q = _validate_quat(raw_q, 'lidar_in_base.quaternion_xyzw')

        base_to_lidar = RigidTransform(resolved_t, resolved_q)
        imu_to_lidar = imu_to_base.compose(base_to_lidar)
    else:
        imu_to_lidar = cal_imu_to_lidar
        base_to_lidar = cal_base_to_lidar

    return VehicleTransforms(
        origin_frame=origin_frame,
        footprint_frame=footprint_frame,
        imu_frame=imu_frame,
        lidar_frame=lidar_frame,
        base_to_footprint_z_m=base_to_footprint_z,
        base_to_imu=base_to_imu,
        imu_to_base=imu_to_base,
        imu_to_lidar=imu_to_lidar,
        base_to_lidar=base_to_lidar,
        geometry_enabled=True,
    )
