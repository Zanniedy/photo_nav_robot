import math
from pathlib import Path
import struct

import numpy as np

from person_locator.dynamic_cloud import (
    StaticVoxelMap,
    cluster_dynamic_xy,
    extract_dynamic_points,
    load_pcd_xyz,
    match_person_in_frustum,
)


def _write_binary_pcd(path: Path, pts: np.ndarray) -> None:
    pts = np.asarray(pts, dtype=np.float32)
    header = (
        'VERSION .7\n'
        'FIELDS x y z\n'
        'SIZE 4 4 4\n'
        'TYPE F F F\n'
        'COUNT 1 1 1\n'
        f'WIDTH {len(pts)}\n'
        'HEIGHT 1\n'
        'VIEWPOINT 0 0 0 1 0 0 0\n'
        f'POINTS {len(pts)}\n'
        'DATA binary\n'
    ).encode('ascii')
    with open(path, 'wb') as f:
        f.write(header)
        for x, y, z in pts:
            f.write(struct.pack('<fff', float(x), float(y), float(z)))


def test_static_voxel_map_removes_walls_and_keeps_dynamic_person(tmp_path):
    # 构造一面位于 x=3.2m 的静态墙（写进 map.pcd）
    ys = np.linspace(-2.0, 2.0, 41)
    zs = np.linspace(0.2, 1.8, 17)
    yy, zz = np.meshgrid(ys, zs)
    wall = np.column_stack((np.full(yy.size, 3.2), yy.ravel(), zz.ravel()))
    pcd_path = tmp_path / 'map.pcd'
    _write_binary_pcd(pcd_path, wall)

    loaded = load_pcd_xyz(str(pcd_path))
    assert len(loaded) == len(wall)

    smap = StaticVoxelMap.from_pcd(str(pcd_path), voxel_size=0.25, dilate_xy=1)
    assert not smap.empty

    # 实时帧包含同一面墙 + 站在 (2.0, 0.2, 0.5..1.5) 的行人（约 0.4m 宽、1.0m 高）
    rng = np.random.default_rng(42)
    person = np.column_stack((
        2.0 + rng.uniform(-0.08, 0.08, 40),
        0.2 + rng.uniform(-0.18, 0.18, 40),
        rng.uniform(0.45, 1.55, 40),
    ))
    live_cloud = np.vstack((wall, person))

    dyn = extract_dynamic_points(live_cloud, robot_xyz=(0.0, 0.0, 0.0), static_map=smap)
    # 墙点应全部被扣除，仅剩行人动态点
    assert len(dyn) >= 35
    assert np.all(dyn[:, 0] < 2.3)

    # 动态聚簇应只产出 1 个行人质心
    cents, widths = cluster_dynamic_xy(dyn)
    assert len(cents) == 1
    assert abs(cents[0, 0] - 2.0) < 0.15
    assert abs(cents[0, 1] - 0.2) < 0.15
    assert 0.20 <= widths[0] <= 0.60

    # 相机视椎体对准行人方位 -> 精准匹配到 (2.12, 0.2)（含 0.12m 体厚补偿）
    bearing = math.atan2(0.2, 2.0)
    matched = match_person_in_frustum(dyn, (0.0, 0.0, 0.6), bearing, 0.18, body_radius=0.12)
    assert matched is not None
    xy, r = matched
    assert abs(xy[0] - 2.12) < 0.15
    assert abs(xy[1] - 0.20) < 0.15
    assert abs(r - 2.13) < 0.15

    # 若视椎体只对着静态墙方向（无动态人）-> 返回 None，绝不误把墙当人
    wall_only = match_person_in_frustum(dyn, (0.0, 0.0, 0.6), math.atan2(-1.5, 3.2), 0.15)
    assert wall_only is None
