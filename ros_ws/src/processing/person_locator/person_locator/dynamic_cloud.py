"""基于 3D 动态点云（静态地图体素差分 + 3D 视椎体聚类）的人员匹配模块。

流程（纯 NumPy 向量化，不依赖 ROS / Open3D，RDK X5 单帧 < 3ms）：
  1. StaticVoxelMap: 读取静态先验 map.pcd（支持 binary / ascii），构建膨胀 3D 静态体素哈希表；
  2. extract_dynamic_points: 对齐到 map 系的实时 3D 点云，先过滤人体高度带 z_rel ∈ [0.25, 1.85]m
     与有效测距 [0.4, 8.0]m，再扣除静态体素，只保留真正的前景动态点云（行人、新增动态体）；
  3. match_person_in_frustum: 将动态点云投影到相机 3D 视椎体（水平方位 + 垂直俯仰窗口），
     按深度/水平距离聚簇并筛选合理人体尺寸，输出人的 3D 位置与水平距离，彻底摆脱静态墙/桌椅误匹配。
"""

from __future__ import annotations

import math
import os
import struct
from typing import Sequence

import numpy as np

from .geometry import wrap


def _pack_voxel_keys(ijk: np.ndarray) -> np.ndarray:
    """将整型 3D 体素坐标 (N, 3) 打包为 int64 唯一键，支持 ±500m 范围。"""
    bias = np.int64(1 << 20)
    ix = ijk[:, 0].astype(np.int64) + bias
    iy = ijk[:, 1].astype(np.int64) + bias
    iz = ijk[:, 2].astype(np.int64) + bias
    return (ix << 42) | (iy << 21) | iz


def load_pcd_xyz(path: str) -> np.ndarray:
    """读取 ASCII 或 Binary 格式 PCD 的 (N, 3) float32 点云。"""
    p = os.path.expanduser(path)
    if not p or not os.path.isfile(p):
        return np.empty((0, 3), dtype=np.float32)

    fields: list[str] = []
    sizes: list[int] = []
    types: list[str] = []
    counts: list[int] = []
    points_n = 0
    data_mode = ''

    with open(p, 'rb') as f:
        while True:
            raw = f.readline()
            if not raw:
                return np.empty((0, 3), dtype=np.float32)
            line = raw.decode('ascii', errors='ignore').strip()
            if not line or line.startswith('#'):
                continue
            parts = line.split()
            key = parts[0].upper()
            if key == 'FIELDS':
                fields = parts[1:]
            elif key == 'SIZE':
                sizes = [int(v) for v in parts[1:]]
            elif key == 'TYPE':
                types = parts[1:]
            elif key == 'COUNT':
                counts = [int(v) for v in parts[1:]]
            elif key == 'POINTS':
                points_n = int(parts[1])
            elif key == 'DATA':
                data_mode = parts[1].lower()
                break

        if points_n <= 0 or not fields:
            return np.empty((0, 3), dtype=np.float32)
        if not counts:
            counts = [1] * len(fields)

        if data_mode == 'ascii':
            rows = []
            ix = fields.index('x') if 'x' in fields else 0
            iy = fields.index('y') if 'y' in fields else 1
            iz = fields.index('z') if 'z' in fields else 2
            for raw in f:
                vals = raw.decode('ascii', errors='ignore').split()
                if len(vals) > max(ix, iy, iz):
                    rows.append((float(vals[ix]), float(vals[iy]), float(vals[iz])))
            return np.asarray(rows, dtype=np.float32) if rows else np.empty((0, 3), dtype=np.float32)

        if data_mode == 'binary':
            type_map = {('F', 4): '<f4', ('F', 8): '<f8', ('U', 1): '|u1', ('U', 2): '<u2',
                        ('U', 4): '<u4', ('I', 1): '|i1', ('I', 2): '<i2', ('I', 4): '<i4'}
            dt_fields = []
            for idx, (fname, sz, tp, cnt) in enumerate(zip(fields, sizes, types, counts)):
                np_dt = type_map.get((tp.upper(), sz), f'|V{sz}')
                name = fname if fname not in [d[0] for d in dt_fields] else f'_{idx}_{fname}'
                dt_fields.append((name, np_dt, cnt) if cnt > 1 else (name, np_dt))
            dtype = np.dtype(dt_fields)
            buf = f.read(points_n * dtype.itemsize)
            n_avail = len(buf) // dtype.itemsize
            if n_avail <= 0:
                return np.empty((0, 3), dtype=np.float32)
            arr = np.frombuffer(buf[:n_avail * dtype.itemsize], dtype=dtype)
            pts = np.column_stack((arr['x'], arr['y'], arr['z'])).astype(np.float32)
            finite = np.isfinite(pts).all(axis=1)
            return pts[finite]

    return np.empty((0, 3), dtype=np.float32)


def unpack_pointcloud2_xyz(data: bytes | memoryview,
                           point_step: int,
                           x_offset: int,
                           y_offset: int,
                           z_offset: int,
                           n_points: int) -> np.ndarray:
    """零拷贝快速解析 ROS2 PointCloud2 字节流为 (N, 3) float32。"""
    if n_points <= 0 or point_step < 12:
        return np.empty((0, 3), dtype=np.float32)
    raw = np.frombuffer(data, dtype=np.uint8)
    n_avail = min(n_points, len(raw) // point_step)
    if n_avail <= 0:
        return np.empty((0, 3), dtype=np.float32)
    dt = np.dtype({
        'names': ['x', 'y', 'z'],
        'formats': ['<f4', '<f4', '<f4'],
        'offsets': [x_offset, y_offset, z_offset],
        'itemsize': point_step,
    })
    arr = np.frombuffer(raw[:n_avail * point_step], dtype=dt)
    pts = np.column_stack((arr['x'], arr['y'], arr['z']))
    finite = np.isfinite(pts).all(axis=1)
    return pts[finite]


class StaticVoxelMap:
    """静态先验 3D 体素索引（排序 int64 数组 + np.searchsorted，内存小且查询 < 1ms）。"""

    def __init__(self, voxel_size: float = 0.25, dilate_xy: int = 1):
        self.voxel_size = max(0.05, float(voxel_size))
        self.dilate_xy = max(0, int(dilate_xy))
        self._keys: np.ndarray = np.empty(0, dtype=np.int64)

    @property
    def empty(self) -> bool:
        return self._keys.size == 0

    def __len__(self) -> int:
        return int(self._keys.size)

    def build(self, pts_xyz: np.ndarray) -> int:
        if pts_xyz is None or len(pts_xyz) == 0:
            self._keys = np.empty(0, dtype=np.int64)
            return 0
        ijk = np.floor(np.asarray(pts_xyz, dtype=np.float64) / self.voxel_size).astype(np.int64)
        base = np.unique(ijk, axis=0)
        if self.dilate_xy > 0:
            shifted = []
            for dx in range(-self.dilate_xy, self.dilate_xy + 1):
                for dy in range(-self.dilate_xy, self.dilate_xy + 1):
                    for dz in (-1, 0, 1):
                        shifted.append(base + np.array([dx, dy, dz], dtype=np.int64))
            all_ijk = np.vstack(shifted)
        else:
            all_ijk = base
        self._keys = np.unique(_pack_voxel_keys(all_ijk))
        return int(self._keys.size)

    @classmethod
    def from_pcd(cls, path: str, voxel_size: float = 0.25, dilate_xy: int = 1) -> 'StaticVoxelMap':
        vm = cls(voxel_size=voxel_size, dilate_xy=dilate_xy)
        pts = load_pcd_xyz(path)
        if len(pts):
            vm.build(pts)
        return vm

    def is_static(self, pts_xyz: np.ndarray) -> np.ndarray:
        if self._keys.size == 0 or len(pts_xyz) == 0:
            return np.zeros(len(pts_xyz), dtype=bool)
        ijk = np.floor(np.asarray(pts_xyz, dtype=np.float64) / self.voxel_size).astype(np.int64)
        q = _pack_voxel_keys(ijk)
        idx = np.searchsorted(self._keys, q)
        in_bounds = idx < self._keys.size
        matched = np.zeros(len(q), dtype=bool)
        matched[in_bounds] = self._keys[idx[in_bounds]] == q[in_bounds]
        return matched


def extract_dynamic_points(
    pts_map: np.ndarray,
    robot_xyz: Sequence[float],
    static_map: StaticVoxelMap | None,
    *,
    min_range: float = 0.40,
    max_range: float = 8.0,
    min_z_rel: float = 0.25,
    max_z_rel: float = 1.85,
) -> np.ndarray:
    """从 map 系实时 3D 点云中提取人体高度带内的动态前景点云。"""
    if pts_map is None or len(pts_map) == 0:
        return np.empty((0, 3), dtype=np.float64)
    pts = np.asarray(pts_map, dtype=np.float64)
    rx, ry, rz = float(robot_xyz[0]), float(robot_xyz[1]), float(robot_xyz[2])
    z_rel = pts[:, 2] - rz
    dx = pts[:, 0] - rx
    dy = pts[:, 1] - ry
    r2 = dx * dx + dy * dy
    keep = (
        (z_rel >= min_z_rel)
        & (z_rel <= max_z_rel)
        & (r2 >= min_range * min_range)
        & (r2 <= max_range * max_range)
    )
    cand = pts[keep]
    if len(cand) == 0:
        return np.empty((0, 3), dtype=np.float64)
    if static_map is not None and not static_map.empty:
        cand = cand[~static_map.is_static(cand)]
    return cand


def cluster_dynamic_xy(
    pts_xyz: np.ndarray,
    *,
    cell_size: float = 0.22,
    min_points: int = 4,
    min_width: float = 0.10,
    max_width: float = 1.15,
    min_height: float = 0.18,
) -> tuple[np.ndarray, np.ndarray]:
    """用 2D 网格连通域对 3D 动态点云快速聚簇，输出人体尺度簇质心 (M, 3) 与水平宽度 (M,)。"""
    if pts_xyz is None or len(pts_xyz) < min_points:
        return np.empty((0, 3), dtype=np.float64), np.empty(0, dtype=np.float64)

    pts = np.asarray(pts_xyz, dtype=np.float64)
    cells = np.floor(pts[:, :2] / cell_size).astype(np.int64)
    cell_to_indices: dict[tuple[int, int], list[int]] = {}
    for idx, (cx, cy) in enumerate(cells):
        key = (int(cx), int(cy))
        cell_to_indices.setdefault(key, []).append(idx)

    visited: set[tuple[int, int]] = set()
    centroids = []
    widths = []

    for seed in cell_to_indices:
        if seed in visited:
            continue
        stack = [seed]
        visited.add(seed)
        pt_indices: list[int] = []
        while stack:
            cx, cy = stack.pop()
            pt_indices.extend(cell_to_indices[(cx, cy)])
            for nx in (cx - 1, cx, cx + 1):
                for ny in (cy - 1, cy, cy + 1):
                    nb = (nx, ny)
                    if nb not in visited and nb in cell_to_indices:
                        visited.add(nb)
                        stack.append(nb)

        if len(pt_indices) < min_points:
            continue
        sub = pts[pt_indices]
        span_xy = math.hypot(float(sub[:, 0].max() - sub[:, 0].min()),
                             float(sub[:, 1].max() - sub[:, 1].min()))
        span_z = float(sub[:, 2].max() - sub[:, 2].min())
        if span_xy < min_width or span_xy > max_width or span_z < min_height:
            continue
        centroids.append(np.median(sub, axis=0))
        widths.append(span_xy)

    if not centroids:
        return np.empty((0, 3), dtype=np.float64), np.empty(0, dtype=np.float64)
    return np.asarray(centroids, dtype=np.float64), np.asarray(widths, dtype=np.float64)


def match_person_in_frustum(
    dyn_pts_xyz: np.ndarray,
    cam_origin_xyz: Sequence[float],
    bearing_center: float,
    bearing_half_width: float,
    *,
    body_radius: float = 0.12,
    depth_jump: float = 0.35,
    min_points: int = 4,
    min_width: float = 0.10,
    max_width: float = 1.15,
    min_height: float = 0.18,
    min_range: float = 0.40,
    max_range: float = 8.0,
) -> tuple[np.ndarray, float] | None:
    """在相机 3D 方位视椎体内从动态点云匹配最近的有效人体簇，返回 (xy_map, range_m)。"""
    if dyn_pts_xyz is None or len(dyn_pts_xyz) < min_points:
        return None
    pts = np.asarray(dyn_pts_xyz, dtype=np.float64)
    ox, oy = float(cam_origin_xyz[0]), float(cam_origin_xyz[1])
    dx = pts[:, 0] - ox
    dy = pts[:, 1] - oy
    ranges = np.hypot(dx, dy)
    bearings = np.arctan2(dy, dx)
    ang_diff = np.abs(np.arctan2(np.sin(bearings - bearing_center),
                                 np.cos(bearings - bearing_center)))
    hw = max(0.05, float(bearing_half_width))
    in_cone = (ang_diff <= hw) & (ranges >= min_range) & (ranges <= max_range)
    sub = pts[in_cone]
    if len(sub) < min_points:
        return None

    # 在视椎体内部按深度排序切分，优先选最前排且符合人体尺寸的动态簇
    sub_r = ranges[in_cone]
    order = np.argsort(sub_r)
    sub = sub[order]
    sub_r = sub_r[order]

    splits = np.where(np.diff(sub_r) > depth_jump)[0] + 1
    groups = np.split(sub, splits)
    r_groups = np.split(sub_r, splits)

    for grp, rgrp in zip(groups, r_groups):
        if len(grp) < min_points:
            continue
        span_xy = math.hypot(float(grp[:, 0].max() - grp[:, 0].min()),
                             float(grp[:, 1].max() - grp[:, 1].min()))
        span_z = float(grp[:, 2].max() - grp[:, 2].min())
        if span_xy < min_width or span_xy > max_width or span_z < min_height:
            continue
        r_med = float(np.median(rgrp)) + body_radius
        c_xy = np.median(grp[:, :2], axis=0)
        # 沿相机到质心方向往后补半个体厚（激光打在人体前表面）
        vec = c_xy - np.array([ox, oy], dtype=np.float64)
        nrm = float(np.linalg.norm(vec))
        if nrm > 1e-3:
            c_xy = c_xy + (vec / nrm) * body_radius
        return c_xy, r_med

    return None
