import base64
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import shutil
import threading
from typing import Any
import uuid
import yaml
import zlib

import numpy as np

from robot_remote.protocol import CommandError, ErrCode, validate_identifier

MAX_GRID_CELLS = 16_000_000
MAX_POINTS = 500
MAX_ROUTES = 100


@dataclass(frozen=True)
class SliceConfig:
    ground_z: float = 0.0
    z_min: float = 0.18
    z_max: float = 1.40
    resolution: float = 0.05
    padding_cells: int = 4


def encode_grid_zlib_b64(cells_int8: np.ndarray) -> str:
    arr = np.asarray(cells_int8, dtype=np.int8)
    raw = arr.view(np.uint8).tobytes()
    compressed = zlib.compress(raw, level=6)
    return base64.b64encode(compressed).decode('ascii')


def decode_grid_zlib_b64(data_b64: str, width: int, height: int) -> np.ndarray:
    raw = zlib.decompress(base64.b64decode(data_b64))
    expected = int(width) * int(height)
    if len(raw) != expected:
        raise ValueError(f'grid byte length mismatch: {len(raw)} != {expected}')
    return np.frombuffer(raw, dtype=np.uint8).view(np.int8).reshape((int(height), int(width))).copy()


def read_pcd_xyz(path: Path | str) -> np.ndarray:
    pcd_path = Path(path)
    if not pcd_path.is_file():
        raise CommandError(ErrCode.SAVE_FAILED, f'找不到点云文件: {pcd_path}')

    raw = pcd_path.read_bytes()
    fields: list[str] = []
    sizes: list[int] = []
    types: list[str] = []
    counts: list[int] = []
    points_count = 0
    data_mode = ''
    offset = 0

    while offset < len(raw):
        nl = raw.find(b'\n', offset)
        if nl < 0:
            line_bytes = raw[offset:]
            offset = len(raw)
        else:
            line_bytes = raw[offset:nl]
            offset = nl + 1
        line = line_bytes.decode('ascii', errors='replace').strip()
        if not line or line.startswith('#'):
            continue
        parts = line.split()
        key = parts[0]
        if key == 'FIELDS':
            fields = parts[1:]
        elif key == 'SIZE':
            sizes = [int(v) for v in parts[1:]]
        elif key == 'TYPE':
            types = parts[1:]
        elif key == 'COUNT':
            counts = [int(v) for v in parts[1:]]
        elif key == 'POINTS':
            points_count = int(parts[1])
        elif key == 'DATA':
            data_mode = parts[1].lower()
            break

    if not counts:
        counts = [1] * len(fields)
    if (
        not fields
        or len(sizes) != len(fields)
        or len(types) != len(fields)
        or len(counts) != len(fields)
    ):
        raise CommandError(ErrCode.SAVE_FAILED, f'PCD 头格式错误: {pcd_path}')

    if 'x' not in fields or 'y' not in fields or 'z' not in fields:
        raise CommandError(ErrCode.SAVE_FAILED, f'PCD 缺少 x/y/z 字段: {pcd_path}')

    ix, iy, iz = fields.index('x'), fields.index('y'), fields.index('z')
    for idx in (ix, iy, iz):
        if types[idx] != 'F' or sizes[idx] not in (4, 8):
            raise CommandError(ErrCode.SAVE_FAILED, 'PCD x/y/z 必须是浮点类型')

    body = raw[offset:]
    if points_count == 0:
        return np.zeros((0, 3), dtype=np.float32)

    if data_mode == 'ascii':
        col_offsets: list[int] = []
        col = 0
        for cnt in counts:
            col_offsets.append(col)
            col += cnt
        rows: list[tuple[float, float, float]] = []
        for text_line in body.decode('ascii', errors='replace').splitlines():
            if len(rows) >= points_count:
                break
            vals = text_line.split()
            if len(vals) < col:
                continue
            pt = (
                float(vals[col_offsets[ix]]),
                float(vals[col_offsets[iy]]),
                float(vals[col_offsets[iz]]),
            )
            if all(math.isfinite(v) for v in pt):
                rows.append(pt)
        return np.asarray(rows, dtype=np.float32).reshape((-1, 3))

    if data_mode == 'binary':
        byte_offsets: list[int] = []
        stride = 0
        for sz, cnt in zip(sizes, counts):
            byte_offsets.append(stride)
            stride += sz * cnt
        needed = stride * points_count
        if len(body) < needed:
            raise CommandError(ErrCode.SAVE_FAILED, 'PCD 二进制数据长度不足')
        buf = memoryview(body)[:needed]
        dtype_fields = []
        for name, idx in (('x', ix), ('y', iy), ('z', iz)):
            fmt = '<f4' if sizes[idx] == 4 else '<f8'
            dtype_fields.append((name, fmt, byte_offsets[idx]))
        structured_dtype = np.dtype({
            'names': [d[0] for d in dtype_fields],
            'formats': [d[1] for d in dtype_fields],
            'offsets': [d[2] for d in dtype_fields],
            'itemsize': stride,
        })
        parsed = np.frombuffer(buf, dtype=structured_dtype, count=points_count)
        xyz = np.column_stack((parsed['x'], parsed['y'], parsed['z'])).astype(np.float32)
        finite_mask = np.isfinite(xyz).all(axis=1)
        return xyz[finite_mask]

    raise CommandError(ErrCode.SAVE_FAILED, f'不支持的 PCD DATA 模式: {data_mode}')


def read_keyframes_xyz(path: Path | str) -> np.ndarray:
    kf_path = Path(path)
    if not kf_path.is_file():
        return np.zeros((0, 3), dtype=np.float64)
    rows: list[tuple[float, float, float]] = []
    for raw_line in kf_path.read_text(encoding='utf-8', errors='replace').splitlines():
        line = raw_line.strip()
        if not line or line.startswith('#'):
            continue
        parts = line.split()
        # 标准 keyframes.txt 格式: id time session x y z qx qy qz qw num_points
        if len(parts) < 10:
            continue
        try:
            x, y, z = float(parts[3]), float(parts[4]), float(parts[5])
        except ValueError:
            continue
        if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
            rows.append((x, y, z))
    if not rows:
        return np.zeros((0, 3), dtype=np.float64)
    return np.asarray(rows, dtype=np.float64).reshape((-1, 3))


def _estimate_local_ground_z(pts_xy: np.ndarray, keyframes_xyz: np.ndarray) -> np.ndarray:
    kf_xy = keyframes_xyz[:, :2]
    kf_z = keyframes_xyz[:, 2]
    n = len(pts_xy)
    out = np.empty(n, dtype=np.float64)
    chunk = 8192
    for start in range(0, n, chunk):
        end = min(n, start + chunk)
        sub = pts_xy[start:end].astype(np.float64)
        dx = sub[:, 0:1] - kf_xy[None, :, 0]
        dy = sub[:, 1:2] - kf_xy[None, :, 1]
        nearest = np.argmin(dx * dx + dy * dy, axis=1)
        out[start:end] = kf_z[nearest]
    return out


def project_points_to_grid(
    xyz: np.ndarray,
    cfg: SliceConfig,
    keyframes_xyz: np.ndarray | None = None,
) -> tuple[np.ndarray, float, float]:
    if xyz.size == 0:
        raise CommandError(ErrCode.SAVE_FAILED, '点云为空，无法生成 2D 栅格地图')

    if keyframes_xyz is not None and len(keyframes_xyz) > 0:
        ref_z = _estimate_local_ground_z(xyz[:, :2], keyframes_xyz)
        z_rel = xyz[:, 2].astype(np.float64) - ref_z
        sliced = xyz[(z_rel >= cfg.z_min) & (z_rel <= cfg.z_max)]
    else:
        z_low = cfg.ground_z + cfg.z_min
        z_high = cfg.ground_z + cfg.z_max
        sliced = xyz[(xyz[:, 2] >= z_low) & (xyz[:, 2] <= z_high)]

    if len(sliced) == 0:
        # 若切片区间内无障碍点，按整幅点云外接框生成无障碍三值地图
        bounds_pts = xyz
    else:
        bounds_pts = sliced

    res = float(cfg.resolution)
    pad = int(cfg.padding_cells)
    min_gx = math.floor(float(bounds_pts[:, 0].min()) / res) - pad
    max_gx = math.floor(float(bounds_pts[:, 0].max()) / res) + pad
    min_gy = math.floor(float(bounds_pts[:, 1].min()) / res) - pad
    max_gy = math.floor(float(bounds_pts[:, 1].max()) / res) + pad

    width = max(1, max_gx - min_gx + 1)
    height = max(1, max_gy - min_gy + 1)
    if width * height > MAX_GRID_CELLS:
        raise CommandError(ErrCode.SAVE_FAILED, f'2D 栅格尺寸过大 ({width}x{height})')

    origin_x = min_gx * res
    origin_y = min_gy * res
    cells = np.full((height, width), -1, dtype=np.int8)
    if len(sliced) > 0:
        sx = sliced[:, 0].astype(np.float64)
        sy = sliced[:, 1].astype(np.float64)
        cols = np.floor((sx - origin_x) / res + 1e-9).astype(np.int64)
        rows = np.floor((sy - origin_y) / res + 1e-9).astype(np.int64)
        valid = (cols >= 0) & (cols < width) & (rows >= 0) & (rows < height)
        cells[rows[valid], cols[valid]] = 100
    return cells, origin_x, origin_y


def write_pgm_and_yaml(
    directory: Path,
    cells_int8: np.ndarray,
    resolution: float,
    origin_x: float,
    origin_y: float,
    origin_yaw: float = 0.0,
) -> None:
    directory.mkdir(parents=True, exist_ok=True)
    height, width = cells_int8.shape
    image = np.where(cells_int8 == 100, 0, np.where(cells_int8 == 0, 254, 205)).astype(np.uint8)
    pgm_path = directory / 'map.pgm'
    header = f'P5\n{width} {height}\n255\n'.encode('ascii')
    pgm_path.write_bytes(header + np.flipud(image).tobytes())

    yaml_path = directory / 'map.yaml'
    meta = {
        'image': 'map.pgm',
        'mode': 'trinary',
        'resolution': float(resolution),
        'origin': [float(origin_x), float(origin_y), float(origin_yaw)],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.196,
    }
    yaml_path.write_text(yaml.safe_dump(meta, sort_keys=False), encoding='utf-8')


def read_pgm_and_yaml(directory: Path) -> dict[str, Any]:
    yaml_path = directory / 'map.yaml'
    if not yaml_path.is_file():
        raise CommandError(ErrCode.NOT_FOUND, f'缺少 map.yaml: {directory.name}')
    meta = yaml.safe_load(yaml_path.read_text(encoding='utf-8')) or {}
    pgm_path = directory / str(meta.get('image', 'map.pgm'))
    if not pgm_path.is_file():
        raise CommandError(ErrCode.NOT_FOUND, f'缺少栅格图文件: {pgm_path.name}')

    raw = pgm_path.read_bytes()
    idx = 0
    tokens: list[str] = []
    while len(tokens) < 4 and idx < len(raw):
        while idx < len(raw) and chr(raw[idx]).isspace():
            idx += 1
        if idx < len(raw) and raw[idx:idx + 1] == b'#':
            nl = raw.find(b'\n', idx)
            idx = len(raw) if nl < 0 else nl + 1
            continue
        start = idx
        while idx < len(raw) and not chr(raw[idx]).isspace():
            idx += 1
        if start < idx:
            tokens.append(raw[start:idx].decode('ascii'))

    if len(tokens) < 4 or tokens[0] != 'P5':
        raise CommandError(ErrCode.INTERNAL_ERROR, f'不支持的 PGM 格式: {pgm_path}')

    width, height = int(tokens[1]), int(tokens[2])
    # Skip exact single whitespace after maxval
    idx += 1
    pixel_bytes = raw[idx:idx + width * height]
    if len(pixel_bytes) != width * height:
        raise CommandError(ErrCode.INTERNAL_ERROR, f'PGM 像素长度不匹配: {pgm_path}')

    img = np.frombuffer(pixel_bytes, dtype=np.uint8).reshape((height, width))
    unflipped = np.flipud(img)
    # Standard Nav2 trinary thresholds
    cells = np.where(unflipped <= 90, 100, np.where(unflipped >= 230, 0, -1)).astype(np.int8)
    origin_list = meta.get('origin') or [0.0, 0.0, 0.0]
    return {
        'width': width,
        'height': height,
        'resolution': float(meta.get('resolution', 0.05)),
        'origin': {
            'x': float(origin_list[0]),
            'y': float(origin_list[1]),
            'yaw': float(origin_list[2]) if len(origin_list) > 2 else 0.0,
        },
        'cells_int8': cells,
    }


def _new_id(prefix: str) -> str:
    return f'{prefix}_{uuid.uuid4().hex[:8]}'


def _auto_point_name(existing: list[dict[str, Any]]) -> str:
    used = {p['name'] for p in existing}
    for idx in range(1, MAX_POINTS + 2):
        candidate = f'点{idx}'
        if candidate not in used:
            return candidate
    return _new_id('pt')


def _sync_home_flags(points: list[dict[str, Any]], home_point_id: str | None) -> list[dict[str, Any]]:
    for pt in points:
        pt['is_home'] = (pt['id'] == home_point_id)
    return points


class MapStore:
    def __init__(self, maps_root: str | Path, slice_cfg: SliceConfig | None = None):
        self.maps_root = Path(os.path.expanduser(str(maps_root))).resolve()
        self.maps_root.mkdir(parents=True, exist_ok=True)
        self.slice_cfg = slice_cfg or SliceConfig()
        self._lock = threading.RLock()
        self._draft_points: list[dict[str, Any]] = []
        self._draft_home_id: str | None = None

    @property
    def staging_dir(self) -> Path:
        return self.maps_root / '_staging'

    def reset_staging(self) -> Path:
        with self._lock:
            if self.staging_dir.exists():
                shutil.rmtree(self.staging_dir)
            self.staging_dir.mkdir(parents=True, exist_ok=True)
            return self.staging_dir

    # ── 草稿点（建图期内存缓冲）────────────────────────────────────────────

    def clear_draft(self) -> None:
        with self._lock:
            self._draft_points.clear()
            self._draft_home_id = None

    def list_draft(self) -> tuple[list[dict[str, Any]], str | None]:
        with self._lock:
            copied = [dict(p) for p in self._draft_points]
            return _sync_home_flags(copied, self._draft_home_id), self._draft_home_id

    def record_draft_point(
        self,
        name: str,
        x: float,
        y: float,
        yaw: float,
        note: str = '',
        is_home: bool = False,
    ) -> dict[str, Any]:
        with self._lock:
            if len(self._draft_points) >= MAX_POINTS:
                raise CommandError(ErrCode.BAD_REQUEST, '点位数量已达上限')
            cleaned = (name or '').strip() or _auto_point_name(self._draft_points)
            if any(p['name'] == cleaned for p in self._draft_points):
                raise CommandError(ErrCode.BAD_REQUEST, f'点位名称重复: {cleaned}')
            pt = {
                'id': _new_id('pt'),
                'name': cleaned,
                'x': round(float(x), 4),
                'y': round(float(y), 4),
                'yaw': round(float(yaw), 4),
                'note': str(note or ''),
                'is_home': bool(is_home),
            }
            self._draft_points.append(pt)
            if is_home:
                self._draft_home_id = pt['id']
            _sync_home_flags(self._draft_points, self._draft_home_id)
            return dict(pt)

    def delete_draft_point(self, point_id: str) -> None:
        with self._lock:
            before = len(self._draft_points)
            self._draft_points = [p for p in self._draft_points if p['id'] != point_id]
            if len(self._draft_points) == before:
                raise CommandError(ErrCode.NOT_FOUND, f'草稿点不存在: {point_id}')
            if self._draft_home_id == point_id:
                self._draft_home_id = None
            _sync_home_flags(self._draft_points, self._draft_home_id)

    def set_draft_home(
        self,
        point_id: str | None = None,
        pose: tuple[float, float, float] | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            if point_id:
                for pt in self._draft_points:
                    if pt['id'] == point_id:
                        self._draft_home_id = point_id
                        _sync_home_flags(self._draft_points, self._draft_home_id)
                        return dict(pt)
                raise CommandError(ErrCode.NOT_FOUND, f'草稿点不存在: {point_id}')
            if pose is None:
                raise CommandError(ErrCode.BAD_REQUEST, '需提供 point_id 或当前位姿')
            for pt in self._draft_points:
                if pt['name'] == '返航点':
                    pt['x'], pt['y'], pt['yaw'] = (
                        round(float(pose[0]), 4),
                        round(float(pose[1]), 4),
                        round(float(pose[2]), 4),
                    )
                    self._draft_home_id = pt['id']
                    _sync_home_flags(self._draft_points, self._draft_home_id)
                    return dict(pt)
            return self.record_draft_point('返航点', pose[0], pose[1], pose[2], is_home=True)

    # ── 正式地图包与 points.json 管理 ───────────────────────────────────────

    def _map_dir(self, map_name: str) -> Path:
        valid = validate_identifier(map_name, 'map_name')
        return self.maps_root / valid

    def _load_points_doc(self, map_dir: Path) -> dict[str, Any]:
        pfile = map_dir / 'points.json'
        if not pfile.is_file():
            return {'points': [], 'home_point_id': None, 'routes': []}
        doc = json.loads(pfile.read_text(encoding='utf-8'))
        pts = list(doc.get('points') or [])
        home_id = doc.get('home_point_id')
        if home_id and not any(p['id'] == home_id for p in pts):
            home_id = None
        _sync_home_flags(pts, home_id)
        return {
            'points': pts,
            'home_point_id': home_id,
            'routes': list(doc.get('routes') or []),
        }

    def _save_points_doc(self, map_dir: Path, doc: dict[str, Any]) -> None:
        pts = doc.get('points') or []
        home_id = doc.get('home_point_id')
        if home_id and not any(p['id'] == home_id for p in pts):
            home_id = None
        doc['home_point_id'] = home_id
        _sync_home_flags(pts, home_id)
        tmp = map_dir / '.points.json.tmp'
        target = map_dir / 'points.json'
        tmp.write_text(json.dumps(doc, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        os.replace(tmp, target)

    def finalize_staging_map(self, map_name: str) -> dict[str, Any]:
        valid_name = validate_identifier(map_name, 'map_name')
        with self._lock:
            staging = self.staging_dir
            for req_file in ('keyframes.txt', 'clouds.bin', 'map.pcd'):
                if not (staging / req_file).is_file():
                    raise CommandError(ErrCode.SAVE_FAILED, f'3D 地图包缺少 {req_file}')

            xyz = read_pcd_xyz(staging / 'map.pcd')
            kf_xyz = read_keyframes_xyz(staging / 'keyframes.txt')
            cells, ox, oy = project_points_to_grid(xyz, self.slice_cfg, keyframes_xyz=kf_xyz)
            write_pgm_and_yaml(staging, cells, self.slice_cfg.resolution, ox, oy, 0.0)
            (staging / '.slope_aware_v1').write_text('1\n', encoding='utf-8')

            draft_pts, draft_home = self.list_draft()
            doc = {
                'points': draft_pts,
                'home_point_id': draft_home,
                'routes': [],
            }
            self._save_points_doc(staging, doc)

            dest = self.maps_root / valid_name
            backup = self.maps_root / f'.backup_{valid_name}_{uuid.uuid4().hex[:6]}'
            if dest.exists():
                os.replace(dest, backup)
            try:
                os.replace(staging, dest)
            except Exception:
                if backup.exists() and not dest.exists():
                    os.replace(backup, dest)
                raise
            finally:
                if backup.exists():
                    shutil.rmtree(backup, ignore_errors=True)

            self.clear_draft()
            return {
                'map_name': valid_name,
                'point_count': len(draft_pts),
                'route_count': 0,
                'has_home': draft_home is not None,
            }

    def list_maps(self) -> list[dict[str, Any]]:
        with self._lock:
            out: list[dict[str, Any]] = []
            for entry in sorted(self.maps_root.iterdir(), key=lambda p: p.name):
                if not entry.is_dir() or entry.name.startswith(('_', '.')):
                    continue
                if not (entry / 'map.yaml').is_file():
                    continue
                doc = self._load_points_doc(entry)
                out.append({
                    'map_name': entry.name,
                    'point_count': len(doc['points']),
                    'route_count': len(doc['routes']),
                    'has_home': doc['home_point_id'] is not None,
                    'has_3d_package': (entry / 'keyframes.txt').is_file(),
                })
            return out

    def require_valid_nav_map(self, map_name: str) -> Path:
        with self._lock:
            mdir = self._map_dir(map_name)
            if not mdir.is_dir():
                raise CommandError(ErrCode.NOT_FOUND, f'地图不存在: {map_name}')
            for req_file in ('map.yaml', 'map.pgm', 'keyframes.txt', 'clouds.bin', 'map.pcd'):
                if not (mdir / req_file).is_file():
                    raise CommandError(ErrCode.NOT_FOUND, f'地图 {map_name} 缺少必要文件: {req_file}')
            marker = mdir / '.slope_aware_v1'
            if not marker.is_file():
                kf_xyz = read_keyframes_xyz(mdir / 'keyframes.txt')
                if len(kf_xyz) > 0:
                    xyz = read_pcd_xyz(mdir / 'map.pcd')
                    if xyz.size > 0:
                        meta = yaml.safe_load((mdir / 'map.yaml').read_text(encoding='utf-8')) or {}
                        res = float(meta.get('resolution', self.slice_cfg.resolution))
                        upgrade_cfg = SliceConfig(
                            ground_z=self.slice_cfg.ground_z,
                            z_min=max(self.slice_cfg.z_min, 0.18),
                            z_max=min(self.slice_cfg.z_max, 1.40),
                            resolution=res,
                            padding_cells=self.slice_cfg.padding_cells,
                        )
                        cells, ox, oy = project_points_to_grid(
                            xyz, upgrade_cfg, keyframes_xyz=kf_xyz
                        )
                        write_pgm_and_yaml(mdir, cells, res, ox, oy, 0.0)
                marker.write_text('1\n', encoding='utf-8')
            return mdir

    def estimate_map_z(self, map_name: str | None, x: float, y: float) -> float:
        """结合 keyframes.txt 估计地图 (x, y) 处的局部地面/车体高度 z，避免跨度大地图 z 漂移导致初值悬空。"""
        if not map_name:
            return float(self.slice_cfg.ground_z)
        with self._lock:
            try:
                mdir = self._map_dir(map_name)
            except CommandError:
                return float(self.slice_cfg.ground_z)
            kf_xyz = read_keyframes_xyz(mdir / 'keyframes.txt')
            if len(kf_xyz) == 0:
                return float(self.slice_cfg.ground_z)
            dx = kf_xyz[:, 0] - float(x)
            dy = kf_xyz[:, 1] - float(y)
            idx = int(np.argmin(dx * dx + dy * dy))
            return float(kf_xyz[idx, 2])

    def get_map_bundle(self, map_name: str) -> dict[str, Any]:
        with self._lock:
            mdir = self._map_dir(map_name)
            if not mdir.is_dir():
                raise CommandError(ErrCode.NOT_FOUND, f'地图不存在: {map_name}')
            grid_info = read_pgm_and_yaml(mdir)
            doc = self._load_points_doc(mdir)
            return {
                'map_name': mdir.name,
                'width': grid_info['width'],
                'height': grid_info['height'],
                'resolution': grid_info['resolution'],
                'origin': grid_info['origin'],
                'encoding': 'zlib_u8_b64',
                'data_b64': encode_grid_zlib_b64(grid_info['cells_int8']),
                'points': doc['points'],
                'home_point_id': doc['home_point_id'],
                'routes': doc['routes'],
            }

    def delete_map(self, map_name: str) -> None:
        with self._lock:
            mdir = self._map_dir(map_name)
            if not mdir.is_dir():
                raise CommandError(ErrCode.NOT_FOUND, f'地图不存在: {map_name}')
            shutil.rmtree(mdir)

    def record_map_point(
        self,
        map_name: str,
        name: str,
        x: float,
        y: float,
        yaw: float,
        note: str = '',
        is_home: bool = False,
    ) -> dict[str, Any]:
        with self._lock:
            mdir = self._map_dir(map_name)
            if not mdir.is_dir():
                raise CommandError(ErrCode.NOT_FOUND, f'地图不存在: {map_name}')
            doc = self._load_points_doc(mdir)
            pts = doc['points']
            if len(pts) >= MAX_POINTS:
                raise CommandError(ErrCode.BAD_REQUEST, '点位数量已达上限')
            cleaned = (name or '').strip() or _auto_point_name(pts)
            if any(p['name'] == cleaned for p in pts):
                raise CommandError(ErrCode.BAD_REQUEST, f'点位名称重复: {cleaned}')
            pt = {
                'id': _new_id('pt'),
                'name': cleaned,
                'x': round(float(x), 4),
                'y': round(float(y), 4),
                'yaw': round(float(yaw), 4),
                'note': str(note or ''),
                'is_home': bool(is_home),
            }
            pts.append(pt)
            if is_home:
                doc['home_point_id'] = pt['id']
            self._save_points_doc(mdir, doc)
            return dict(pt)

    def delete_map_point(self, map_name: str, point_id: str) -> None:
        with self._lock:
            mdir = self._map_dir(map_name)
            if not mdir.is_dir():
                raise CommandError(ErrCode.NOT_FOUND, f'地图不存在: {map_name}')
            doc = self._load_points_doc(mdir)
            before = len(doc['points'])
            doc['points'] = [p for p in doc['points'] if p['id'] != point_id]
            if len(doc['points']) == before:
                raise CommandError(ErrCode.NOT_FOUND, f'点位不存在: {point_id}')
            if doc['home_point_id'] == point_id:
                doc['home_point_id'] = None
            for route in doc['routes']:
                route['point_ids'] = [pid for pid in route.get('point_ids', []) if pid != point_id]
            self._save_points_doc(mdir, doc)

    def set_map_home(
        self,
        map_name: str,
        point_id: str | None = None,
        pose: tuple[float, float, float] | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            mdir = self._map_dir(map_name)
            if not mdir.is_dir():
                raise CommandError(ErrCode.NOT_FOUND, f'地图不存在: {map_name}')
            doc = self._load_points_doc(mdir)
            if point_id:
                for pt in doc['points']:
                    if pt['id'] == point_id:
                        doc['home_point_id'] = point_id
                        self._save_points_doc(mdir, doc)
                        return dict(pt)
                raise CommandError(ErrCode.NOT_FOUND, f'点位不存在: {point_id}')
            if pose is None:
                raise CommandError(ErrCode.BAD_REQUEST, '需提供 point_id 或当前位姿')
            for pt in doc['points']:
                if pt['name'] == '返航点':
                    pt['x'], pt['y'], pt['yaw'] = (
                        round(float(pose[0]), 4),
                        round(float(pose[1]), 4),
                        round(float(pose[2]), 4),
                    )
                    doc['home_point_id'] = pt['id']
                    self._save_points_doc(mdir, doc)
                    return dict(pt)
            return self.record_map_point(map_name, '返航点', pose[0], pose[1], pose[2], is_home=True)

    def get_point(self, map_name: str, key: str) -> dict[str, Any]:
        with self._lock:
            mdir = self._map_dir(map_name)
            if not mdir.is_dir():
                raise CommandError(ErrCode.NOT_FOUND, f'地图不存在: {map_name}')
            doc = self._load_points_doc(mdir)
            for pt in doc['points']:
                if pt['id'] == key or pt['name'] == key:
                    return dict(pt)
            raise CommandError(ErrCode.NOT_FOUND, f'点位不存在: {key}')

    def get_home_point(self, map_name: str) -> dict[str, Any]:
        with self._lock:
            mdir = self._map_dir(map_name)
            if not mdir.is_dir():
                raise CommandError(ErrCode.NOT_FOUND, f'地图不存在: {map_name}')
            doc = self._load_points_doc(mdir)
            hid = doc.get('home_point_id')
            if not hid:
                raise CommandError(ErrCode.HOME_NOT_SET, f'地图 {map_name} 未设置返航点')
            for pt in doc['points']:
                if pt['id'] == hid:
                    return dict(pt)
            raise CommandError(ErrCode.HOME_NOT_SET, f'地图 {map_name} 未设置返航点')

    def save_route(
        self,
        map_name: str,
        name: str,
        point_ids: list[str],
        loop: bool = True,
        route_id: str | None = None,
    ) -> dict[str, Any]:
        with self._lock:
            mdir = self._map_dir(map_name)
            if not mdir.is_dir():
                raise CommandError(ErrCode.NOT_FOUND, f'地图不存在: {map_name}')
            cleaned = (name or '').strip()
            if not cleaned:
                raise CommandError(ErrCode.BAD_REQUEST, '路线名称不能为空')
            if not isinstance(point_ids, list) or not point_ids:
                raise CommandError(ErrCode.BAD_REQUEST, '巡逻路线至少包含 1 个点位')

            doc = self._load_points_doc(mdir)
            by_key = {p['id']: p['id'] for p in doc['points']}
            for p in doc['points']:
                by_key.setdefault(p['name'], p['id'])

            resolved_ids: list[str] = []
            for key in point_ids:
                if not isinstance(key, str) or key not in by_key:
                    raise CommandError(ErrCode.NOT_FOUND, f'路线引用的点位不存在: {key!r}')
                resolved_ids.append(by_key[key])

            if route_id:
                for rt in doc['routes']:
                    if rt['id'] == route_id:
                        rt['name'] = cleaned
                        rt['point_ids'] = resolved_ids
                        rt['loop'] = bool(loop)
                        self._save_points_doc(mdir, doc)
                        return dict(rt)
                raise CommandError(ErrCode.NOT_FOUND, f'路线不存在: {route_id}')

            if len(doc['routes']) >= MAX_ROUTES:
                raise CommandError(ErrCode.BAD_REQUEST, '路线数量已达上限')
            rt = {
                'id': _new_id('rt'),
                'name': cleaned,
                'point_ids': resolved_ids,
                'loop': bool(loop),
            }
            doc['routes'].append(rt)
            self._save_points_doc(mdir, doc)
            return dict(rt)

    def delete_route(self, map_name: str, route_id: str) -> None:
        with self._lock:
            mdir = self._map_dir(map_name)
            if not mdir.is_dir():
                raise CommandError(ErrCode.NOT_FOUND, f'地图不存在: {map_name}')
            doc = self._load_points_doc(mdir)
            before = len(doc['routes'])
            doc['routes'] = [r for r in doc['routes'] if r['id'] != route_id and r['name'] != route_id]
            if len(doc['routes']) == before:
                raise CommandError(ErrCode.NOT_FOUND, f'路线不存在: {route_id}')
            self._save_points_doc(mdir, doc)

    def resolve_patrol_points(
        self,
        map_name: str,
        route_id: str | None = None,
        point_ids: list[str] | None = None,
        loop: bool | None = None,
    ) -> tuple[list[dict[str, Any]], bool, str | None]:
        with self._lock:
            mdir = self._map_dir(map_name)
            if not mdir.is_dir():
                raise CommandError(ErrCode.NOT_FOUND, f'地图不存在: {map_name}')
            doc = self._load_points_doc(mdir)
            by_id = {p['id']: dict(p) for p in doc['points']}
            by_name = {p['name']: dict(p) for p in doc['points']}

            if route_id:
                matched = next(
                    (r for r in doc['routes'] if r['id'] == route_id or r['name'] == route_id),
                    None,
                )
                if matched is None:
                    raise CommandError(ErrCode.NOT_FOUND, f'路线不存在: {route_id}')
                pts = [by_id[pid] for pid in matched['point_ids'] if pid in by_id]
                if not pts:
                    raise CommandError(ErrCode.BAD_REQUEST, f"路线 {matched['name']} 中没有有效点位")
                final_loop = bool(matched['loop']) if loop is None else bool(loop)
                return pts, final_loop, matched['id']

            if not point_ids or not isinstance(point_ids, list):
                raise CommandError(ErrCode.BAD_REQUEST, '巡逻需要指定 route_id 或非空 point_ids')
            pts = []
            for key in point_ids:
                pt = by_id.get(key) or by_name.get(key)
                if pt is None:
                    raise CommandError(ErrCode.NOT_FOUND, f'点位不存在: {key}')
                pts.append(dict(pt))
            return pts, (True if loop is None else bool(loop)), None
