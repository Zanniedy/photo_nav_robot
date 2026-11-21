import struct
import numpy as np
import pytest

from robot_remote.map_store import (
    MapStore,
    SliceConfig,
    decode_grid_zlib_b64,
    encode_grid_zlib_b64,
    read_pcd_xyz,
)
from robot_remote.protocol import CommandError, ErrCode


def _write_binary_pcd(path, pts):
    data = b''.join(struct.pack('<fff', *p) for p in pts)
    header = (
        'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
        f'WIDTH {len(pts)}\nHEIGHT 1\nPOINTS {len(pts)}\nDATA binary\n'
    ).encode('ascii')
    path.write_bytes(header + data)


def _write_ascii_pcd(path, pts):
    lines = [
        '# .PCD v0.7',
        'VERSION 0.7',
        'FIELDS x y z intensity',
        'SIZE 4 4 4 4',
        'TYPE F F F F',
        'COUNT 1 1 1 1',
        f'WIDTH {len(pts)}',
        'HEIGHT 1',
        f'POINTS {len(pts)}',
        'DATA ascii',
    ]
    for x, y, z in pts:
        lines.append(f'{x} {y} {z} 1.0')
    path.write_text('\n'.join(lines) + '\n', encoding='utf-8')


def test_zlib_grid_codec_round_trip():
    grid = np.array([[-1, 0, 100], [100, -1, 0]], dtype=np.int8)
    encoded = encode_grid_zlib_b64(grid)
    restored = decode_grid_zlib_b64(encoded, width=3, height=2)
    assert np.array_equal(grid, restored)


def test_read_ascii_and_binary_pcd(tmp_path):
    p_bin = tmp_path / 'bin.pcd'
    p_asc = tmp_path / 'asc.pcd'
    pts = [(1.0, -2.0, 0.5), (3.5, 4.0, 1.2)]
    _write_binary_pcd(p_bin, pts)
    _write_ascii_pcd(p_asc, pts)
    assert np.allclose(read_pcd_xyz(p_bin), pts)
    assert np.allclose(read_pcd_xyz(p_asc), pts)


def test_finalize_staging_map_projects_pcd_and_merges_draft_points(tmp_path):
    store = MapStore(tmp_path, SliceConfig(ground_z=0.0, z_min=0.1, z_max=1.5, resolution=0.1))
    staging = store.reset_staging()
    (staging / 'keyframes.txt').write_text('0 0 0 0 0 0 0 1\n', encoding='utf-8')
    (staging / 'clouds.bin').write_bytes(b'\x00\x01')
    _write_binary_pcd(staging / 'map.pcd', [
        (0.0, 0.0, 0.5),
        (1.0, 0.5, 0.8),
        (0.5, 0.5, 0.02),  # ground point below z_min -> filtered out
    ])

    p1 = store.record_draft_point('', 0.2, 0.3, 0.0)
    assert p1['name'] == '点1'
    home = store.record_draft_point('充电桩', 0.0, 0.0, 1.57, is_home=True)
    assert home['is_home'] is True

    summary = store.finalize_staging_map('floor1')
    assert summary['map_name'] == 'floor1'
    assert summary['point_count'] == 2
    assert summary['has_home'] is True

    bundle = store.get_map_bundle('floor1')
    assert bundle['encoding'] == 'zlib_u8_b64'
    cells = decode_grid_zlib_b64(bundle['data_b64'], bundle['width'], bundle['height'])
    assert int((cells == 100).sum()) == 2
    assert bundle['home_point_id'] == home['id']

    maps = store.list_maps()
    assert len(maps) == 1 and maps[0]['map_name'] == 'floor1' and maps[0]['has_home'] is True


def test_routes_home_switching_and_delete_cascade(tmp_path):
    store = MapStore(tmp_path)
    staging = store.reset_staging()
    (staging / 'keyframes.txt').write_text('0\n', encoding='utf-8')
    (staging / 'clouds.bin').write_bytes(b'x')
    _write_binary_pcd(staging / 'map.pcd', [(0.0, 0.0, 0.5)])
    a = store.record_draft_point('A', 1.0, 0.0, 0.0, is_home=True)
    b = store.record_draft_point('B', 2.0, 0.0, 0.0)
    store.finalize_staging_map('m1')

    # Switch home to B
    updated_home = store.set_map_home('m1', point_id=b['id'])
    assert updated_home['id'] == b['id'] and updated_home['is_home'] is True
    assert store.get_point('m1', a['id'])['is_home'] is False

    rt = store.save_route('m1', '日巡', [a['id'], b['id']], loop=True)
    pts, loop, rid = store.resolve_patrol_points('m1', route_id=rt['id'])
    assert [p['name'] for p in pts] == ['A', 'B'] and loop is True and rid == rt['id']

    store.delete_map_point('m1', b['id'])
    bundle = store.get_map_bundle('m1')
    assert bundle['home_point_id'] is None
    assert bundle['routes'][0]['point_ids'] == [a['id']]
    with pytest.raises(CommandError) as exc:
        store.get_home_point('m1')
    assert exc.value.code == ErrCode.HOME_NOT_SET

    store.delete_route('m1', rt['id'])
    assert store.get_map_bundle('m1')['routes'] == []
    store.delete_map('m1')
    assert store.list_maps() == []


def test_slope_aware_projection_filters_drifted_ceiling_and_upgrades_existing_map(tmp_path):
    store = MapStore(tmp_path, SliceConfig(ground_z=0.0, z_min=0.18, z_max=1.40, resolution=0.10))
    staging = store.reset_staging()
    # Keyframe 0 at origin (z=0.0), Keyframe 1 at (-8.5, -18.3, z=-1.55) simulating 20m LIO z-drift
    kf_text = (
        '# id time session x y z qx qy qz qw num_points\n'
        '0 100.0 0 0.0 0.0 0.0 0 0 0 1 100\n'
        '1 120.0 0 -8.50 -18.30 -1.55 0 0 0 1 100\n'
    )
    (staging / 'keyframes.txt').write_text(kf_text, encoding='utf-8')
    (staging / 'clouds.bin').write_bytes(b'\x00\x01')
    _write_binary_pcd(staging / 'map.pcd', [
        (0.0, 0.0, 0.60),          # real obstacle near KF0 (z_rel = +0.60) -> occupied (100)
        (-8.50, -18.30, -1.52),    # floor at KF1 (z_rel = +0.03) -> filtered out
        (-8.50, -18.30, 1.15),     # 2.70m ceiling at KF1 (global z=1.15, but z_rel=+2.70!) -> filtered out!
        (-8.50, -17.00, -0.80),    # real wall near KF1 (z_rel = +0.75) -> occupied (100)
    ])
    store.finalize_staging_map('floor_slope')

    bundle = store.get_map_bundle('floor_slope')
    cells = decode_grid_zlib_b64(bundle['data_b64'], bundle['width'], bundle['height'])
    ox, oy, res = bundle['origin']['x'], bundle['origin']['y'], bundle['resolution']

    def cell_at(wx, wy):
        c = int(np.floor((wx - ox) / res + 1e-9))
        r = int(np.floor((wy - oy) / res + 1e-9))
        return int(cells[r, c])

    assert cell_at(0.0, 0.0) == 100
    assert cell_at(-8.50, -17.00) == 100
    # Waypoint 2 at (-8.50, -18.30) must NOT be blocked by the z=1.15m drifted ceiling!
    assert cell_at(-8.50, -18.30) != 100

    # Also verify legacy map without .slope_aware_v1 marker is auto-repaired on require_valid_nav_map
    mdir = tmp_path / 'floor_slope'
    marker = mdir / '.slope_aware_v1'
    assert marker.is_file()
    marker.unlink()
    # Corrupt map.pgm so (-8.50, -18.30) is occupied, then require_valid_nav_map repairs it once
    bad_cells = np.full_like(cells, 100)
    from robot_remote.map_store import write_pgm_and_yaml
    write_pgm_and_yaml(mdir, bad_cells, res, ox, oy, 0.0)
    store.require_valid_nav_map('floor_slope')
    assert marker.is_file()
    repaired = store.get_map_bundle('floor_slope')
    rcells = decode_grid_zlib_b64(repaired['data_b64'], repaired['width'], repaired['height'])
    c2 = int(np.floor((-8.50 - repaired['origin']['x']) / repaired['resolution']))
    r2 = int(np.floor((-18.30 - repaired['origin']['y']) / repaired['resolution']))
    assert int(rcells[r2, c2]) != 100
