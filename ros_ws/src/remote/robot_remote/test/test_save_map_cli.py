import struct

from robot_remote.map_store import MapStore
from robot_remote.save_map_cli import main as save_map_main


def _write_fake_3d_staging(staging_dir):
    staging_dir.mkdir(parents=True, exist_ok=True)
    (staging_dir / 'keyframes.txt').write_text('0 0 0 0 0 0 0 1\n', encoding='utf-8')
    (staging_dir / 'clouds.bin').write_bytes(b'\x01\x02\x03\x04')
    pts = [(0.0, 0.0, 0.5), (2.0, 1.5, 0.8)]
    raw = b''.join(struct.pack('<fff', *p) for p in pts)
    header = (
        'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
        f'WIDTH {len(pts)}\nHEIGHT 1\nPOINTS {len(pts)}\nDATA binary\n'
    ).encode('ascii')
    (staging_dir / 'map.pcd').write_bytes(header + raw)


def test_save_map_cli_finalizes_same_map_bundle_as_mobile_gateway(tmp_path):
    maps_root = tmp_path / 'maps'
    external_staging = tmp_path / 'custom_staging'

    def _fake_trigger(target_dir):
        _write_fake_3d_staging(target_dir)
        return True, 'saved'

    rc = save_map_main(
        [
            'lab_test',
            '--maps-root',
            str(maps_root),
            '--staging-dir',
            str(external_staging),
            '--home',
            '0.5',
            '-0.25',
            '1.57',
            '--point',
            '目标A',
            '2.0',
            '1.0',
            '0.0',
        ],
        save_service_caller=_fake_trigger,
    )
    assert rc == 0

    store = MapStore(maps_root)
    mdir = store.require_valid_nav_map('lab_test')
    assert (mdir / 'map.yaml').is_file()
    assert (mdir / 'map.pgm').is_file()
    assert (mdir / 'points.json').is_file()

    bundle = store.get_map_bundle('lab_test')
    assert bundle['home_point_id'] is not None
    home_pts = [p for p in bundle['points'] if p['id'] == bundle['home_point_id']]
    assert len(home_pts) == 1
    assert (home_pts[0]['x'], home_pts[0]['y'], home_pts[0]['yaw']) == (0.5, -0.25, 1.57)
    assert any(p['name'] == '目标A' for p in bundle['points'])
