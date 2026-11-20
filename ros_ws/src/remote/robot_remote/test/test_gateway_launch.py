from pathlib import Path
import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]
BRINGUP_ROOT = PKG_ROOT.parents[1] / 'bringup' / 'robot_bringup'


def test_gateway_config_defaults():
    cfg = yaml.safe_load((PKG_ROOT / 'config' / 'gateway.yaml').read_text(encoding='utf-8'))
    assert cfg['port'] == 8765
    assert cfg['max_vx'] == 0.35
    assert cfg['max_wz'] == 0.80
    assert cfg['teleop_timeout_s'] == 0.30
    assert cfg['slice']['resolution'] == 0.05


def test_session_launches_do_not_reopen_hardware():
    mapping_src = (PKG_ROOT / 'launch' / 'mapping_session.launch.py').read_text(encoding='utf-8')
    nav_src = (PKG_ROOT / 'launch' / 'nav_session.launch.py').read_text(encoding='utf-8')
    top_src = (PKG_ROOT / 'launch' / 'mobile_gateway.launch.py').read_text(encoding='utf-8')

    for session_src in (mapping_src, nav_src):
        assert 'mid70.launch.py' not in session_src
        assert 'robot_bridge' not in session_src
        assert 'livox_ros2_driver' not in session_src
        assert 'local_path_controller' not in session_src

    assert 'backend_save_dir' in mapping_src
    assert 'map_publish_period' in mapping_src
    assert 'map_3d_to_2d' in mapping_src
    assert 'safety_gate' in nav_src
    assert 'mobile_gateway' in top_src
    assert "'start_remote': 'false'" in top_src


def test_bringup_launches_support_optional_gateway_overrides():
    mid70_src = (BRINGUP_ROOT / 'launch' / 'mid70.launch.py').read_text(encoding='utf-8')
    proc_src = (BRINGUP_ROOT / 'launch' / 'processing.launch.py').read_text(encoding='utf-8')
    assert "'start_remote'" in mid70_src
    assert "'backend_save_dir'" in proc_src
    assert "'map_publish_period'" in proc_src
