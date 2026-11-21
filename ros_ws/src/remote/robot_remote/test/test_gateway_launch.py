from pathlib import Path
import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]
BRINGUP_ROOT = PKG_ROOT.parents[1] / 'bringup' / 'robot_bringup'
NAV_ROOT = PKG_ROOT.parents[1] / 'planning' / 'robot_nav'


def test_gateway_config_defaults():
    cfg = yaml.safe_load((PKG_ROOT / 'config' / 'gateway.yaml').read_text(encoding='utf-8'))
    assert cfg['port'] == 8765
    assert cfg['max_vx'] == 0.28
    assert cfg['max_wz'] == 0.80
    assert cfg['teleop_timeout_s'] == 0.30
    assert cfg['slice']['resolution'] == 0.05
    assert cfg['slice']['z_min'] == 0.18
    assert cfg['slice']['z_max'] == 1.40


def test_session_launches_do_not_reopen_hardware():
    import ast

    def _strip_docstring_and_comments(src: str) -> str:
        tree = ast.parse(src)
        if (
            tree.body
            and isinstance(tree.body[0], ast.Expr)
            and isinstance(tree.body[0].value, ast.Constant)
            and isinstance(tree.body[0].value.value, str)
        ):
            tree.body = tree.body[1:]
        return ast.unparse(tree)

    mapping_src = _strip_docstring_and_comments(
        (PKG_ROOT / 'launch' / 'mapping_session.launch.py').read_text(encoding='utf-8')
    )
    nav_src = _strip_docstring_and_comments(
        (PKG_ROOT / 'launch' / 'nav_session.launch.py').read_text(encoding='utf-8')
    )
    reloc_src = _strip_docstring_and_comments(
        (NAV_ROOT / 'launch' / 'relocalization.launch.py').read_text(encoding='utf-8')
    )
    nav2_src = _strip_docstring_and_comments(
        (NAV_ROOT / 'launch' / 'nav2.launch.py').read_text(encoding='utf-8')
    )
    top_src = _strip_docstring_and_comments(
        (PKG_ROOT / 'launch' / 'mobile_gateway.launch.py').read_text(encoding='utf-8')
    )
    hw_src = _strip_docstring_and_comments(
        (BRINGUP_ROOT / 'launch' / 'mid70_hardware.launch.py').read_text(encoding='utf-8')
    )

    for session_src in (mapping_src, nav_src, reloc_src):
        assert 'mid70.launch.py' not in session_src
        assert 'mid70_hardware.launch.py' not in session_src
        assert 'robot_bridge' not in session_src
        assert 'livox_ros2_driver' not in session_src

    # Layer 1 (mid70_hardware.launch.py) owns single-root static TF and /scan projection
    assert "'imu_link', 'base_link'" in hw_src
    assert "'base_link', 'base_footprint'" in hw_src
    assert "'imu_link', 'mid70_link'" in hw_src
    assert 'pointcloud_to_laserscan_direct.py' in hw_src
    assert "'base_footprint', 'base_link'" not in hw_src

    # Layer 3 (mobile_gateway.launch.py) delegates hardware+TF+/scan to mid70_hardware.launch.py
    assert 'mid70_hardware.launch.py' in top_src
    assert "'base_footprint', 'base_link'" not in top_src
    assert "'base_link', 'imu_link'" not in top_src
    assert 'pointcloud_to_laserscan_direct.py' not in top_src
    assert 'mobile_gateway' in top_src

    # Layer 2 (nav_session.launch.py) delegates directly to relocalization.launch.py (robot_planner_mpc)
    assert 'relocalization.launch.py' in nav_src
    assert "'include_base_support': 'false'" in nav_src
    assert "'enable_custom_control': 'true'" in nav_src
    assert 'planner_mpc_node' in reloc_src
    assert 'localization_gate_node.py' in reloc_src
    assert 'nav2.launch.py' not in reloc_src
    assert 'local_path_controller.py' not in reloc_src
    assert 'compute_path_to_goal.py' not in reloc_src
    assert "'planner_only'" in nav2_src

    assert 'backend_save_dir' in mapping_src
    assert 'map_publish_period' in mapping_src
    assert 'map_3d_to_2d' in mapping_src


def test_bringup_launches_support_optional_gateway_overrides():
    mid70_src = (BRINGUP_ROOT / 'launch' / 'mid70.launch.py').read_text(encoding='utf-8')
    proc_src = (BRINGUP_ROOT / 'launch' / 'processing.launch.py').read_text(encoding='utf-8')
    assert "'start_remote'" in mid70_src
    assert "'backend_save_dir'" in proc_src
    assert "'map_publish_period'" in proc_src
