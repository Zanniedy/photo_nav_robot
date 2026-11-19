from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


PACKAGE = Path(__file__).resolve().parents[1]
SOURCE = PACKAGE.parents[1]


def test_layers_have_expected_packages():
    packages = {
        'input': ['robot_input', 'robot_bridge'],
        'processing': ['robot_vio', 'person_locator'],
        'planning': ['robot_nav', 'robot_topo_planner'],
        'interfaces': ['robot_interfaces'],
        'remote': ['robot_remote'],
        'bringup': ['robot_bringup', 'photo_nav_description'],
        'application': ['led_display'],
    }
    for layer, names in packages.items():
        for name in names:
            manifest = ET.parse(SOURCE / layer / name / 'package.xml')
            assert manifest.findtext('name') == name
            assert not (SOURCE / name).exists()


def test_extrinsics_are_explicitly_uncalibrated():
    calibration = yaml.safe_load((PACKAGE / 'config/extrinsics.example.yaml').read_text())['calibration']
    assert calibration['valid'] is False
    assert calibration['parent_frame'] == 'imu_link'
    assert calibration['child_frame'] == 'mid70_link'


def test_future_stages_are_not_claimed_as_implemented():
    contracts = yaml.safe_load((PACKAGE / 'config/contracts.yaml').read_text())
    assert contracts['processing']['implemented'] == 'configured_not_validated'
    assert contracts['processing']['algorithm'] == 'zhao_lio'
    assert contracts['processing']['enabled_by_default'] is False
    assert contracts['planning']['implemented'] is False
    assert contracts['execution']['implemented'] is False
    assert contracts['remote']['implemented'] == 'interface_only'


def test_demo_contains_no_hardware_or_navigation_nodes():
    launch = (PACKAGE / 'launch/example.launch.py').read_text()
    for forbidden in ('robot_bridge', 'livox_ros2_driver', 'robot_nav', 'static_transform_publisher'):
        assert forbidden not in launch


def test_web_entry_sources_new_workspace_install():
    entry = (SOURCE / 'application/web/start.sh').read_text()
    assert '../../../install_mid70/setup.bash' in entry
