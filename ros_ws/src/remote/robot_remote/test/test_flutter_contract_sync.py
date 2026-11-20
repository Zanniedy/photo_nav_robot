from pathlib import Path
import re
import struct
import xml.etree.ElementTree as ET

from robot_remote.protocol import Cmd, SysState

REPO_ROOT = Path(__file__).resolve().parents[5]
FLUTTER_ROOT = REPO_ROOT / 'mobile_app'


def _png_dimensions(path: Path) -> tuple[int, int]:
    raw = path.read_bytes()
    assert raw[:8] == b'\x89PNG\r\n\x1a\n', f'Invalid PNG signature: {path}'
    assert raw[12:16] == b'IHDR', f'Missing IHDR chunk: {path}'
    width, height = struct.unpack('!II', raw[16:24])
    return width, height


def test_max_robot_android_manifest_and_launcher_icons():
    manifest_path = FLUTTER_ROOT / 'android' / 'app' / 'src' / 'main' / 'AndroidManifest.xml'
    assert manifest_path.is_file()
    manifest_text = manifest_path.read_text(encoding='utf-8')
    ET.fromstring(manifest_text)
    assert 'android.permission.INTERNET' in manifest_text
    assert 'android.permission.REQUEST_INSTALL_PACKAGES' in manifest_text
    assert 'android:label="Max_robot"' in manifest_text
    assert 'android:usesCleartextTraffic="true"' in manifest_text
    assert 'android:screenOrientation="sensorLandscape"' in manifest_text
    assert 'ApkFileProvider' in manifest_text

    expected_icons = {
        FLUTTER_ROOT / 'assets' / 'icon' / 'max_robot_icon.png': (512, 512),
        FLUTTER_ROOT / 'android' / 'app' / 'src' / 'main' / 'res' / 'mipmap-mdpi' / 'ic_launcher.png': (48, 48),
        FLUTTER_ROOT / 'android' / 'app' / 'src' / 'main' / 'res' / 'mipmap-hdpi' / 'ic_launcher.png': (72, 72),
        FLUTTER_ROOT / 'android' / 'app' / 'src' / 'main' / 'res' / 'mipmap-xhdpi' / 'ic_launcher.png': (96, 96),
        FLUTTER_ROOT / 'android' / 'app' / 'src' / 'main' / 'res' / 'mipmap-xxhdpi' / 'ic_launcher.png': (144, 144),
        FLUTTER_ROOT / 'android' / 'app' / 'src' / 'main' / 'res' / 'mipmap-xxxhdpi' / 'ic_launcher.png': (192, 192),
    }
    for icon_path, expected_wh in expected_icons.items():
        assert icon_path.is_file(), f'Missing icon: {icon_path}'
        assert _png_dimensions(icon_path) == expected_wh


def test_dart_protocol_matches_python_gateway_verbatim():
    proto_dart = (FLUTTER_ROOT / 'lib' / 'models' / 'protocol.dart').read_text(encoding='utf-8')
    dart_cmds = {
        int(val)
        for val in re.findall(r'static\s+const\s+int\s+\w+\s*=\s*(\d+)\s*;', proto_dart)
    }
    py_cmds = {int(c.value) for c in Cmd}
    assert dart_cmds == py_cmds

    for state in SysState:
        assert f"'{state.value}'" in proto_dart, f'Missing SysState {state.value} in protocol.dart'


def test_all_flutter_modules_and_tests_present_and_clean():
    required_files = [
        'pubspec.yaml',
        'lib/main.dart',
        'lib/models/protocol.dart',
        'lib/models/grid_decoder.dart',
        'lib/services/gateway_client.dart',
        'lib/services/ota_updater.dart',
        'lib/state/robot_controller.dart',
        'lib/ui/home_screen.dart',
        'lib/ui/widgets/map_canvas.dart',
        'lib/ui/widgets/virtual_joystick.dart',
        'lib/ui/widgets/mapping_panel.dart',
        'lib/ui/widgets/navigation_panel.dart',
        'test/protocol_and_grid_test.dart',
        'test/controller_test.dart',
    ]
    for rel in required_files:
        fpath = FLUTTER_ROOT / rel
        assert fpath.is_file(), f'Missing {rel}'
        content = fpath.read_text(encoding='utf-8')
        assert 'TODO' not in content and 'TBD' not in content
