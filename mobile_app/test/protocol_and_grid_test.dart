import 'dart:convert';
import 'dart:io';
import 'dart:ui';

import 'package:flutter_test/flutter_test.dart';
import 'package:max_robot/models/grid_decoder.dart';
import 'package:max_robot/models/protocol.dart';
import 'package:max_robot/services/ota_updater.dart';

void main() {
  test('decodes zlib_u8_b64 trinary grid with Y-axis flip', () {
    // 2x2 grid: row 0 (bottom) = [-1(255), 0], row 1 (top) = [100, 0]
    final raw = <int>[255, 0, 100, 0];
    final b64 = base64Encode(zlib.encode(raw));

    final rgba = decodeGridToRgba(b64, 2, 2);
    expect(rgba.length, 16);

    // Top-left pixel of image corresponds to row 1, col 0 -> cell 100 (obstacle: 11, 14, 20)
    expect(rgba.sublist(0, 4), [11, 14, 20, 255]);
    // Bottom-left pixel of image corresponds to row 0, col 0 -> cell 255 (semi-transparent unknown)
    expect(rgba.sublist(8, 12), [30, 36, 48, 90]);
  });

  test('MapViewport keeps followed robot centered and inverts screenToWorld accurately', () {
    const vp = MapViewport(centerX: 3.5, centerY: -2.0, pixelsPerMeter: 50.0);
    const canvas = Size(800, 400);

    // Robot at (3.5, -2.0) maps to exact screen center (400, 200)
    final centerPx = vp.worldToScreen(3.5, -2.0, canvas);
    expect(centerPx, const Offset(400.0, 200.0));

    // +1m X -> +50px right; +1m Y -> -50px up
    final p2 = vp.worldToScreen(4.5, -1.0, canvas);
    expect(p2, const Offset(450.0, 150.0));

    final back = vp.screenToWorld(p2.dx, p2.dy, canvas);
    expect(back.dx, closeTo(4.5, 1e-6));
    expect(back.dy, closeTo(-1.0, 1e-6));
  });

  test('parses status frame with fixed 100% battery and task progress', () {
    final st = RobotStatus.fromJson({
      'state': 'PATROLLING',
      'map_name': 'office1',
      'pose': {'x': 1.5, 'y': -2.0, 'yaw': 0.5},
      'localized': true,
      'battery_pct': 100,
      'estopped': false,
      'task': {
        'kind': 'patrol',
        'route_id': 'r1',
        'current_index': 1,
        'total': 3,
        'target_point_id': 'p2',
        'target_name': '茶水间',
        'loop': true,
        'suspended_by_localization': false,
      },
    });
    expect(st.state, SysState.patrolling);
    expect(st.batteryPct, 100);
    expect(st.task?.targetName, '茶水间');
  });

  test('detects newer OTA build_id compared to kAppBuildId', () {
    final newer = OtaVersionInfo.fromJson({
      'available': true,
      'build_id': '99991231_235959',
      'size_bytes': 50000000,
      'updated_at': '2026-11-20 00:01:00',
    });
    expect(newer.hasUpdate, isTrue);

    final same = OtaVersionInfo.fromJson({
      'available': true,
      'build_id': kAppBuildId,
      'size_bytes': 50000000,
    });
    expect(same.hasUpdate, isFalse);
  });
}
