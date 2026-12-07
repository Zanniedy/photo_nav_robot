import 'dart:convert';
import 'dart:io';
import 'dart:ui';

import 'package:flutter_test/flutter_test.dart';
import 'package:max_robot_root/models/grid_decoder.dart';
import 'package:max_robot_root/models/protocol.dart';
import 'package:max_robot_root/services/ota_updater.dart';

void main() {
  test('decodes zlib_u8_b64 trinary grid with Y-axis flip', () {
    // 2x2 grid: row 0 (bottom) = [-1(255), 0], row 1 (top) = [100, 0]
    final raw = <int>[255, 0, 100, 0];
    final b64 = base64Encode(zlib.encode(raw));

    final rgba = decodeGridToRgba(b64, 2, 2);
    expect(rgba.length, 16);

    // Top-left pixel of image corresponds to row 1, col 0 -> cell 100 (crisp pointcloud dot)
    expect(rgba.sublist(0, 4), [182, 224, 248, 245]);
    // Top-right pixel corresponds to row 1, col 1 -> cell 0 (free space: fully transparent, NO white map!)
    expect(rgba.sublist(4, 8), [0, 0, 0, 0]);
    // Bottom-left pixel of image corresponds to row 0, col 0 -> cell 255 (unknown: fully transparent)
    expect(rgba.sublist(8, 12), [0, 0, 0, 0]);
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

  test('parses diagnostics snapshot and counts module errors/warnings', () {
    final diag = DiagnosticsSnapshot.fromJson({
      'type': 'diagnostics',
      'ts': 1796275000.5,
      'overall': 'error',
      'summary': '1 项异常：MID-70 雷达',
      'modules': [
        {
          'id': 'lidar',
          'name': 'MID-70 雷达',
          'status': 'error',
          'hz': 0.0,
          'detail': '点云断流 5.2s，请检查 MID-70 网线与供电',
        },
        {
          'id': 'chassis_imu',
          'name': '底盘串口 / IMU',
          'status': 'ok',
          'hz': 200.0,
          'detail': '200 Hz · 航向 +1.2°',
        },
        {
          'id': 'localization',
          'name': '3D 定位 (LIO)',
          'status': 'warn',
          'hz': null,
          'detail': '重定位中',
        },
      ],
    });
    expect(diag.overall, 'error');
    expect(diag.errorCount, 1);
    expect(diag.warnCount, 1);
    expect(diag.modules.length, 3);
    expect(diag.modules.first.hz, 0.0);
    expect(diag.modules.last.hz, isNull);
  });

  test('parses forwarded global and local plan paths', () {
    final p = PlanPathsData.fromJson({
      'type': 'path',
      'global': [
        [0.0, 0.0],
        [1.5, 0.4],
        [3.0, 0.0],
      ],
      'local': [
        [0.0, 0.0],
        [1.0, 0.3],
      ],
    });
    expect(p.isEmpty, isFalse);
    expect(p.globalPath.length, 3);
    expect(p.localPath.length, 2);
    expect(p.globalPath[1].x, closeTo(1.5, 1e-6));
    expect(p.globalPath[1].y, closeTo(0.4, 1e-6));
  });

  test('parses prior track skeleton in map frame and status frame', () {
    final map = MapFrameData.fromJson({
      'map_name': 'floor_1',
      'width': 10,
      'height': 10,
      'resolution': 0.05,
      'origin': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
      'data_b64': '',
      'points': const [],
      'routes': const [],
      'track': {
        'version': 1,
        'enabled': true,
        'corridor_half_width': 0.72,
        'nodes': [
          {'id': 'n0', 'x': 0.0, 'y': 0.0},
          {'id': 'n1', 'x': 2.5, 'y': 0.0},
        ],
        'edges': [
          {'u': 'n0', 'v': 'n1'},
        ],
      },
    });
    expect(map.track.enabled, isTrue);
    expect(map.track.corridorHalfWidth, closeTo(0.72, 1e-6));
    expect(map.track.nodes.length, 2);
    expect(map.track.edges.length, 1);

    final st = RobotStatus.fromJson({
      'state': 'NAV_READY',
      'track_mode': false,
      'track_recording': true,
      'track_record_points': [
        [0.0, 0.0],
        [0.5, 0.2],
      ],
    });
    expect(st.trackMode, isFalse);
    expect(st.trackRecording, isTrue);
    expect(st.trackRecordPoints.length, 2);
  });
}
