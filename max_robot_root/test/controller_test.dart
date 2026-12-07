import 'dart:async';
import 'dart:convert';

import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:max_robot_root/models/protocol.dart';
import 'package:max_robot_root/services/gateway_client.dart';
import 'package:max_robot_root/state/robot_controller.dart';
import 'package:max_robot_root/ui/widgets/navigation_panel.dart';

class FakeSocket implements TransportSocket {
  final StreamController<dynamic> incoming =
      StreamController<dynamic>.broadcast();
  final List<Map<String, dynamic>> sent = [];

  @override
  Stream<dynamic> get stream => incoming.stream;

  @override
  void add(String text) {
    final decoded = jsonDecode(text) as Map<String, dynamic>;
    sent.add(decoded);
    final reqId = decoded['req_id'] as String?;
    final cmd = decoded['cmd'] as int;
    if (reqId != null) {
      incoming.add(jsonEncode({
        'type': 'ack',
        'cmd': cmd,
        'req_id': reqId,
        'ok': true,
        'code': 'OK',
        'msg': '',
        'data': cmd == Cmd.listMaps ? {'maps': []} : {},
      }));
    }
  }

  @override
  Future<void> close() async {
    await incoming.close();
  }
}

void main() {
  test('dual RC sticks mix left throttle (vx) and right steering (wz) independently', () async {
    final sock = FakeSocket();
    final ctrl = RobotController(
      connector: (_) async => sock,
      decodeImages: false,
    );

    await ctrl.connectTo('127.0.0.1', 8765);
    expect(ctrl.connected, isTrue);
    expect(ctrl.showJoystick, isTrue);
    // max_robot_root defaults to unrestricted ROOT full-speed mode
    expect(ctrl.fineControlMode, isFalse);
    expect(ctrl.rawOpenLoopMode, isFalse);

    // Full-speed ROOT mode: full throttle -> 1.20 m/s, full moving steering -> 2.50 rad/s, carries root_debug=true
    ctrl.updateLeftThrottle(-1.0);
    ctrl.updateRightSteering(-1.0);
    var teleopFrames =
        sock.sent.where((m) => m['cmd'] == Cmd.teleopVel).toList();
    expect((teleopFrames.last['data'] as Map)['vx'], closeTo(1.20, 1e-3));
    expect((teleopFrames.last['data'] as Map)['wz'], closeTo(2.50, 1e-3));
    expect((teleopFrames.last['data'] as Map)['root_debug'], isTrue);

    // Release ONLY right steering stick -> vx stays 1.20 while wz drops to 0.0
    ctrl.releaseRightSteering();
    teleopFrames = sock.sent.where((m) => m['cmd'] == Cmd.teleopVel).toList();
    expect((teleopFrames.last['data'] as Map)['vx'], closeTo(1.20, 1e-3));
    expect((teleopFrames.last['data'] as Map)['wz'], 0.0);

    // Switch to ROOT fine-control mode -> full throttle gives 0.40 m/s, full moving steering gives 1.20 rad/s
    ctrl.releaseLeftThrottle();
    ctrl.toggleFineControl();
    expect(ctrl.fineControlMode, isTrue);
    ctrl.updateLeftThrottle(-1.0);
    ctrl.updateRightSteering(-1.0);
    teleopFrames = sock.sent.where((m) => m['cmd'] == Cmd.teleopVel).toList();
    expect((teleopFrames.last['data'] as Map)['vx'], closeTo(0.40, 1e-3));
    expect((teleopFrames.last['data'] as Map)['wz'], closeTo(1.20, 1e-3));

    // Switch to open-loop raw u ∈ [-1, 1] mode -> linear pass-through with raw_u=true
    ctrl.toggleRawOpenLoopMode();
    expect(ctrl.rawOpenLoopMode, isTrue);
    ctrl.updateLeftThrottle(-0.75);
    ctrl.updateRightSteering(0.5);
    teleopFrames = sock.sent.where((m) => m['cmd'] == Cmd.teleopVel).toList();
    expect((teleopFrames.last['data'] as Map)['vx'], closeTo(0.75, 1e-3));
    expect((teleopFrames.last['data'] as Map)['wz'], closeTo(-0.50, 1e-3));
    expect((teleopFrames.last['data'] as Map)['raw_u'], isTrue);

    // Release both sticks -> zeroed immediately
    ctrl.releaseRightSteering();
    ctrl.releaseLeftThrottle();
    teleopFrames = sock.sent.where((m) => m['cmd'] == Cmd.teleopVel).toList();
    expect((teleopFrames.last['data'] as Map)['vx'], 0.0);
    expect((teleopFrames.last['data'] as Map)['wz'], 0.0);

    await ctrl.gotoCoordinate(2.5, -1.2);
    expect(sock.sent.any((m) => m['cmd'] == Cmd.gotoPoint), isTrue);

    final initOk = await ctrl.setInitialPose(-19.8, -25.1, 2.4);
    expect(initOk, isTrue);
    expect(sock.sent.any((m) => m['cmd'] == Cmd.setInitialPose), isTrue);
    expect(ctrl.lastInitialPose?.x, closeTo(-19.8, 1e-3));
    ctrl.dispose();
  });

  testWidgets(
    'NavigationPanel scrolls smoothly on short landscape phone and dispatches goto & patrol',
    (tester) async {
      final sock = FakeSocket();
      final ctrl = RobotController(
        connector: (_) async => sock,
        decodeImages: false,
      );
      final mapPayload = {
        'type': 'map',
        'map_name': 'floor_1',
        'width': 10,
        'height': 10,
        'resolution': 0.05,
        'origin': {'x': 0.0, 'y': 0.0, 'yaw': 0.0},
        'data_b64': '',
        'points': [
          for (int i = 1; i <= 12; i++)
            {'id': 'pt_$i', 'name': '点$i', 'x': i * 1.0, 'y': 0.0, 'yaw': 0.0, 'is_home': i == 1},
        ],
        'routes': [
          {
            'id': 'rt_1',
            'name': '一楼巡逻',
            'point_ids': ['pt_1', 'pt_2', 'pt_3'],
            'loop': true,
          }
        ],
        'track': {
          'enabled': true,
          'corridor_half_width': 0.75,
          'nodes': [
            {'id': 'n0', 'x': 0.0, 'y': 0.0},
            {'id': 'n1', 'x': 2.0, 'y': 0.0},
          ],
          'edges': [
            {'u': 'n0', 'v': 'n1'},
          ],
        },
      };
      await tester.runAsync(() async {
        await ctrl.connectTo('127.0.0.1', 8765);
        sock.incoming.add(jsonEncode(mapPayload));
        await Future<void>.delayed(const Duration(milliseconds: 10));
        sock.incoming.add(jsonEncode({
          'type': 'status',
          'state': SysState.navReady,
          'map_name': 'floor_1',
          'localized': true,
          'battery_pct': 100,
          'estopped': false,
          'track_mode': true,
        }));
        await Future<void>.delayed(const Duration(milliseconds: 20));
      });
      expect(ctrl.status.state, SysState.navReady);
      expect(ctrl.mapData?.points.length, 12);

      await tester.pumpWidget(
        MaterialApp(
          theme: ThemeData.dark(),
          home: Scaffold(
            body: SizedBox(
              width: 300,
              height: 340,
              child: NavigationPanel(
                controller: ctrl,
                onRequestMarkPoint: () {},
                onRequestTrackDialog: () {},
                onRequestTrackEdit: () {},
              ),
            ),
          ),
        ),
      );
      await tester.pumpAndSettle();

      // Scroll down to reach point #12 and tap "去这"
      await tester.scrollUntilVisible(
        find.text('点12'),
        120,
        scrollable: find.byType(Scrollable).first,
      );
      await tester.pumpAndSettle();
      expect(find.text('点12'), findsOneWidget);

      final gotoBtn = find.descendant(
        of: find.ancestor(
          of: find.text('点12'),
          matching: find.byType(Row),
        ),
        matching: find.text('去这'),
      );
      await tester.tap(gotoBtn);
      await tester.pumpAndSettle();
      expect(
        sock.sent.any((m) => m['cmd'] == Cmd.gotoPoint && (m['data'] as Map)['point_id'] == 'pt_12'),
        isTrue,
      );

      // Scroll back to top, switch to 巡逻 tab, and tap 出发
      await tester.scrollUntilVisible(
        find.text('巡逻 (1)'),
        -150,
        scrollable: find.byType(Scrollable).first,
      );
      await tester.tap(find.text('巡逻 (1)'));
      await tester.pumpAndSettle();
      expect(find.text('全点巡逻'), findsOneWidget);
      await tester.tap(find.text('出发'));
      await tester.pumpAndSettle();
      expect(
        sock.sent.any((m) => m['cmd'] == Cmd.startPatrol && (m['data'] as Map)['route_id'] == 'rt_1'),
        isTrue,
      );

      ctrl.dispose();
    },
  );
}
