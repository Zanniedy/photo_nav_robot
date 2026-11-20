import 'dart:async';
import 'dart:convert';

import 'package:flutter_test/flutter_test.dart';
import 'package:max_robot/models/protocol.dart';
import 'package:max_robot/services/gateway_client.dart';
import 'package:max_robot/state/robot_controller.dart';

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

    // Push left stick forward (ny = -1.0 -> vx = +0.35) AND right stick left (nx = -0.5 -> wz = +0.40)
    ctrl.updateLeftThrottle(-1.0);
    ctrl.updateRightSteering(-0.5);

    var teleopFrames =
        sock.sent.where((m) => m['cmd'] == Cmd.teleopVel).toList();
    expect((teleopFrames.last['data'] as Map)['vx'], closeTo(0.35, 1e-3));
    expect((teleopFrames.last['data'] as Map)['wz'], closeTo(0.40, 1e-3));

    // Release ONLY right steering stick -> vx stays 0.35 while wz drops to 0.0!
    ctrl.releaseRightSteering();
    teleopFrames = sock.sent.where((m) => m['cmd'] == Cmd.teleopVel).toList();
    expect((teleopFrames.last['data'] as Map)['vx'], closeTo(0.35, 1e-3));
    expect((teleopFrames.last['data'] as Map)['wz'], 0.0);

    // Release left throttle stick -> both zeroed immediately
    ctrl.releaseLeftThrottle();
    teleopFrames = sock.sent.where((m) => m['cmd'] == Cmd.teleopVel).toList();
    expect((teleopFrames.last['data'] as Map)['vx'], 0.0);
    expect((teleopFrames.last['data'] as Map)['wz'], 0.0);

    await ctrl.gotoCoordinate(2.5, -1.2);
    expect(sock.sent.any((m) => m['cmd'] == Cmd.gotoPoint), isTrue);
    ctrl.dispose();
  });
}
