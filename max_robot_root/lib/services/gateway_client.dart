import 'dart:async';
import 'dart:convert';
import 'dart:io';

import '../models/protocol.dart';

abstract class TransportSocket {
  Stream<dynamic> get stream;
  void add(String text);
  Future<void> close();
}

class IoTransportSocket implements TransportSocket {
  final WebSocket _ws;
  IoTransportSocket(this._ws);

  @override
  Stream<dynamic> get stream => _ws;

  @override
  void add(String text) => _ws.add(text);

  @override
  Future<void> close() => _ws.close();
}

typedef SocketConnector = Future<TransportSocket> Function(String url);

Future<TransportSocket> _defaultConnector(String url) async {
  final ws = await WebSocket.connect(url).timeout(const Duration(seconds: 4));
  ws.pingInterval = const Duration(seconds: 15);
  return IoTransportSocket(ws);
}

class GatewayClient {
  final SocketConnector _connector;
  final void Function(RobotStatus status) onStatus;
  final void Function(DiagnosticsSnapshot diagnostics)? onDiagnostics;
  final void Function(PlanPathsData paths)? onPath;
  final void Function(MapFrameData map) onMap;
  final void Function(String event, Map<String, dynamic> payload) onEvent;
  final void Function(bool connected) onConnectionChanged;

  TransportSocket? _socket;
  StreamSubscription<dynamic>? _sub;
  Timer? _reconnectTimer;
  String _url = '';
  bool _manualDisconnect = false;
  int _reqCounter = 0;
  final Map<String, Completer<CommandReply>> _pending = {};

  GatewayClient({
    required this.onStatus,
    this.onDiagnostics,
    this.onPath,
    required this.onMap,
    required this.onEvent,
    required this.onConnectionChanged,
    SocketConnector? connector,
  }) : _connector = connector ?? _defaultConnector;

  bool get isConnected => _socket != null;
  String get currentUrl => _url;

  Future<void> connect(String url) async {
    _manualDisconnect = false;
    _url = url.trim();
    _reconnectTimer?.cancel();
    await _closeCurrentSocket();

    try {
      final sock = await _connector(_url);
      _socket = sock;
      onConnectionChanged(true);
      _sub = sock.stream.listen(
        _handleRawFrame,
        onDone: _handleClosed,
        onError: (_) => _handleClosed(),
        cancelOnError: true,
      );
    } catch (_) {
      onConnectionChanged(false);
      _scheduleReconnect();
    }
  }

  Future<void> disconnect() async {
    _manualDisconnect = true;
    _reconnectTimer?.cancel();
    await _closeCurrentSocket();
    onConnectionChanged(false);
  }

  Future<void> _closeCurrentSocket() async {
    await _sub?.cancel();
    _sub = null;
    final sock = _socket;
    _socket = null;
    if (sock != null) {
      try {
        await sock.close();
      } catch (_) {}
    }
    _failAllPending('连接已断开');
  }

  void _handleClosed() {
    _socket = null;
    _failAllPending('连接已关闭');
    onConnectionChanged(false);
    if (!_manualDisconnect && _url.isNotEmpty) {
      _scheduleReconnect();
    }
  }

  void _scheduleReconnect() {
    _reconnectTimer?.cancel();
    if (_manualDisconnect || _url.isEmpty) {
      return;
    }
    _reconnectTimer = Timer(const Duration(seconds: 2), () {
      if (!_manualDisconnect && _socket == null) {
        connect(_url);
      }
    });
  }

  void _failAllPending(String reason) {
    for (final c in _pending.values) {
      if (!c.isCompleted) {
        c.complete(CommandReply(
          cmd: 0,
          reqId: null,
          ok: false,
          code: 'DISCONNECTED',
          msg: reason,
          data: const {},
        ));
      }
    }
    _pending.clear();
  }

  void _handleRawFrame(dynamic raw) {
    if (raw is! String) return;
    Map<String, dynamic> decoded;
    try {
      final obj = jsonDecode(raw);
      if (obj is! Map<String, dynamic>) return;
      decoded = obj;
    } catch (_) {
      return;
    }

    final frameType = decoded['type'] as String?;
    if (frameType == 'status') {
      onStatus(RobotStatus.fromJson(decoded));
    } else if (frameType == 'diagnostics') {
      onDiagnostics?.call(DiagnosticsSnapshot.fromJson(decoded));
    } else if (frameType == 'path') {
      onPath?.call(PlanPathsData.fromJson(decoded));
    } else if (frameType == 'map') {
      onMap(MapFrameData.fromJson(decoded));
    } else if (frameType == 'ack') {
      final reply = CommandReply.fromJson(decoded);
      final reqId = reply.reqId;
      if (reqId != null && _pending.containsKey(reqId)) {
        _pending.remove(reqId)?.complete(reply);
      }
    } else if (frameType == 'event') {
      final evName = (decoded['event'] as String?) ?? 'unknown';
      onEvent(evName, decoded);
    }
  }

  /// 发送带 req_id 的业务指令并等待服务端 ack 回执。
  Future<CommandReply> sendCommand(
    int cmd, {
    Map<String, dynamic> data = const {},
    Duration timeout = const Duration(seconds: 15),
  }) async {
    final sock = _socket;
    if (sock == null) {
      return CommandReply(
        cmd: cmd,
        reqId: null,
        ok: false,
        code: 'DISCONNECTED',
        msg: '尚未连接到机器人网关',
        data: const {},
      );
    }

    _reqCounter += 1;
    final reqId = 'm_$_reqCounter';
    final completer = Completer<CommandReply>();
    _pending[reqId] = completer;

    final envelope = jsonEncode({
      'cmd': cmd,
      'req_id': reqId,
      'data': data,
    });
    try {
      sock.add(envelope);
    } catch (e) {
      _pending.remove(reqId);
      return CommandReply(
        cmd: cmd,
        reqId: reqId,
        ok: false,
        code: 'SEND_ERROR',
        msg: e.toString(),
        data: const {},
      );
    }

    return completer.future.timeout(
      timeout,
      onTimeout: () {
        _pending.remove(reqId);
        return CommandReply(
          cmd: cmd,
          reqId: reqId,
          ok: false,
          code: 'TIMEOUT',
          msg: '等待机器人响应超时',
          data: const {},
        );
      },
    );
  }

  /// 高频虚拟摇杆通道（root 调试版：默认带 root_debug=true 放开网关限速，支持 rawU=true 直发 [-1,1] 开环量）。
  void sendTeleop(
    double vx,
    double wz, {
    bool rootDebug = true,
    bool rawU = false,
  }) {
    final sock = _socket;
    if (sock == null) return;
    try {
      final data = <String, dynamic>{
        'vx': double.parse(vx.toStringAsFixed(3)),
        'wz': double.parse(wz.toStringAsFixed(3)),
        'root_debug': rootDebug,
      };
      if (rawU) {
        data['raw_u'] = true;
      }
      sock.add(jsonEncode({
        'cmd': Cmd.teleopVel,
        'data': data,
      }));
    } catch (_) {}
  }
}
