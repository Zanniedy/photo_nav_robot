import 'dart:async';
import 'dart:ui' as ui;

import 'package:flutter/foundation.dart';

import '../models/grid_decoder.dart';
import '../models/protocol.dart';
import '../services/gateway_client.dart';
import '../services/ota_updater.dart';

class RobotController extends ChangeNotifier {
  final double maxVx;
  final double maxWz;
  late final GatewayClient _client;

  String _hostIp = '192.168.10.42';
  int _port = 8765;
  bool _connected = false;
  bool _manualTeleopOverlay = true;
  bool _disposed = false;

  RobotStatus _status = const RobotStatus();
  MapFrameData? _mapData;
  ui.Image? _mapImage;
  List<MapSummary> _savedMaps = const [];
  OtaVersionInfo? _otaInfo;
  String? _lastToast;

  Timer? _teleopTimer;
  double _joyVx = 0.0;
  double _joyWz = 0.0;

  RobotController({
    this.maxVx = 0.35,
    this.maxWz = 0.80,
    SocketConnector? connector,
    bool decodeImages = true,
  })  : _decodeImages = decodeImages,
        _enableAutoOtaCheck = (connector == null) {
    _client = GatewayClient(
      connector: connector,
      onStatus: _handleStatus,
      onMap: _handleMapFrame,
      onEvent: _handleEvent,
      onConnectionChanged: _handleConnection,
    );
  }

  final bool _decodeImages;
  final bool _enableAutoOtaCheck;

  String get hostIp => _hostIp;
  int get port => _port;
  String get wsUrl => 'ws://$_hostIp:$_port';
  bool get connected => _connected;
  RobotStatus get status => _status;
  MapFrameData? get mapData => _mapData;
  ui.Image? get mapImage => _mapImage;
  List<MapSummary> get savedMaps => _savedMaps;
  OtaVersionInfo? get otaInfo => _otaInfo;

  bool get manualTeleopOverlay => _manualTeleopOverlay;

  bool get canTeleop {
    final s = _status.state;
    return _connected &&
        !_status.estopped &&
        (s == SysState.idle ||
            s == SysState.mapping ||
            s == SysState.navReady ||
            s == SysState.patrolPaused);
  }

  bool get showJoystick =>
      canTeleop && (_status.state == SysState.mapping || _manualTeleopOverlay);

  String? consumeToast() {
    final t = _lastToast;
    _lastToast = null;
    return t;
  }

  void _safeNotify() {
    if (!_disposed) {
      notifyListeners();
    }
  }

  void _pushToast(String msg) {
    _lastToast = msg;
    _safeNotify();
  }

  void toggleManualTeleop() {
    _manualTeleopOverlay = !_manualTeleopOverlay;
    if (!_manualTeleopOverlay) {
      stopJoystick();
    }
    _safeNotify();
  }

  Future<void> connectTo(String hostIp, int port) async {
    _hostIp = hostIp.trim();
    _port = port;
    _safeNotify();
    await _client.connect(wsUrl);
  }

  Future<void> disconnect() async {
    stopJoystick();
    await _client.disconnect();
  }

  void _handleConnection(bool isOnline) {
    if (_disposed) return;
    _connected = isOnline;
    if (isOnline) {
      refreshMaps();
      if (_enableAutoOtaCheck) {
        refreshOtaInfo();
      }
    } else {
      _stopJoystickTimerOnly();
    }
    _safeNotify();
  }

  Future<OtaVersionInfo?> refreshOtaInfo() async {
    final info = await OtaUpdater.checkVersion(_hostIp, _port);
    if (!_disposed) {
      _otaInfo = info;
      _safeNotify();
    }
    return info;
  }

  void _handleStatus(RobotStatus next) {
    if (_disposed) return;
    final prevState = _status.state;
    _status = next;
    if (!canTeleop && _teleopTimer != null) {
      _stopJoystickTimerOnly();
    }
    if (prevState != next.state && next.state == SysState.idle) {
      refreshMaps();
    }
    _safeNotify();
  }

  Future<void> _handleMapFrame(MapFrameData frame) async {
    if (_disposed) return;
    _mapData = frame;
    if (_decodeImages && frame.width > 0 && frame.height > 0 && frame.dataB64.isNotEmpty) {
      try {
        final img = await buildGridImage(frame);
        if (_disposed) {
          img?.dispose();
          return;
        }
        _mapImage?.dispose();
        _mapImage = img;
      } catch (_) {}
    }
    _safeNotify();
  }

  void _handleEvent(String eventName, Map<String, dynamic> payload) {
    switch (eventName) {
      case 'home_arrived':
        _pushToast('已顺利返回返航点');
        break;
      case 'patrol_completed':
        _pushToast('单次巡逻已完成');
        break;
      case 'localization_lost':
        _pushToast('警告：3D 定位暂时丢失，已自动刹停挂起');
        break;
      case 'localization_recovered':
        _pushToast('3D 定位已恢复，继续任务');
        break;
      case 'nav_failed':
        _pushToast('导航目标未到达: ${payload['reason'] ?? ''}');
        break;
      case 'process_crashed':
        _pushToast('子进程异常退出 (${payload['group']})，已回退空闲态');
        break;
    }
  }

  // ── 15Hz 双摇杆独立混控通道（左手油门前后 Vx + 右手方向转向 Wz）──────────

  void _syncTeleopLoop() {
    if (!canTeleop) {
      stopJoystick();
      return;
    }
    if (_joyVx.abs() < 0.004 && _joyWz.abs() < 0.004) {
      stopJoystick();
      return;
    }
    _client.sendTeleop(_joyVx, _joyWz);
    _teleopTimer ??= Timer.periodic(const Duration(milliseconds: 66), (_) {
      if (!canTeleop) {
        stopJoystick();
        return;
      }
      _client.sendTeleop(_joyVx, _joyWz);
    });
  }

  /// 左手圆盘摇杆：前后移动（normY < 0 向前推 -> vx > 0）
  void updateLeftThrottle(double normY) {
    if (!canTeleop) {
      stopJoystick();
      return;
    }
    _joyVx = (-normY).clamp(-1.0, 1.0) * maxVx;
    _syncTeleopLoop();
  }

  void releaseLeftThrottle() {
    final hadVx = _joyVx.abs() >= 0.004;
    _joyVx = 0.0;
    if (_joyWz.abs() >= 0.004 && canTeleop) {
      _client.sendTeleop(0.0, _joyWz);
    } else if (hadVx || _teleopTimer != null) {
      stopJoystick();
    }
  }

  /// 右手圆盘摇杆：左右转向（normX < 0 向左推 -> wz > 0 逆时针左转）
  void updateRightSteering(double normX) {
    if (!canTeleop) {
      stopJoystick();
      return;
    }
    _joyWz = (-normX).clamp(-1.0, 1.0) * maxWz;
    _syncTeleopLoop();
  }

  void releaseRightSteering() {
    final hadWz = _joyWz.abs() >= 0.004;
    _joyWz = 0.0;
    if (_joyVx.abs() >= 0.004 && canTeleop) {
      _client.sendTeleop(_joyVx, 0.0);
    } else if (hadWz || _teleopTimer != null) {
      stopJoystick();
    }
  }

  void updateJoystick(double normX, double normY) {
    if (!canTeleop) {
      stopJoystick();
      return;
    }
    _joyVx = (-normY).clamp(-1.0, 1.0) * maxVx;
    _joyWz = (-normX).clamp(-1.0, 1.0) * maxWz;
    _syncTeleopLoop();
  }

  void _stopJoystickTimerOnly() {
    _teleopTimer?.cancel();
    _teleopTimer = null;
    _joyVx = 0.0;
    _joyWz = 0.0;
  }

  void stopJoystick() {
    final wasActive = _teleopTimer != null || _joyVx != 0.0 || _joyWz != 0.0;
    _stopJoystickTimerOnly();
    if (wasActive && _connected) {
      _client.sendTeleop(0.0, 0.0);
    }
  }

  // ── 命令码动作封装 ────────────────────────────────────────────────────

  Future<bool> _exec(
    int cmd, {
    Map<String, dynamic> data = const {},
    String? okToast,
    Duration timeout = const Duration(seconds: 20),
    void Function(Map<String, dynamic> data)? onSuccess,
  }) async {
    final reply = await _client.sendCommand(cmd, data: data, timeout: timeout);
    if (!reply.ok) {
      _pushToast('${reply.code}: ${reply.msg}');
      return false;
    }
    if (onSuccess != null) {
      onSuccess(reply.data);
    }
    if (okToast != null && okToast.isNotEmpty) {
      _pushToast(okToast);
    }
    return true;
  }

  Future<void> triggerEstop() async {
    stopJoystick();
    await _exec(Cmd.estop, okToast: '已触发软件急停');
  }

  Future<void> releaseEstop() async {
    await _exec(Cmd.estopRelease, okToast: '急停已解除');
  }

  Future<void> refreshMaps() async {
    await _exec(
      Cmd.listMaps,
      onSuccess: (d) {
        final raw = (d['maps'] as List<dynamic>?) ?? const [];
        _savedMaps = raw
            .whereType<Map<String, dynamic>>()
            .map(MapSummary.fromJson)
            .toList();
        _safeNotify();
      },
    );
  }

  Future<void> refreshCurrentMapData({String? mapName}) async {
    await _exec(
      Cmd.getMapData,
      data: mapName != null ? {'map_name': mapName} : const {},
      onSuccess: (d) {
        _handleMapFrame(MapFrameData.fromJson(d));
      },
    );
  }

  Future<void> startMapping() async {
    _mapData = null;
    _mapImage?.dispose();
    _mapImage = null;
    _safeNotify();
    await _exec(Cmd.startMapping, okToast: '已进入建图模式，可用摇杆操控移动');
  }

  Future<void> cancelMapping() async {
    stopJoystick();
    await _exec(Cmd.cancelMapping, okToast: '已取消建图');
  }

  Future<void> saveMap(String mapName) async {
    stopJoystick();
    final ok = await _exec(
      Cmd.saveMap,
      data: {'map_name': mapName.trim()},
      timeout: const Duration(seconds: 40),
      okToast: '地图 $mapName 保存成功',
    );
    if (ok) {
      await refreshMaps();
    }
  }

  Future<void> recordCurrentPoint({
    required String name,
    bool isHome = false,
    String note = '',
  }) async {
    final ok = await _exec(
      Cmd.recordPoint,
      data: {'name': name.trim(), 'note': note.trim(), 'is_home': isHome},
      okToast: '已记录当前点位',
    );
    if (ok) {
      await refreshCurrentMapData();
    }
  }

  Future<void> recordPointAt({
    required String name,
    required double x,
    required double y,
    double yaw = 0.0,
    bool isHome = false,
  }) async {
    final ok = await _exec(
      Cmd.recordPoint,
      data: {
        'name': name.trim(),
        'x': double.parse(x.toStringAsFixed(3)),
        'y': double.parse(y.toStringAsFixed(3)),
        'yaw': double.parse(yaw.toStringAsFixed(3)),
        'is_home': isHome,
      },
      okToast: '已在地图选点处创建点位',
    );
    if (ok) {
      await refreshCurrentMapData();
    }
  }

  Future<void> setHomePoint({
    String? pointId,
    bool useCurrentPose = false,
    double? x,
    double? y,
  }) async {
    final ok = await _exec(
      Cmd.setHome,
      data: {
        if (pointId != null) 'point_id': pointId,
        if (x != null && y != null) ...{
          'x': double.parse(x.toStringAsFixed(3)),
          'y': double.parse(y.toStringAsFixed(3)),
          'yaw': 0.0,
        },
        'use_current_pose': useCurrentPose,
      },
      okToast: '返航点已更新',
    );
    if (ok) {
      await refreshCurrentMapData();
    }
  }

  Future<void> deletePoint(String pointId) async {
    final ok = await _exec(
      Cmd.deletePoint,
      data: {'point_id': pointId},
      okToast: '点位已删除',
    );
    if (ok) {
      await refreshCurrentMapData();
    }
  }

  Future<void> deleteMap(String mapName) async {
    final ok = await _exec(
      Cmd.deleteMap,
      data: {'map_name': mapName},
      okToast: '已删除地图 $mapName',
    );
    if (ok) {
      await refreshMaps();
    }
  }

  Future<void> startNavigation(String mapName) async {
    stopJoystick();
    await _exec(
      Cmd.startNav,
      data: {'map_name': mapName},
      okToast: '正在加载地图 $mapName 并进行 3D 重定位',
      onSuccess: (d) {
        final m = d['map'];
        if (m is Map<String, dynamic>) {
          _handleMapFrame(MapFrameData.fromJson(m));
        }
      },
    );
  }

  Future<void> stopNavigation() async {
    stopJoystick();
    await _exec(Cmd.stopNav, okToast: '已退出导航模式');
  }

  Future<void> saveRoute({
    required String name,
    required List<String> pointIds,
    bool loop = true,
  }) async {
    final ok = await _exec(
      Cmd.saveRoute,
      data: {'name': name.trim(), 'point_ids': pointIds, 'loop': loop},
      okToast: '巡逻路线已保存',
    );
    if (ok) {
      await refreshCurrentMapData();
    }
  }

  Future<void> deleteRoute(String routeId) async {
    final ok = await _exec(
      Cmd.deleteRoute,
      data: {'route_id': routeId},
      okToast: '路线已删除',
    );
    if (ok) {
      await refreshCurrentMapData();
    }
  }

  Future<void> gotoPoint(String pointId) async {
    stopJoystick();
    await _exec(Cmd.gotoPoint, data: {'point_id': pointId}, okToast: '正在前往目标点');
  }

  Future<void> gotoCoordinate(
    double x,
    double y, {
    double yaw = 0.0,
    String name = '地图选点',
  }) async {
    stopJoystick();
    await _exec(
      Cmd.gotoPoint,
      data: {
        'x': double.parse(x.toStringAsFixed(3)),
        'y': double.parse(y.toStringAsFixed(3)),
        'yaw': double.parse(yaw.toStringAsFixed(3)),
        'name': name,
      },
      okToast: '正在前往地图选点 (${x.toStringAsFixed(1)}, ${y.toStringAsFixed(1)})',
    );
  }

  Future<void> startPatrol({
    String? routeId,
    List<String>? pointIds,
    bool loop = true,
  }) async {
    stopJoystick();
    await _exec(
      Cmd.startPatrol,
      data: {
        if (routeId != null) 'route_id': routeId,
        if (pointIds != null) 'point_ids': pointIds,
        'loop': loop,
      },
      okToast: '开始巡逻任务',
    );
  }

  Future<void> pausePatrol() async {
    await _exec(Cmd.pausePatrol, okToast: '巡逻已暂停');
  }

  Future<void> resumePatrol() async {
    stopJoystick();
    await _exec(Cmd.resumePatrol, okToast: '继续巡逻');
  }

  Future<void> stopTask() async {
    await _exec(Cmd.stopTask, okToast: '已停止当前任务');
  }

  Future<void> returnHome() async {
    stopJoystick();
    await _exec(Cmd.returnHome, okToast: '正在一键返航');
  }

  @override
  void dispose() {
    _disposed = true;
    _stopJoystickTimerOnly();
    _client.disconnect();
    _mapImage?.dispose();
    super.dispose();
  }
}
