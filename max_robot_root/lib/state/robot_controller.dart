import 'dart:async';
import 'dart:math' as math;
import 'dart:ui' as ui;

import 'package:flutter/foundation.dart';

import '../models/grid_decoder.dart';
import '../models/protocol.dart';
import '../services/gateway_client.dart';
import '../services/ota_updater.dart';

class RobotController extends ChangeNotifier {
  final double maxVx;
  final double maxWz;
  final double fineMaxVx;
  final double fineMaxWz;
  final double fineMovingMaxWz;
  final double movingMaxWz;
  late final GatewayClient _client;

  String _hostIp = '192.168.10.42';
  int _port = 8765;
  bool _connected = false;
  bool _manualTeleopOverlay = true;
  bool _fineControlMode = false;
  bool _rawOpenLoopMode = false;
  bool _disposed = false;

  RobotStatus _status = const RobotStatus();
  DiagnosticsSnapshot? _diagnostics;
  DateTime? _diagnosticsUpdatedAt;
  PlanPathsData _planPaths = const PlanPathsData();
  MapFrameData? _mapData;
  ui.Image? _mapImage;
  List<MapSummary> _savedMaps = const [];
  OtaVersionInfo? _otaInfo;
  Pose2D? _lastInitialPose;
  String? _lastToast;

  Timer? _teleopTimer;
  double _rawThrottle = 0.0;
  double _rawSteer = 0.0;
  double _joyVx = 0.0;
  double _joyWz = 0.0;

  RobotController({
    this.maxVx = 1.20,
    this.maxWz = 2.00,
    this.fineMaxVx = 0.40,
    this.fineMaxWz = 0.80,
    this.fineMovingMaxWz = 1.20,
    this.movingMaxWz = 2.50,
    SocketConnector? connector,
    bool decodeImages = true,
  })  : _decodeImages = decodeImages,
        // 个人调试版禁止自动覆盖安装正式版 Max_robot.apk
        _enableAutoOtaCheck = false {
    _client = GatewayClient(
      connector: connector,
      onStatus: _handleStatus,
      onDiagnostics: _handleDiagnostics,
      onPath: _handlePathFrame,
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
  DiagnosticsSnapshot? get diagnostics => _diagnostics;
  DateTime? get diagnosticsUpdatedAt => _diagnosticsUpdatedAt;
  PlanPathsData get planPaths => _planPaths;
  MapFrameData? get mapData => _mapData;
  ui.Image? get mapImage => _mapImage;
  List<MapSummary> get savedMaps => _savedMaps;
  OtaVersionInfo? get otaInfo => _otaInfo;
  Pose2D? get lastInitialPose => _lastInitialPose;

  bool get manualTeleopOverlay => _manualTeleopOverlay;
  bool get fineControlMode => _fineControlMode;

  bool get canSetInitialPose {
    final s = _status.state;
    return _connected &&
        !_status.estopped &&
        (s == SysState.relocalizing ||
            s == SysState.navReady ||
            s == SysState.patrolPaused);
  }

  /// 当前可直接在地图上选点标点/管理点位的目标地图（建图时为草稿，其余为活动或正在预览的车端地图）
  String? get editableMapName {
    if (_status.state == SysState.mapping) return null;
    final active = _status.mapName;
    if (active != null && active.isNotEmpty) return active;
    final preview = _mapData?.mapName;
    if (preview != null && preview.isNotEmpty && preview != '_live_mapping') {
      return preview;
    }
    return null;
  }

  bool get canMarkPointsOnMap {
    if (!_connected || _status.estopped) return false;
    final s = _status.state;
    if (s == SysState.mapping) return _mapData != null;
    if (s == SysState.idle ||
        s == SysState.relocalizing ||
        s == SysState.navReady ||
        s == SysState.patrolPaused) {
      return editableMapName != null && _mapData != null;
    }
    return false;
  }

  bool get canEditTrack {
    if (!_connected || _status.estopped) return false;
    final s = _status.state;
    if (s == SysState.mapping || s == SysState.savingMap) return false;
    return editableMapName != null && _mapData != null;
  }

  bool get canRecordTrack {
    if (!_connected || _status.estopped || !_status.localized) return false;
    final s = _status.state;
    return (s == SysState.navReady || s == SysState.patrolPaused) &&
        editableMapName != null;
  }

  bool get trackMode => _status.trackMode;
  bool get trackRecording => _status.trackRecording;
  List<List<double>> get trackRecordPoints => _status.trackRecordPoints;
  TrackSkeletonData get currentTrack =>
      _mapData?.track ?? const TrackSkeletonData();

  bool get canTeleop {
    final s = _status.state;
    return _connected &&
        !_status.estopped &&
        (s == SysState.idle ||
            s == SysState.mapping ||
            s == SysState.relocalizing ||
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

  bool get rawOpenLoopMode => _rawOpenLoopMode;

  void toggleFineControl() {
    _fineControlMode = !_fineControlMode;
    if (_rawThrottle != 0.0 || _rawSteer != 0.0) {
      _recomputeTeleopFromRaw();
      _syncTeleopLoop();
    }
    _safeNotify();
  }

  void toggleRawOpenLoopMode() {
    stopJoystick();
    _rawOpenLoopMode = !_rawOpenLoopMode;
    _pushToast(_rawOpenLoopMode ? '已切至开环直通 u ∈ [-1, 1]' : '已切回速度指令模式（放开限速）');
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
      _diagnostics = null;
      _diagnosticsUpdatedAt = null;
      _planPaths = const PlanPathsData();
    }
    _safeNotify();
  }

  void _handleDiagnostics(DiagnosticsSnapshot next) {
    if (_disposed) return;
    _diagnostics = next;
    _diagnosticsUpdatedAt = DateTime.now();
    _safeNotify();
  }

  void _handlePathFrame(PlanPathsData next) {
    if (_disposed) return;
    _planPaths = next;
    _safeNotify();
  }

  Future<void> refreshDiagnostics() async {
    if (!_connected) return;
    final reply = await _client.sendCommand(
      Cmd.getDiagnostics,
      timeout: const Duration(seconds: 5),
    );
    if (!_disposed && reply.ok && reply.data.isNotEmpty) {
      _diagnostics = DiagnosticsSnapshot.fromJson(reply.data);
      _diagnosticsUpdatedAt = DateTime.now();
      _safeNotify();
    }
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
    if (next.localized || next.state == SysState.idle) {
      _lastInitialPose = null;
    }
    if (prevState != next.state && next.state == SysState.idle) {
      _planPaths = const PlanPathsData();
      refreshMaps();
    }
    // 多设备接入同步：新设备连上正在建图/重定位/导航中的机器人时，自动拉取当前车端地图与标点数据
    if (_connected) {
      if (next.mapName != null &&
          next.mapName!.isNotEmpty &&
          _mapData?.mapName != next.mapName) {
        refreshCurrentMapData(mapName: next.mapName);
      } else if (next.state == SysState.mapping && _mapData == null) {
        refreshCurrentMapData();
      }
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
      case 'data_synced':
        refreshMaps();
        final changedMap = payload['map_name'] as String?;
        final curMap = _status.mapName ?? _mapData?.mapName;
        if (changedMap != null && changedMap.isNotEmpty) {
          if (changedMap == '_live_mapping' && _status.state == SysState.mapping) {
            refreshCurrentMapData();
          } else if (changedMap == curMap) {
            if (payload['reason'] == 'delete_map') {
              _mapData = null;
              _mapImage?.dispose();
              _mapImage = null;
              _safeNotify();
            } else {
              refreshCurrentMapData(mapName: changedMap);
            }
          }
        }
        break;
    }
  }

  // ── 15Hz 双摇杆独立混控通道（左手油门前后 Vx + 右手方向转向 Wz，带三次方慢速精控曲线）──

  static double _applyFineCurve(double raw, {double deadzone = 0.08}) {
    final absVal = raw.abs().clamp(0.0, 1.0);
    if (absVal < deadzone) return 0.0;
    final s = (absVal - deadzone) / (1.0 - deadzone);
    final curved = 0.25 * s + 0.75 * s * s * s;
    return raw >= 0.0 ? curved : -curved;
  }

  void _recomputeTeleopFromRaw() {
    if (_rawOpenLoopMode) {
      // 开环直通模式：摇杆线性映射到原始 MCU 摇杆量 u_vy, u_wz ∈ [-1.0, 1.0]
      _joyVx = _rawThrottle.abs() < 0.05 ? 0.0 : _rawThrottle.clamp(-1.0, 1.0);
      _joyWz = _rawSteer.abs() < 0.05 ? 0.0 : _rawSteer.clamp(-1.0, 1.0);
      return;
    }
    final curMaxVx = _fineControlMode ? fineMaxVx : maxVx;
    final staticMaxWz = _fineControlMode ? fineMaxWz : maxWz;
    final moveMaxWz = _fineControlMode ? fineMovingMaxWz : movingMaxWz;
    _joyVx = _applyFineCurve(_rawThrottle) * curMaxVx;

    final absS = _rawSteer.abs().clamp(0.0, 1.0);
    if (absS < 0.08) {
      _joyWz = 0.0;
    } else {
      final s = (absS - 0.08) / 0.92;
      final curve = 0.35 * s + 0.65 * s * s * s;
      final moving = (_joyVx.abs() / 0.10).clamp(0.0, 1.0);
      final staticFloor = math.min(0.13, staticMaxWz);
      final movingFloor = _fineControlMode ? 0.44 : 0.46;
      final floorWz = staticFloor + (movingFloor - staticFloor) * moving;
      final peakWz = staticMaxWz + (moveMaxWz - staticMaxWz) * moving;
      final mag = floorWz + (peakWz - floorWz) * curve;
      _joyWz = _rawSteer >= 0.0 ? mag : -mag;
    }
  }

  void _syncTeleopLoop() {
    if (!canTeleop) {
      stopJoystick();
      return;
    }
    if (_joyVx.abs() < 0.004 && _joyWz.abs() < 0.004) {
      stopJoystick();
      return;
    }
    _client.sendTeleop(_joyVx, _joyWz, rootDebug: true, rawU: _rawOpenLoopMode);
    _teleopTimer ??= Timer.periodic(const Duration(milliseconds: 66), (_) {
      if (!canTeleop) {
        stopJoystick();
        return;
      }
      _client.sendTeleop(_joyVx, _joyWz, rootDebug: true, rawU: _rawOpenLoopMode);
    });
  }

  /// 左手圆盘摇杆：前后移动（normY < 0 向前推 -> vx > 0）
  void updateLeftThrottle(double normY) {
    if (!canTeleop) {
      stopJoystick();
      return;
    }
    _rawThrottle = (-normY).clamp(-1.0, 1.0);
    _recomputeTeleopFromRaw();
    _syncTeleopLoop();
  }

  void releaseLeftThrottle() {
    final hadVx = _joyVx.abs() >= 0.004;
    _rawThrottle = 0.0;
    _recomputeTeleopFromRaw();
    if (_joyWz.abs() >= 0.004 && canTeleop) {
      _client.sendTeleop(0.0, _joyWz, rootDebug: true, rawU: _rawOpenLoopMode);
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
    _rawSteer = (-normX).clamp(-1.0, 1.0);
    _recomputeTeleopFromRaw();
    _syncTeleopLoop();
  }

  void releaseRightSteering() {
    final hadWz = _joyWz.abs() >= 0.004;
    _rawSteer = 0.0;
    _recomputeTeleopFromRaw();
    if (_joyVx.abs() >= 0.004 && canTeleop) {
      _client.sendTeleop(_joyVx, 0.0, rootDebug: true, rawU: _rawOpenLoopMode);
    } else if (hadWz || _teleopTimer != null) {
      stopJoystick();
    }
  }

  void updateJoystick(double normX, double normY) {
    if (!canTeleop) {
      stopJoystick();
      return;
    }
    _rawThrottle = (-normY).clamp(-1.0, 1.0);
    _rawSteer = (-normX).clamp(-1.0, 1.0);
    _recomputeTeleopFromRaw();
    _syncTeleopLoop();
  }

  void _stopJoystickTimerOnly() {
    _teleopTimer?.cancel();
    _teleopTimer = null;
    _rawThrottle = 0.0;
    _rawSteer = 0.0;
    _joyVx = 0.0;
    _joyWz = 0.0;
  }

  void stopJoystick() {
    final wasActive = _teleopTimer != null || _joyVx != 0.0 || _joyWz != 0.0;
    _stopJoystickTimerOnly();
    if (wasActive && _connected) {
      _client.sendTeleop(0.0, 0.0, rootDebug: true, rawU: _rawOpenLoopMode);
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
    final target = mapName ?? editableMapName;
    await _exec(
      Cmd.getMapData,
      data: target != null ? {'map_name': target} : const {},
      onSuccess: (d) {
        _handleMapFrame(MapFrameData.fromJson(d));
      },
    );
  }

  Future<void> previewMap(String mapName) async {
    await _exec(
      Cmd.getMapData,
      data: {'map_name': mapName},
      okToast: '已载入车端地图 $mapName，可直接点选标点或设置返航点',
      onSuccess: (d) {
        _handleMapFrame(MapFrameData.fromJson(d));
      },
    );
  }

  Future<void> syncAllData() async {
    await refreshMaps();
    final target = editableMapName;
    if (_status.state == SysState.mapping) {
      await refreshCurrentMapData();
    } else if (target != null) {
      await refreshCurrentMapData(mapName: target);
    }
    _pushToast('已与车端同步全部地图、点位与路线 (${_savedMaps.length} 张地图)');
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
    final targetMap = editableMapName;
    final ok = await _exec(
      Cmd.recordPoint,
      data: {
        if (targetMap != null) 'map_name': targetMap,
        'name': name.trim(),
        'x': double.parse(x.toStringAsFixed(3)),
        'y': double.parse(y.toStringAsFixed(3)),
        'yaw': double.parse(yaw.toStringAsFixed(3)),
        'is_home': isHome,
      },
      okToast: '已在地图选点处保存点位并同步至车端',
    );
    if (ok) {
      await refreshCurrentMapData(mapName: targetMap);
      await refreshMaps();
    }
  }

  Future<void> setHomePoint({
    String? pointId,
    bool useCurrentPose = false,
    double? x,
    double? y,
  }) async {
    final targetMap = editableMapName;
    final ok = await _exec(
      Cmd.setHome,
      data: {
        if (targetMap != null) 'map_name': targetMap,
        if (pointId != null) 'point_id': pointId,
        if (x != null && y != null) ...{
          'x': double.parse(x.toStringAsFixed(3)),
          'y': double.parse(y.toStringAsFixed(3)),
          'yaw': 0.0,
        },
        'use_current_pose': useCurrentPose,
      },
      okToast: '返航点已更新并同步至车端',
    );
    if (ok) {
      await refreshCurrentMapData(mapName: targetMap);
      await refreshMaps();
    }
  }

  Future<void> deletePoint(String pointId) async {
    final targetMap = editableMapName;
    final ok = await _exec(
      Cmd.deletePoint,
      data: {
        if (targetMap != null) 'map_name': targetMap,
        'point_id': pointId,
      },
      okToast: '点位已删除',
    );
    if (ok) {
      await refreshCurrentMapData(mapName: targetMap);
      await refreshMaps();
    }
  }

  Future<void> deleteMap(String mapName) async {
    double freedMb = 0.0;
    int removedFiles = 0;
    final ok = await _exec(
      Cmd.deleteMap,
      data: {'map_name': mapName},
      onSuccess: (d) {
        freedMb = (d['freed_mb'] as num?)?.toDouble() ?? 0.0;
        removedFiles = (d['removed_files'] as num?)?.toInt() ?? 0;
      },
    );
    if (ok) {
      if (_mapData?.mapName == mapName) {
        _mapData = null;
        _mapImage?.dispose();
        _mapImage = null;
        _safeNotify();
      }
      final detail = freedMb > 0
          ? '已同步删除板端地图 $mapName（清理 $removedFiles 个文件，释放 ${freedMb.toStringAsFixed(1)} MB）'
          : '已同步删除板端地图资源 $mapName';
      _pushToast(detail);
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

  Future<void> setTrackMode(bool enabled, {double? corridorHalfWidth}) async {
    final targetMap = editableMapName;
    final ok = await _exec(
      Cmd.setTrackMode,
      data: {
        if (targetMap != null) 'map_name': targetMap,
        'enabled': enabled,
        if (corridorHalfWidth != null)
          'corridor_half_width': double.parse(corridorHalfWidth.toStringAsFixed(2)),
      },
      okToast: enabled ? '已开启轨道强吸附模式（遇障小幅绕回）' : '已切换为自由规划模式',
    );
    if (ok && targetMap != null) {
      await refreshCurrentMapData(mapName: targetMap);
    }
  }

  Future<void> autoGenerateTrack({double spacing = 0.75}) async {
    final targetMap = editableMapName;
    if (targetMap == null) return;
    final ok = await _exec(
      Cmd.autoGenTrack,
      data: {'map_name': targetMap, 'spacing': spacing},
      okToast: '已根据建图轨迹自动生成先验轨道骨架',
    );
    if (ok) {
      await refreshCurrentMapData(mapName: targetMap);
    }
  }

  Future<bool> saveTrack(
    List<TrackNodeData> nodes,
    List<TrackEdgeData> edges, {
    bool? enabled,
    double? corridorHalfWidth,
  }) async {
    final targetMap = editableMapName;
    if (targetMap == null) return false;
    final ok = await _exec(
      Cmd.saveTrack,
      data: {
        'map_name': targetMap,
        'nodes': nodes.map((n) => n.toJson()).toList(),
        'edges': edges.map((e) => e.toJson()).toList(),
        if (enabled != null) 'enabled': enabled,
        if (corridorHalfWidth != null)
          'corridor_half_width': double.parse(corridorHalfWidth.toStringAsFixed(2)),
      },
      okToast: '轨道骨架已保存并热加载到规划器 (${nodes.length}节点/${edges.length}边)',
    );
    if (ok) {
      await refreshCurrentMapData(mapName: targetMap);
    }
    return ok;
  }

  Future<void> startTrackRecord() async {
    await _exec(
      Cmd.startTrackRecord,
      okToast: '开始录轨：请用双摇杆操控或手推机器人沿理想路线行进',
    );
  }

  Future<void> stopTrackRecord({
    required bool save,
    bool replace = false,
  }) async {
    final targetMap = editableMapName;
    final ok = await _exec(
      Cmd.stopTrackRecord,
      data: {
        if (targetMap != null) 'map_name': targetMap,
        'save': save,
        'replace': replace,
      },
      okToast: save
          ? (replace ? '已用录制轨迹替换轨道骨架' : '已将录制轨迹无缝拼接进轨道骨架')
          : '已放弃本次录轨',
    );
    if (ok && save && targetMap != null) {
      await refreshCurrentMapData(mapName: targetMap);
    }
  }

  Future<void> stopNavigation() async {
    stopJoystick();
    _lastInitialPose = null;
    await _exec(Cmd.stopNav, okToast: '已退出导航模式');
  }

  Future<bool> setInitialPose(double x, double y, double yaw) async {
    stopJoystick();
    final deg = (yaw * 180.0 / math.pi).round();
    final ok = await _exec(
      Cmd.setInitialPose,
      data: {
        'x': double.parse(x.toStringAsFixed(3)),
        'y': double.parse(y.toStringAsFixed(3)),
        'yaw': double.parse(yaw.toStringAsFixed(4)),
      },
      okToast:
          '已下发初始位姿 (${x.toStringAsFixed(2)}, ${y.toStringAsFixed(2)}, $deg°)，正在 3D 精配准...',
      onSuccess: (_) {
        _lastInitialPose = Pose2D(x: x, y: y, yaw: yaw);
        _safeNotify();
      },
    );
    return ok;
  }

  Future<void> saveRoute({
    required String name,
    required List<String> pointIds,
    bool loop = true,
  }) async {
    final targetMap = editableMapName;
    final ok = await _exec(
      Cmd.saveRoute,
      data: {
        if (targetMap != null) 'map_name': targetMap,
        'name': name.trim(),
        'point_ids': pointIds,
        'loop': loop,
      },
      okToast: '巡逻路线已保存并同步至车端',
    );
    if (ok) {
      await refreshCurrentMapData(mapName: targetMap);
      await refreshMaps();
    }
  }

  Future<void> deleteRoute(String routeId) async {
    final targetMap = editableMapName;
    final ok = await _exec(
      Cmd.deleteRoute,
      data: {
        if (targetMap != null) 'map_name': targetMap,
        'route_id': routeId,
      },
      okToast: '路线已删除',
    );
    if (ok) {
      await refreshCurrentMapData(mapName: targetMap);
      await refreshMaps();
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
