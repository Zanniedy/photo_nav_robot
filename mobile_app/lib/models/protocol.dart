class Cmd {
  static const int getStatus = 100;
  static const int getDiagnostics = 101;
  static const int startMapping = 1001;
  static const int recordPoint = 1002;
  static const int deletePoint = 1003;
  static const int saveMap = 1004;
  static const int cancelMapping = 1005;
  static const int setHome = 1006;
  static const int teleopVel = 2001;
  static const int listMaps = 3000;
  static const int startNav = 3001;
  static const int stopNav = 3002;
  static const int getMapData = 3003;
  static const int saveRoute = 3004;
  static const int deleteRoute = 3005;
  static const int deleteMap = 3006;
  static const int setInitialPose = 3007;
  static const int saveTrack = 3008;
  static const int autoGenTrack = 3009;
  static const int setTrackMode = 3010;
  static const int startTrackRecord = 3011;
  static const int stopTrackRecord = 3012;
  static const int gotoPoint = 4001;
  static const int startPatrol = 4002;
  static const int pausePatrol = 4003;
  static const int resumePatrol = 4004;
  static const int stopTask = 4005;
  static const int returnHome = 4006;
  static const int interactionHeartbeat = 5001;
  static const int interactionDone = 5002;
  static const int setLed = 5003;
  static const int getInteractionStatus = 5004;
  static const int estop = 9001;
  static const int estopRelease = 9002;
}

class SysState {
  static const String idle = 'IDLE';
  static const String mapping = 'MAPPING';
  static const String savingMap = 'SAVING_MAP';
  static const String relocalizing = 'RELOCALIZING';
  static const String navReady = 'NAV_READY';
  static const String patrolling = 'PATROLLING';
  static const String patrolPaused = 'PATROL_PAUSED';
  static const String returningHome = 'RETURNING_HOME';
  static const String estopped = 'ESTOPPED';

  static String labelOf(String state) {
    switch (state) {
      case idle:
        return '空闲待命';
      case mapping:
        return '在线建图中';
      case savingMap:
        return '正在存图...';
      case relocalizing:
        return '3D重定位中...';
      case navReady:
        return '导航就绪';
      case patrolling:
        return '巡逻执行中';
      case patrolPaused:
        return '巡逻已暂停';
      case returningHome:
        return '正在返航';
      case estopped:
        return '急停锁死';
      default:
        return state;
    }
  }
}

class Pose2D {
  final double x;
  final double y;
  final double yaw;

  const Pose2D({required this.x, required this.y, required this.yaw});

  factory Pose2D.fromJson(Map<String, dynamic> json) {
    return Pose2D(
      x: (json['x'] as num?)?.toDouble() ?? 0.0,
      y: (json['y'] as num?)?.toDouble() ?? 0.0,
      yaw: (json['yaw'] as num?)?.toDouble() ?? 0.0,
    );
  }
}

class WayPoint {
  final String id;
  final String name;
  final double x;
  final double y;
  final double yaw;
  final String note;
  final bool isHome;

  const WayPoint({
    required this.id,
    required this.name,
    required this.x,
    required this.y,
    required this.yaw,
    this.note = '',
    this.isHome = false,
  });

  factory WayPoint.fromJson(Map<String, dynamic> json) {
    return WayPoint(
      id: (json['id'] as String?) ?? '',
      name: (json['name'] as String?) ?? '',
      x: (json['x'] as num?)?.toDouble() ?? 0.0,
      y: (json['y'] as num?)?.toDouble() ?? 0.0,
      yaw: (json['yaw'] as num?)?.toDouble() ?? 0.0,
      note: (json['note'] as String?) ?? '',
      isHome: (json['is_home'] as bool?) ?? false,
    );
  }
}

class PatrolRoute {
  final String id;
  final String name;
  final List<String> pointIds;
  final bool loop;

  const PatrolRoute({
    required this.id,
    required this.name,
    required this.pointIds,
    required this.loop,
  });

  factory PatrolRoute.fromJson(Map<String, dynamic> json) {
    final rawIds = (json['point_ids'] as List<dynamic>?) ?? const [];
    return PatrolRoute(
      id: (json['id'] as String?) ?? '',
      name: (json['name'] as String?) ?? '',
      pointIds: rawIds.map((e) => e.toString()).toList(),
      loop: (json['loop'] as bool?) ?? true,
    );
  }
}

class MapSummary {
  final String mapName;
  final int pointCount;
  final int routeCount;
  final bool hasHome;
  final bool has3dPackage;
  final double sizeMb;

  const MapSummary({
    required this.mapName,
    required this.pointCount,
    required this.routeCount,
    required this.hasHome,
    this.has3dPackage = false,
    this.sizeMb = 0.0,
  });

  factory MapSummary.fromJson(Map<String, dynamic> json) {
    return MapSummary(
      mapName: (json['map_name'] as String?) ?? '',
      pointCount: (json['point_count'] as num?)?.toInt() ?? 0,
      routeCount: (json['route_count'] as num?)?.toInt() ?? 0,
      hasHome: (json['has_home'] as bool?) ?? false,
      has3dPackage: (json['has_3d_package'] as bool?) ?? false,
      sizeMb: (json['size_mb'] as num?)?.toDouble() ?? 0.0,
    );
  }
}

class TaskProgress {
  final String kind;
  final String? routeId;
  final int currentIndex;
  final int total;
  final String targetPointId;
  final String targetName;
  final bool loop;
  final bool suspendedByLocalization;

  const TaskProgress({
    required this.kind,
    required this.routeId,
    required this.currentIndex,
    required this.total,
    required this.targetPointId,
    required this.targetName,
    required this.loop,
    required this.suspendedByLocalization,
  });

  factory TaskProgress.fromJson(Map<String, dynamic> json) {
    return TaskProgress(
      kind: (json['kind'] as String?) ?? '',
      routeId: json['route_id'] as String?,
      currentIndex: (json['current_index'] as num?)?.toInt() ?? 0,
      total: (json['total'] as num?)?.toInt() ?? 0,
      targetPointId: (json['target_point_id'] as String?) ?? '',
      targetName: (json['target_name'] as String?) ?? '',
      loop: (json['loop'] as bool?) ?? false,
      suspendedByLocalization:
          (json['suspended_by_localization'] as bool?) ?? false,
    );
  }
}

class TrackNodeData {
  final String id;
  final double x;
  final double y;

  const TrackNodeData({
    required this.id,
    required this.x,
    required this.y,
  });

  factory TrackNodeData.fromJson(Map<String, dynamic> json) {
    return TrackNodeData(
      id: (json['id'] as String?) ?? '',
      x: (json['x'] as num?)?.toDouble() ?? 0.0,
      y: (json['y'] as num?)?.toDouble() ?? 0.0,
    );
  }

  Map<String, dynamic> toJson() => {
        'id': id,
        'x': double.parse(x.toStringAsFixed(3)),
        'y': double.parse(y.toStringAsFixed(3)),
      };
}

class TrackEdgeData {
  final String u;
  final String v;

  const TrackEdgeData({required this.u, required this.v});

  factory TrackEdgeData.fromJson(Map<String, dynamic> json) {
    return TrackEdgeData(
      u: (json['u'] as String?) ?? '',
      v: (json['v'] as String?) ?? '',
    );
  }

  Map<String, dynamic> toJson() => {'u': u, 'v': v};
}

class TrackSkeletonData {
  final bool enabled;
  final double corridorHalfWidth;
  final List<TrackNodeData> nodes;
  final List<TrackEdgeData> edges;

  const TrackSkeletonData({
    this.enabled = true,
    this.corridorHalfWidth = 0.75,
    this.nodes = const [],
    this.edges = const [],
  });

  bool get isEmpty => nodes.isEmpty;
  bool get hasEdges => edges.isNotEmpty;

  factory TrackSkeletonData.fromJson(Map<String, dynamic>? json) {
    if (json == null) return const TrackSkeletonData();
    final rawNodes = (json['nodes'] as List<dynamic>?) ?? const [];
    final rawEdges = (json['edges'] as List<dynamic>?) ?? const [];
    return TrackSkeletonData(
      enabled: (json['enabled'] as bool?) ?? true,
      corridorHalfWidth:
          (json['corridor_half_width'] as num?)?.toDouble() ?? 0.75,
      nodes: rawNodes
          .whereType<Map<String, dynamic>>()
          .map(TrackNodeData.fromJson)
          .toList(),
      edges: rawEdges
          .whereType<Map<String, dynamic>>()
          .map(TrackEdgeData.fromJson)
          .toList(),
    );
  }
}

class RobotStatus {
  final String state;
  final String? mapName;
  final Pose2D? pose;
  final bool localized;
  final int batteryPct;
  final bool estopped;
  final TaskProgress? task;
  final bool trackMode;
  final bool trackRecording;
  final List<List<double>> trackRecordPoints;

  const RobotStatus({
    this.state = SysState.idle,
    this.mapName,
    this.pose,
    this.localized = false,
    this.batteryPct = 100,
    this.estopped = false,
    this.task,
    this.trackMode = true,
    this.trackRecording = false,
    this.trackRecordPoints = const [],
  });

  factory RobotStatus.fromJson(Map<String, dynamic> json) {
    final poseRaw = json['pose'];
    final taskRaw = json['task'];
    final recRaw = (json['track_record_points'] as List<dynamic>?) ?? const [];
    final recPts = <List<double>>[];
    for (final item in recRaw) {
      if (item is List && item.length >= 2) {
        final x = (item[0] as num?)?.toDouble();
        final y = (item[1] as num?)?.toDouble();
        if (x != null && y != null) {
          recPts.add([x, y]);
        }
      }
    }
    return RobotStatus(
      state: (json['state'] as String?) ?? SysState.idle,
      mapName: json['map_name'] as String?,
      pose: poseRaw is Map<String, dynamic> ? Pose2D.fromJson(poseRaw) : null,
      localized: (json['localized'] as bool?) ?? false,
      batteryPct: (json['battery_pct'] as num?)?.toInt() ?? 100,
      estopped: (json['estopped'] as bool?) ?? false,
      task: taskRaw is Map<String, dynamic>
          ? TaskProgress.fromJson(taskRaw)
          : null,
      trackMode: (json['track_mode'] as bool?) ?? true,
      trackRecording: (json['track_recording'] as bool?) ?? false,
      trackRecordPoints: recPts,
    );
  }
}

class MapFrameData {
  final String mapName;
  final int width;
  final int height;
  final double resolution;
  final Pose2D origin;
  final String dataB64;
  final List<WayPoint> points;
  final String? homePointId;
  final List<PatrolRoute> routes;
  final TrackSkeletonData track;

  const MapFrameData({
    required this.mapName,
    required this.width,
    required this.height,
    required this.resolution,
    required this.origin,
    required this.dataB64,
    required this.points,
    required this.homePointId,
    required this.routes,
    this.track = const TrackSkeletonData(),
  });

  factory MapFrameData.fromJson(Map<String, dynamic> json) {
    final ptsRaw = (json['points'] as List<dynamic>?) ?? const [];
    final routesRaw = (json['routes'] as List<dynamic>?) ?? const [];
    final origRaw =
        (json['origin'] as Map<String, dynamic>?) ?? const <String, dynamic>{};
    final trackRaw = json['track'];
    return MapFrameData(
      mapName: (json['map_name'] as String?) ?? '',
      width: (json['width'] as num?)?.toInt() ?? 0,
      height: (json['height'] as num?)?.toInt() ?? 0,
      resolution: (json['resolution'] as num?)?.toDouble() ?? 0.05,
      origin: Pose2D.fromJson(origRaw),
      dataB64: (json['data_b64'] as String?) ?? '',
      points: ptsRaw
          .whereType<Map<String, dynamic>>()
          .map(WayPoint.fromJson)
          .toList(),
      homePointId: json['home_point_id'] as String?,
      routes: routesRaw
          .whereType<Map<String, dynamic>>()
          .map(PatrolRoute.fromJson)
          .toList(),
      track: TrackSkeletonData.fromJson(
        trackRaw is Map<String, dynamic> ? trackRaw : null,
      ),
    );
  }
}

class CommandReply {
  final int cmd;
  final String? reqId;
  final bool ok;
  final String code;
  final String msg;
  final Map<String, dynamic> data;

  const CommandReply({
    required this.cmd,
    required this.reqId,
    required this.ok,
    required this.code,
    required this.msg,
    required this.data,
  });

  factory CommandReply.fromJson(Map<String, dynamic> json) {
    return CommandReply(
      cmd: (json['cmd'] as num?)?.toInt() ?? 0,
      reqId: json['req_id'] as String?,
      ok: (json['ok'] as bool?) ?? false,
      code: (json['code'] as String?) ?? 'INTERNAL_ERROR',
      msg: (json['msg'] as String?) ?? '',
      data: (json['data'] as Map<String, dynamic>?) ?? const <String, dynamic>{},
    );
  }
}

class ModuleHealth {
  final String id;
  final String name;
  final String status; // 'ok' | 'warn' | 'error' | 'idle'
  final double? hz;
  final String detail;

  const ModuleHealth({
    required this.id,
    required this.name,
    required this.status,
    required this.detail,
    this.hz,
  });

  factory ModuleHealth.fromJson(Map<String, dynamic> json) {
    final rawHz = json['hz'];
    return ModuleHealth(
      id: (json['id'] as String?) ?? '',
      name: (json['name'] as String?) ?? '',
      status: (json['status'] as String?) ?? 'idle',
      hz: rawHz is num ? rawHz.toDouble() : null,
      detail: (json['detail'] as String?) ?? '',
    );
  }
}

class DiagnosticsSnapshot {
  final double ts;
  final String overall; // 'ok' | 'warn' | 'error'
  final String summary;
  final List<ModuleHealth> modules;

  const DiagnosticsSnapshot({
    required this.ts,
    required this.overall,
    required this.summary,
    required this.modules,
  });

  int get errorCount => modules.where((m) => m.status == 'error').length;
  int get warnCount => modules.where((m) => m.status == 'warn').length;

  factory DiagnosticsSnapshot.fromJson(Map<String, dynamic> json) {
    final rawMods = (json['modules'] as List<dynamic>?) ?? const [];
    return DiagnosticsSnapshot(
      ts: (json['ts'] as num?)?.toDouble() ?? 0.0,
      overall: (json['overall'] as String?) ?? 'ok',
      summary: (json['summary'] as String?) ?? '',
      modules: rawMods
          .whereType<Map<String, dynamic>>()
          .map(ModuleHealth.fromJson)
          .toList(),
    );
  }
}

class PlanPoint {
  final double x;
  final double y;

  const PlanPoint(this.x, this.y);
}

class PlanPathsData {
  final List<PlanPoint> globalPath;
  final List<PlanPoint> localPath;

  const PlanPathsData({
    this.globalPath = const [],
    this.localPath = const [],
  });

  bool get isEmpty => globalPath.isEmpty && localPath.isEmpty;

  static List<PlanPoint> _parseList(dynamic raw) {
    if (raw is! List) return const [];
    final out = <PlanPoint>[];
    for (final item in raw) {
      if (item is List && item.length >= 2 && item[0] is num && item[1] is num) {
        out.add(PlanPoint((item[0] as num).toDouble(), (item[1] as num).toDouble()));
      }
    }
    return out;
  }

  factory PlanPathsData.fromJson(Map<String, dynamic> json) {
    return PlanPathsData(
      globalPath: _parseList(json['global']),
      localPath: _parseList(json['local']),
    );
  }
}
