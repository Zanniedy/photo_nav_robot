import 'dart:math' as math;
import 'dart:ui' as ui;

import 'package:flutter/material.dart';

import '../../models/grid_decoder.dart';
import '../../models/protocol.dart';

class MapCanvas extends StatefulWidget {
  final MapFrameData? mapData;
  final ui.Image? mapImage;
  final Pose2D? robotPose;
  final PlanPathsData? planPaths;
  final String? activeTargetId;
  final bool initialPoseMode;
  final bool markPointMode;
  final bool trackModeEnabled;
  final bool trackEditMode;
  final TrackSkeletonData? trackOverride;
  final String? selectedTrackNodeId;
  final bool trackRecording;
  final List<List<double>> trackRecordPoints;
  final Pose2D? pendingInitialPose;
  final void Function(WayPoint point)? onPointTap;
  final void Function(double worldX, double worldY)? onMapLongPress;
  final void Function(double worldX, double worldY)? onMapTapToMark;
  final void Function(double worldX, double worldY)? onTrackTapWorld;
  final void Function(String nodeId)? onTrackNodeTap;
  final void Function(String uId, String vId, double worldX, double worldY)?
      onTrackEdgeTap;
  final void Function(String nodeId)? onTrackNodeDragStart;
  final void Function(String nodeId, double worldX, double worldY)?
      onTrackNodeMoved;
  final void Function(double worldX, double worldY, double yaw)?
      onInitialPosePicked;
  final VoidCallback? onCancelInitialPoseMode;
  final VoidCallback? onCancelMarkPointMode;

  const MapCanvas({
    super.key,
    required this.mapData,
    required this.mapImage,
    required this.robotPose,
    this.planPaths,
    this.activeTargetId,
    this.initialPoseMode = false,
    this.markPointMode = false,
    this.trackModeEnabled = true,
    this.trackEditMode = false,
    this.trackOverride,
    this.selectedTrackNodeId,
    this.trackRecording = false,
    this.trackRecordPoints = const [],
    this.pendingInitialPose,
    this.onPointTap,
    this.onMapLongPress,
    this.onMapTapToMark,
    this.onTrackTapWorld,
    this.onTrackNodeTap,
    this.onTrackEdgeTap,
    this.onTrackNodeDragStart,
    this.onTrackNodeMoved,
    this.onInitialPosePicked,
    this.onCancelInitialPoseMode,
    this.onCancelMarkPointMode,
  });

  @override
  State<MapCanvas> createState() => _MapCanvasState();
}

class _MapCanvasState extends State<MapCanvas> {
  static const double _minPpm = 12.0;
  static const double _maxPpm = 220.0;

  bool _followRobot = true;
  double _pixelsPerMeter = 52.0;
  double _freeCamX = 0.0;
  double _freeCamY = 0.0;

  double _scaleStartPpm = 52.0;
  Offset? _lastFocalPoint;

  // RViz 风格“2D Pose Estimate”按住拖动朝向箭头状态
  Offset? _dragInitStartScreen;
  Offset? _dragInitCurrentScreen;
  bool _dragInitCancelledByZoom = false;

  // 轨道编辑模式：单指直接按住节点拖拽微调位置
  String? _draggingTrackNodeId;
  bool _draggingTrackNodeNotified = false;

  @override
  void didUpdateWidget(covariant MapCanvas oldWidget) {
    super.didUpdateWidget(oldWidget);
    if (!oldWidget.initialPoseMode && widget.initialPoseMode) {
      // 进入设初值模式时冻结当前视角，防止重定位噪点拉扯画布
      if (_followRobot) {
        _freeCamX = widget.robotPose?.x ?? 0.0;
        _freeCamY = widget.robotPose?.y ?? 0.0;
        _followRobot = false;
      }
      _dragInitStartScreen = null;
      _dragInitCurrentScreen = null;
      _dragInitCancelledByZoom = false;
    } else if (oldWidget.initialPoseMode && !widget.initialPoseMode) {
      _dragInitStartScreen = null;
      _dragInitCurrentScreen = null;
      _dragInitCancelledByZoom = false;
    }
  }

  double get _effectiveCamX =>
      _followRobot ? (widget.robotPose?.x ?? 0.0) : _freeCamX;
  double get _effectiveCamY =>
      _followRobot ? (widget.robotPose?.y ?? 0.0) : _freeCamY;

  MapViewport get _viewport => MapViewport(
        centerX: _effectiveCamX,
        centerY: _effectiveCamY,
        pixelsPerMeter: _pixelsPerMeter,
      );

  void _zoomBy(double factor) {
    setState(() {
      _pixelsPerMeter = (_pixelsPerMeter * factor).clamp(_minPpm, _maxPpm);
    });
  }

  void _lockFollowCenter() {
    setState(() {
      _followRobot = true;
    });
  }

  String? _hitTestTrackNode(Offset local, Size canvasSize, {double maxPx = 24.0}) {
    final track = widget.trackOverride ?? widget.mapData?.track;
    if (track == null || track.nodes.isEmpty) return null;
    final vp = _viewport;
    String? nearestId;
    double bestDist = maxPx;
    for (final nd in track.nodes) {
      final sp = vp.worldToScreen(nd.x, nd.y, canvasSize);
      final d = (sp - local).distance;
      if (d < bestDist) {
        bestDist = d;
        nearestId = nd.id;
      }
    }
    return nearestId;
  }

  ({String u, String v, Offset projScreen})? _hitTestTrackEdge(
    Offset local,
    Size canvasSize, {
    double maxPx = 18.0,
  }) {
    final track = widget.trackOverride ?? widget.mapData?.track;
    if (track == null || track.edges.isEmpty) return null;
    final nodeMap = {for (final n in track.nodes) n.id: n};
    final vp = _viewport;
    ({String u, String v, Offset projScreen})? best;
    double bestDist = maxPx;
    for (final e in track.edges) {
      final nu = nodeMap[e.u];
      final nv = nodeMap[e.v];
      if (nu == null || nv == null) continue;
      final su = vp.worldToScreen(nu.x, nu.y, canvasSize);
      final sv = vp.worldToScreen(nv.x, nv.y, canvasSize);
      final seg = sv - su;
      final len2 = seg.dx * seg.dx + seg.dy * seg.dy;
      if (len2 < 1e-3) continue;
      final t = ((local.dx - su.dx) * seg.dx + (local.dy - su.dy) * seg.dy) / len2;
      if (t <= 0.08 || t >= 0.92) continue;
      final proj = Offset(su.dx + t * seg.dx, su.dy + t * seg.dy);
      final d = (local - proj).distance;
      if (d < bestDist) {
        bestDist = d;
        best = (u: e.u, v: e.v, projScreen: proj);
      }
    }
    return best;
  }

  void _onScaleStart(ScaleStartDetails details, Size canvasSize) {
    _scaleStartPpm = _pixelsPerMeter;
    _lastFocalPoint = details.localFocalPoint;
    _draggingTrackNodeId = null;
    _draggingTrackNodeNotified = false;
    if (widget.initialPoseMode) {
      setState(() {
        if (details.pointerCount == 1) {
          _dragInitStartScreen = details.localFocalPoint;
          _dragInitCurrentScreen = details.localFocalPoint;
          _dragInitCancelledByZoom = false;
        } else {
          _dragInitStartScreen = null;
          _dragInitCurrentScreen = null;
          _dragInitCancelledByZoom = true;
        }
      });
    } else if (widget.trackEditMode && details.pointerCount == 1) {
      final hitNode = _hitTestTrackNode(details.localFocalPoint, canvasSize);
      if (hitNode != null) {
        _draggingTrackNodeId = hitNode;
      }
    }
  }

  void _onScaleUpdate(ScaleUpdateDetails details, Size canvasSize) {
    setState(() {
      if (details.pointerCount >= 2 || (details.scale - 1.0).abs() > 0.01) {
        _draggingTrackNodeId = null;
        if (widget.initialPoseMode) {
          _dragInitStartScreen = null;
          _dragInitCurrentScreen = null;
          _dragInitCancelledByZoom = true;
        }
        // 双指捏合放大/缩小（设初值模式下也允许双指平移地图）
        _pixelsPerMeter =
            (_scaleStartPpm * details.scale).clamp(_minPpm, _maxPpm);
        if (widget.initialPoseMode && _lastFocalPoint != null) {
          final delta = details.localFocalPoint - _lastFocalPoint!;
          if (delta.distance > 1.0) {
            if (_followRobot) {
              _freeCamX = widget.robotPose?.x ?? 0.0;
              _freeCamY = widget.robotPose?.y ?? 0.0;
              _followRobot = false;
            }
            _freeCamX -= delta.dx / _pixelsPerMeter;
            _freeCamY += delta.dy / _pixelsPerMeter;
          }
        }
      } else if (widget.initialPoseMode) {
        if (!_dragInitCancelledByZoom && _dragInitStartScreen != null) {
          _dragInitCurrentScreen = details.localFocalPoint;
        }
      } else if (widget.trackEditMode &&
          _draggingTrackNodeId != null &&
          details.pointerCount == 1) {
        final nodeId = _draggingTrackNodeId!;
        if (!_draggingTrackNodeNotified) {
          _draggingTrackNodeNotified = true;
          widget.onTrackNodeDragStart?.call(nodeId);
        }
        final w = _viewport.screenToWorld(
          details.localFocalPoint.dx,
          details.localFocalPoint.dy,
          canvasSize,
        );
        widget.onTrackNodeMoved?.call(nodeId, w.dx, w.dy);
      } else if (details.pointerCount == 1 && _lastFocalPoint != null) {
        final delta = details.localFocalPoint - _lastFocalPoint!;
        if (delta.distance > 1.5) {
          if (_followRobot) {
            _freeCamX = widget.robotPose?.x ?? 0.0;
            _freeCamY = widget.robotPose?.y ?? 0.0;
            _followRobot = false;
          }
          _freeCamX -= delta.dx / _pixelsPerMeter;
          _freeCamY += delta.dy / _pixelsPerMeter;
        }
      }
      _lastFocalPoint = details.localFocalPoint;
    });
  }

  void _onScaleEnd(ScaleEndDetails details, Size canvasSize) {
    _draggingTrackNodeId = null;
    _draggingTrackNodeNotified = false;
    if (!widget.initialPoseMode) return;
    final start = _dragInitStartScreen;
    final current = _dragInitCurrentScreen;
    final cancelled = _dragInitCancelledByZoom;
    setState(() {
      _dragInitStartScreen = null;
      _dragInitCurrentScreen = null;
      _dragInitCancelledByZoom = false;
    });
    if (cancelled || start == null || current == null) return;
    if ((current - start).distance < 12.0) {
      ScaffoldMessenger.of(context)
        ..hideCurrentSnackBar()
        ..showSnackBar(
          const SnackBar(
            content: Text('请按住机器人位置并朝车头方向拖动箭头松手'),
            duration: Duration(seconds: 2),
          ),
        );
      return;
    }
    final vp = _viewport;
    final wStart = vp.screenToWorld(start.dx, start.dy, canvasSize);
    final wEnd = vp.screenToWorld(current.dx, current.dy, canvasSize);
    final yaw = math.atan2(wEnd.dy - wStart.dy, wEnd.dx - wStart.dx);
    widget.onInitialPosePicked?.call(wStart.dx, wStart.dy, yaw);
  }

  void _handleTapUp(TapUpDetails details, Size canvasSize) {
    if (widget.initialPoseMode) return;
    if (widget.trackEditMode) {
      final vp = _viewport;
      final local = details.localPosition;
      // 1) 优先命中节点（选中 / 增删两点连边）
      final nearestId = _hitTestTrackNode(local, canvasSize, maxPx: 24.0);
      if (nearestId != null) {
        widget.onTrackNodeTap?.call(nearestId);
        return;
      }
      // 2) 其次命中线段中间 -> 在该边中间插入新节点 (u-v -> u-new-v)
      final hitEdge = _hitTestTrackEdge(local, canvasSize, maxPx: 18.0);
      if (hitEdge != null) {
        final wProj = vp.screenToWorld(
          hitEdge.projScreen.dx,
          hitEdge.projScreen.dy,
          canvasSize,
        );
        widget.onTrackEdgeTap?.call(hitEdge.u, hitEdge.v, wProj.dx, wProj.dy);
        return;
      }
      // 3) 空白处 -> 新增节点并自动连接到最近的已有节点
      final w = vp.screenToWorld(local.dx, local.dy, canvasSize);
      widget.onTrackTapWorld?.call(w.dx, w.dy);
      return;
    }
    if (widget.markPointMode) {
      final cb = widget.onMapTapToMark;
      if (cb != null) {
        final w = _viewport.screenToWorld(
          details.localPosition.dx,
          details.localPosition.dy,
          canvasSize,
        );
        cb(w.dx, w.dy);
      }
      return;
    }
    final map = widget.mapData;
    final cb = widget.onPointTap;
    if (map == null || cb == null || map.points.isEmpty) {
      return;
    }

    final vp = _viewport;
    final local = details.localPosition;
    WayPoint? nearest;
    double bestDist = 28.0;

    for (final pt in map.points) {
      final sp = vp.worldToScreen(pt.x, pt.y, canvasSize);
      final d = (sp - local).distance;
      if (d < bestDist) {
        bestDist = d;
        nearest = pt;
      }
    }
    if (nearest != null) {
      cb(nearest);
    }
  }

  void _handleLongPressStart(LongPressStartDetails details, Size canvasSize) {
    if (widget.initialPoseMode) return;
    final cb = widget.onMapLongPress;
    if (cb == null) return;
    final w = _viewport.screenToWorld(
      details.localPosition.dx,
      details.localPosition.dy,
      canvasSize,
    );
    cb(w.dx, w.dy);
  }

  @override
  Widget build(BuildContext context) {
    final pose = widget.robotPose ?? const Pose2D(x: 0.0, y: 0.0, yaw: 0.0);
    final deg = (pose.yaw * 180.0 / math.pi).toStringAsFixed(0);

    return LayoutBuilder(
      builder: (context, constraints) {
        final canvasSize = Size(constraints.maxWidth, constraints.maxHeight);
        return Stack(
          children: [
            GestureDetector(
              behavior: HitTestBehavior.opaque,
              onScaleStart: (d) => _onScaleStart(d, canvasSize),
              onScaleUpdate: (d) => _onScaleUpdate(d, canvasSize),
              onScaleEnd: (d) => _onScaleEnd(d, canvasSize),
              onTapUp: (d) => _handleTapUp(d, canvasSize),
              onLongPressStart: (d) => _handleLongPressStart(d, canvasSize),
              child: CustomPaint(
                size: canvasSize,
                painter: _WorldFollowPainter(
                  viewport: _viewport,
                  map: widget.mapData,
                  image: widget.mapImage,
                  robotPose: pose,
                  planPaths: widget.planPaths,
                  track: widget.trackOverride ?? widget.mapData?.track,
                  trackModeEnabled: widget.trackModeEnabled,
                  trackEditMode: widget.trackEditMode,
                  selectedTrackNodeId: widget.selectedTrackNodeId,
                  trackRecording: widget.trackRecording,
                  trackRecordPoints: widget.trackRecordPoints,
                  activeTargetId: widget.activeTargetId,
                  pendingInitialPose: widget.pendingInitialPose,
                  dragInitStartScreen: _dragInitStartScreen,
                  dragInitCurrentScreen: _dragInitCurrentScreen,
                ),
              ),
            ),
            // 左上角实时位姿或设初值模式引导条
            if (widget.initialPoseMode)
              Positioned(
                top: 10,
                left: 10,
                right: 60,
                child: Align(
                  alignment: Alignment.topLeft,
                  child: Container(
                    padding:
                        const EdgeInsets.symmetric(horizontal: 10, vertical: 6),
                    decoration: BoxDecoration(
                      color: const Color(0xEE3A2708),
                      borderRadius: BorderRadius.circular(8),
                      border: Border.all(
                        color: const Color(0xFFFFB020),
                        width: 1.4,
                      ),
                    ),
                    child: Row(
                      mainAxisSize: MainAxisSize.min,
                      children: [
                        const Icon(
                          Icons.explore,
                          size: 16,
                          color: Colors.amberAccent,
                        ),
                        const SizedBox(width: 6),
                        const Flexible(
                          child: Text(
                            '设初值模式：单指按住车体位置并向车头拖动松手（双指可缩放/移图）',
                            style: TextStyle(
                              fontSize: 11.5,
                              color: Colors.amberAccent,
                              fontWeight: FontWeight.w600,
                            ),
                          ),
                        ),
                        if (widget.onCancelInitialPoseMode != null) ...[
                          const SizedBox(width: 8),
                          InkWell(
                            onTap: widget.onCancelInitialPoseMode,
                            child: const Padding(
                              padding: EdgeInsets.symmetric(
                                horizontal: 6,
                                vertical: 2,
                              ),
                              child: Text(
                                '取消',
                                style: TextStyle(
                                  fontSize: 11.5,
                                  color: Colors.white,
                                  fontWeight: FontWeight.bold,
                                ),
                              ),
                            ),
                          ),
                        ],
                      ],
                    ),
                  ),
                ),
              )
            else if (widget.markPointMode)
              Positioned(
                top: 10,
                left: 10,
                right: 60,
                child: Align(
                  alignment: Alignment.topLeft,
                  child: Container(
                    padding:
                        const EdgeInsets.symmetric(horizontal: 10, vertical: 6),
                    decoration: BoxDecoration(
                      color: const Color(0xEE0B2E3A),
                      borderRadius: BorderRadius.circular(8),
                      border: Border.all(
                        color: const Color(0xFF00E5FF),
                        width: 1.4,
                      ),
                    ),
                    child: Row(
                      mainAxisSize: MainAxisSize.min,
                      children: [
                        const Icon(
                          Icons.add_location_alt,
                          size: 16,
                          color: Colors.cyanAccent,
                        ),
                        const SizedBox(width: 6),
                        const Flexible(
                          child: Text(
                            '地图选点标点模式：直接轻点地图任意位置即可新增点位（双指缩放/单指移图）',
                            style: TextStyle(
                              fontSize: 11.5,
                              color: Colors.cyanAccent,
                              fontWeight: FontWeight.w600,
                            ),
                          ),
                        ),
                        if (widget.onCancelMarkPointMode != null) ...[
                          const SizedBox(width: 8),
                          InkWell(
                            onTap: widget.onCancelMarkPointMode,
                            child: const Padding(
                              padding: EdgeInsets.symmetric(
                                horizontal: 6,
                                vertical: 2,
                              ),
                              child: Text(
                                '完成',
                                style: TextStyle(
                                  fontSize: 11.5,
                                  color: Colors.white,
                                  fontWeight: FontWeight.bold,
                                ),
                              ),
                            ),
                          ),
                        ],
                      ],
                    ),
                  ),
                ),
              )
            else
              Positioned(
                top: 10,
                left: 10,
                child: IgnorePointer(
                  child: Container(
                    padding:
                        const EdgeInsets.symmetric(horizontal: 10, vertical: 5),
                    decoration: BoxDecoration(
                      color: const Color(0xBB111622),
                      borderRadius: BorderRadius.circular(8),
                      border: Border.all(color: const Color(0x443B4A62)),
                    ),
                    child: Text(
                      'X: ${pose.x.toStringAsFixed(2)}m   Y: ${pose.y.toStringAsFixed(2)}m   朝向: $deg°'
                      '   |   ${_followRobot ? "视角跟随中" : "自由漫游（点右侧准星回中心）"}   |   长按地图可选点',
                      style: const TextStyle(
                        fontSize: 11,
                        color: Color(0xFFD0DCEB),
                      ),
                    ),
                  ),
                ),
              ),
            // 右上角放大 / 缩小 / 跟随回中心快捷按钮组
            Positioned(
              top: 10,
              right: 10,
              child: Column(
                mainAxisSize: MainAxisSize.min,
                children: [
                  _CamBtn(
                    icon: Icons.add,
                    tooltip: '放大地图',
                    onTap: () => _zoomBy(1.30),
                  ),
                  const SizedBox(height: 6),
                  _CamBtn(
                    icon: Icons.remove,
                    tooltip: '缩小地图',
                    onTap: () => _zoomBy(1.0 / 1.30),
                  ),
                  const SizedBox(height: 6),
                  _CamBtn(
                    icon: Icons.my_location,
                    tooltip: _followRobot ? '已锁定跟随机器人' : '点击回到机器人中心并跟随',
                    active: _followRobot,
                    onTap: _lockFollowCenter,
                  ),
                ],
              ),
            ),
          ],
        );
      },
    );
  }
}

class _CamBtn extends StatelessWidget {
  final IconData icon;
  final String tooltip;
  final bool active;
  final VoidCallback onTap;

  const _CamBtn({
    required this.icon,
    required this.tooltip,
    this.active = false,
    required this.onTap,
  });

  @override
  Widget build(BuildContext context) {
    return Material(
      color: active ? const Color(0xDD006680) : const Color(0xCC1C2433),
      borderRadius: BorderRadius.circular(8),
      child: InkWell(
        borderRadius: BorderRadius.circular(8),
        onTap: onTap,
        child: Tooltip(
          message: tooltip,
          child: SizedBox(
            width: 38,
            height: 38,
            child: Icon(
              icon,
              size: 20,
              color: active ? Colors.cyanAccent : Colors.white,
            ),
          ),
        ),
      ),
    );
  }
}

class _WorldFollowPainter extends CustomPainter {
  final MapViewport viewport;
  final MapFrameData? map;
  final ui.Image? image;
  final Pose2D robotPose;
  final PlanPathsData? planPaths;
  final TrackSkeletonData? track;
  final bool trackModeEnabled;
  final bool trackEditMode;
  final String? selectedTrackNodeId;
  final bool trackRecording;
  final List<List<double>> trackRecordPoints;
  final String? activeTargetId;
  final Pose2D? pendingInitialPose;
  final Offset? dragInitStartScreen;
  final Offset? dragInitCurrentScreen;

  _WorldFollowPainter({
    required this.viewport,
    required this.map,
    required this.image,
    required this.robotPose,
    this.planPaths,
    this.track,
    this.trackModeEnabled = true,
    this.trackEditMode = false,
    this.selectedTrackNodeId,
    this.trackRecording = false,
    this.trackRecordPoints = const [],
    required this.activeTargetId,
    this.pendingInitialPose,
    this.dragInitStartScreen,
    this.dragInitCurrentScreen,
  });

  void _drawWorldGrid(Canvas canvas, Size size) {
    canvas.drawRect(
      Offset.zero & size,
      Paint()..color = const Color(0xFF131822),
    );

    final topLeftWorld = viewport.screenToWorld(0, 0, size);
    final bottomRightWorld =
        viewport.screenToWorld(size.width, size.height, size);

    final minX = topLeftWorld.dx.floor();
    final maxX = bottomRightWorld.dx.ceil();
    final minY = bottomRightWorld.dy.floor();
    final maxY = topLeftWorld.dy.ceil();

    // 缩得很小时自动以 5m 为步长，平时以 1m 为步长
    final int step = viewport.pixelsPerMeter < 22.0 ? 5 : 1;
    final minorPaint = Paint()
      ..color = const Color(0xFF1E2636)
      ..strokeWidth = 1.0;
    final majorPaint = Paint()
      ..color = const Color(0xFF2B374E)
      ..strokeWidth = 1.2;

    final startX = (minX ~/ step) * step;
    for (int gx = startX; gx <= maxX; gx += step) {
      final sx = viewport.worldToScreen(gx.toDouble(), 0, size).dx;
      canvas.drawLine(
        Offset(sx, 0),
        Offset(sx, size.height),
        (gx % 5 == 0) ? majorPaint : minorPaint,
      );
    }

    final startY = (minY ~/ step) * step;
    for (int gy = startY; gy <= maxY; gy += step) {
      final sy = viewport.worldToScreen(0, gy.toDouble(), size).dy;
      canvas.drawLine(
        Offset(0, sy),
        Offset(size.width, sy),
        (gy % 5 == 0) ? majorPaint : minorPaint,
      );
    }

    // 世界原点十字参考轴 (0, 0)
    final originScreen = viewport.worldToScreen(0.0, 0.0, size);
    canvas.drawLine(
      Offset(originScreen.dx - 16, originScreen.dy),
      Offset(originScreen.dx + 22, originScreen.dy),
      Paint()
        ..color = const Color(0x88EF5350)
        ..strokeWidth = 1.8,
    );
    canvas.drawLine(
      Offset(originScreen.dx, originScreen.dy + 16),
      Offset(originScreen.dx, originScreen.dy - 22),
      Paint()
        ..color = const Color(0x8866BB6A)
        ..strokeWidth = 1.8,
    );
  }

  @override
  void paint(Canvas canvas, Size size) {
    _drawWorldGrid(canvas, size);

    final curMap = map;
    if (curMap != null && curMap.width > 0 && curMap.height > 0 && image != null) {
      final dstRect = viewport.mapDestinationRect(curMap, size);
      final srcRect = Rect.fromLTWH(
        0,
        0,
        image!.width.toDouble(),
        image!.height.toDouble(),
      );
      canvas.drawImageRect(
        image!,
        srcRect,
        dstRect,
        Paint()..filterQuality = FilterQuality.none,
      );
    }

    // 0.5 绘制先验轨道骨架图层（半透明避障走廊带 + 中心铁轨线 + 节点）
    final tr = track;
    if (tr != null && tr.nodes.isNotEmpty) {
      final nodeMap = {for (final n in tr.nodes) n.id: n};
      final activeRail = trackModeEnabled || trackEditMode;
      final corridorPx =
          (2.0 * tr.corridorHalfWidth * viewport.pixelsPerMeter).clamp(6.0, 260.0);

      if (tr.edges.isNotEmpty) {
        final corridorPaint = Paint()
          ..color = activeRail
              ? const Color(0x3000E5FF)
              : const Color(0x1690A4AE)
          ..strokeWidth = corridorPx
          ..strokeCap = StrokeCap.round
          ..style = PaintingStyle.stroke;

        final railOutlinePaint = Paint()
          ..color = activeRail
              ? const Color(0xCC062833)
              : const Color(0x44263238)
          ..strokeWidth = trackEditMode ? 5.2 : 4.4
          ..strokeCap = StrokeCap.round
          ..style = PaintingStyle.stroke;

        final railPaint = Paint()
          ..color = activeRail
              ? (trackEditMode
                  ? const Color(0xFF40F2FF)
                  : const Color(0xEE00E5FF))
              : const Color(0x8890A4AE)
          ..strokeWidth = trackEditMode ? 3.2 : 2.6
          ..strokeCap = StrokeCap.round
          ..style = PaintingStyle.stroke;

        for (final e in tr.edges) {
          final nu = nodeMap[e.u];
          final nv = nodeMap[e.v];
          if (nu == null || nv == null) continue;
          final su = viewport.worldToScreen(nu.x, nu.y, size);
          final sv = viewport.worldToScreen(nv.x, nv.y, size);
          canvas.drawLine(su, sv, corridorPaint);
        }
        for (final e in tr.edges) {
          final nu = nodeMap[e.u];
          final nv = nodeMap[e.v];
          if (nu == null || nv == null) continue;
          final su = viewport.worldToScreen(nu.x, nu.y, size);
          final sv = viewport.worldToScreen(nv.x, nv.y, size);
          canvas.drawLine(su, sv, railOutlinePaint);
          canvas.drawLine(su, sv, railPaint);
        }
      }

      // 轨道骨架节点（编辑模式下放大并高亮当前选中锚点）
      for (final nd in tr.nodes) {
        final sc = viewport.worldToScreen(nd.x, nd.y, size);
        final isSel = trackEditMode && nd.id == selectedTrackNodeId;
        final double r = trackEditMode ? (isSel ? 8.0 : 5.5) : 3.6;
        canvas.drawCircle(
          sc,
          r,
          Paint()
            ..color = isSel
                ? const Color(0xFFFFCA28)
                : (activeRail
                    ? const Color(0xEE00E5FF)
                    : const Color(0x8890A4AE)),
        );
        canvas.drawCircle(
          sc,
          r,
          Paint()
            ..color = isSel ? Colors.white : const Color(0xDD062833)
            ..strokeWidth = isSel ? 2.0 : 1.2
            ..style = PaintingStyle.stroke,
        );
      }
    }

    // 0.8 实时录轨预览折线（洋红高亮）
    if (trackRecording && trackRecordPoints.isNotEmpty) {
      final recPaint = Paint()
        ..color = const Color(0xEEFF4081)
        ..strokeWidth = 3.2
        ..strokeCap = StrokeCap.round
        ..strokeJoin = StrokeJoin.round
        ..style = PaintingStyle.stroke;
      if (trackRecordPoints.length >= 2) {
        final rpath = Path();
        final p0 = viewport.worldToScreen(
          trackRecordPoints.first[0],
          trackRecordPoints.first[1],
          size,
        );
        rpath.moveTo(p0.dx, p0.dy);
        for (int i = 1; i < trackRecordPoints.length; i++) {
          final pi = viewport.worldToScreen(
            trackRecordPoints[i][0],
            trackRecordPoints[i][1],
            size,
          );
          rpath.lineTo(pi.dx, pi.dy);
        }
        canvas.drawPath(rpath, recPaint);
      }
      for (final pt in trackRecordPoints) {
        final sp = viewport.worldToScreen(pt[0], pt[1], size);
        canvas.drawCircle(sp, 3.6, Paint()..color = const Color(0xFFFF80AB));
      }
    }

    if (curMap != null) {
      final byId = {for (final p in curMap.points) p.id: p};

      // 1. 绘制巡逻路线连线
      final routePaint = Paint()
        ..color = const Color(0xAA00D4FF)
        ..strokeWidth = 2.2
        ..style = PaintingStyle.stroke;
      for (final rt in curMap.routes) {
        if (rt.pointIds.length < 2) continue;
        final path = Path();
        bool started = false;
        Offset? firstPt;
        for (final pid in rt.pointIds) {
          final pt = byId[pid];
          if (pt == null) continue;
          final c = viewport.worldToScreen(pt.x, pt.y, size);
          if (!started) {
            path.moveTo(c.dx, c.dy);
            firstPt = c;
            started = true;
          } else {
            path.lineTo(c.dx, c.dy);
          }
        }
        if (rt.loop && firstPt != null) {
          path.lineTo(firstPt.dx, firstPt.dy);
        }
        canvas.drawPath(path, routePaint);
      }

      // 2. 绘制点位与返航点标记
      for (final pt in curMap.points) {
        final c = viewport.worldToScreen(pt.x, pt.y, size);
        final isTarget = pt.id == activeTargetId;
        final Color fill = pt.isHome
            ? const Color(0xFFFFB020)
            : (isTarget ? const Color(0xFF00E676) : const Color(0xFF29B6F6));

        canvas.drawCircle(c, pt.isHome ? 8.5 : 7.0, Paint()..color = fill);
        canvas.drawCircle(
          c,
          pt.isHome ? 8.5 : 7.0,
          Paint()
            ..color = Colors.white
            ..strokeWidth = 1.6
            ..style = PaintingStyle.stroke,
        );

        final label = pt.isHome ? '🏠 ${pt.name}' : pt.name;
        final tp = TextPainter(
          text: TextSpan(
            text: label,
            style: const TextStyle(
              color: Colors.white,
              fontSize: 11.5,
              fontWeight: FontWeight.w600,
              shadows: [Shadow(blurRadius: 4, color: Colors.black)],
            ),
          ),
          textDirection: TextDirection.ltr,
        )..layout();
        tp.paint(canvas, Offset(c.dx + 10, c.dy - tp.height / 2));
      }
    }

    // 2.5 绘制实时转发的全局姿态路径（琥珀虚线）与局部 MINCO 平滑轨迹（荧光绿实线）
    final pp = planPaths;
    if (pp != null) {
      if (pp.globalPath.length >= 2) {
        final gpPaint = Paint()
          ..color = const Color(0xDDFFB300)
          ..strokeWidth = 2.4
          ..strokeCap = StrokeCap.round
          ..style = PaintingStyle.stroke;
        for (int i = 0; i < pp.globalPath.length - 1; ++i) {
          final a = viewport.worldToScreen(pp.globalPath[i].x, pp.globalPath[i].y, size);
          final b = viewport.worldToScreen(pp.globalPath[i + 1].x, pp.globalPath[i + 1].y, size);
          final seg = b - a;
          final len = seg.distance;
          if (len < 1e-3) continue;
          const dashLen = 8.0;
          const gapLen = 5.0;
          double d = 0.0;
          final dir = seg / len;
          while (d < len) {
            final end = math.min(len, d + dashLen);
            canvas.drawLine(a + dir * d, a + dir * end, gpPaint);
            d += dashLen + gapLen;
          }
        }
      }
      if (pp.localPath.length >= 2) {
        final lp = Path();
        for (int i = 0; i < pp.localPath.length; ++i) {
          final c = viewport.worldToScreen(pp.localPath[i].x, pp.localPath[i].y, size);
          if (i == 0) {
            lp.moveTo(c.dx, c.dy);
          } else {
            lp.lineTo(c.dx, c.dy);
          }
        }
        canvas.drawPath(
          lp,
          Paint()
            ..color = const Color(0x5500E676)
            ..strokeWidth = 6.5
            ..strokeCap = StrokeCap.round
            ..strokeJoin = StrokeJoin.round
            ..style = PaintingStyle.stroke,
        );
        canvas.drawPath(
          lp,
          Paint()
            ..color = const Color(0xFF00E676)
            ..strokeWidth = 3.0
            ..strokeCap = StrokeCap.round
            ..strokeJoin = StrokeJoin.round
            ..style = PaintingStyle.stroke,
        );
      }
    }

    // 3. 绘制默认居中的 Max_robot 机器人图标、真实偏心车身外框(60×40cm, 前+10cm/后-30cm)与朝向光锥
    final rc = viewport.worldToScreen(robotPose.x, robotPose.y, size);
    final angle = -robotPose.yaw; // 屏幕 Y 向下

    // 真实尺寸偏心矩形车身框（便于直观确认不擦边）
    final double cYaw = math.cos(robotPose.yaw);
    final double sYaw = math.sin(robotPose.yaw);
    Offset bodyCorner(double bx, double by) {
      final wx = robotPose.x + cYaw * bx - sYaw * by;
      final wy = robotPose.y + sYaw * bx + cYaw * by;
      return viewport.worldToScreen(wx, wy, size);
    }
    final bodyPath = Path()
      ..moveTo(bodyCorner(0.10, 0.30).dx, bodyCorner(0.10, 0.30).dy)
      ..lineTo(bodyCorner(0.10, -0.30).dx, bodyCorner(0.10, -0.30).dy)
      ..lineTo(bodyCorner(-0.30, -0.30).dx, bodyCorner(-0.30, -0.30).dy)
      ..lineTo(bodyCorner(-0.30, 0.30).dx, bodyCorner(-0.30, 0.30).dy)
      ..close();
    canvas.drawPath(bodyPath, Paint()..color = const Color(0x2600E5FF));
    canvas.drawPath(
      bodyPath,
      Paint()
        ..color = const Color(0xCC00E5FF)
        ..strokeWidth = 1.6
        ..style = PaintingStyle.stroke,
    );

    // 前向激光视场扇形光晕
    final conePath = Path()
      ..moveTo(rc.dx, rc.dy)
      ..arcTo(
        Rect.fromCircle(center: rc, radius: 34.0),
        angle - 0.55,
        1.10,
        false,
      )
      ..close();
    canvas.drawPath(conePath, Paint()..color = const Color(0x2800E5FF));

    // 外发光底座
    canvas.drawCircle(rc, 14.0, Paint()..color = const Color(0x3800E5FF));
    canvas.drawCircle(rc, 10.5, Paint()..color = const Color(0xFF102030));
    canvas.drawCircle(
      rc,
      10.5,
      Paint()
        ..color = const Color(0xFF00E5FF)
        ..strokeWidth = 2.2
        ..style = PaintingStyle.stroke,
    );

    // 车头方向三角箭头
    const double r = 11.5;
    final tip =
        Offset(rc.dx + math.cos(angle) * r * 1.45, rc.dy + math.sin(angle) * r * 1.45);
    final left = Offset(
      rc.dx + math.cos(angle + 2.35) * r * 0.78,
      rc.dy + math.sin(angle + 2.35) * r * 0.78,
    );
    final right = Offset(
      rc.dx + math.cos(angle - 2.35) * r * 0.78,
      rc.dy + math.sin(angle - 2.35) * r * 0.78,
    );
    final arrow = Path()
      ..moveTo(tip.dx, tip.dy)
      ..lineTo(left.dx, left.dy)
      ..lineTo(rc.dx, rc.dy)
      ..lineTo(right.dx, right.dy)
      ..close();
    canvas.drawPath(arrow, Paint()..color = const Color(0xFF00E5FF));

    // 4. 若已下发待验证初值，绘制橙色参考箭头
    if (pendingInitialPose != null) {
      final pc = viewport.worldToScreen(
        pendingInitialPose!.x,
        pendingInitialPose!.y,
        size,
      );
      final pa = -pendingInitialPose!.yaw;
      const double len = 34.0;
      final tipP = Offset(pc.dx + math.cos(pa) * len, pc.dy + math.sin(pa) * len);
      final pPaint = Paint()
        ..color = const Color(0xCCFFB020)
        ..strokeWidth = 2.6
        ..strokeCap = StrokeCap.round;
      canvas.drawCircle(pc, 7.0, Paint()..color = const Color(0x55FFB020));
      canvas.drawLine(pc, tipP, pPaint);
      final wing1 = Offset(
        tipP.dx + math.cos(pa + 2.55) * 10.0,
        tipP.dy + math.sin(pa + 2.55) * 10.0,
      );
      final wing2 = Offset(
        tipP.dx + math.cos(pa - 2.55) * 10.0,
        tipP.dy + math.sin(pa - 2.55) * 10.0,
      );
      canvas.drawLine(tipP, wing1, pPaint);
      canvas.drawLine(tipP, wing2, pPaint);
    }

    // 5. 正在拖动设定初始位姿时的实时发光箭头与坐标/角度读数
    if (dragInitStartScreen != null && dragInitCurrentScreen != null) {
      final s = dragInitStartScreen!;
      final e = dragInitCurrentScreen!;
      final delta = e - s;
      final dist = delta.distance;
      final wStart = viewport.screenToWorld(s.dx, s.dy, size);

      canvas.drawCircle(s, 14.0, Paint()..color = const Color(0x44FFB020));
      canvas.drawCircle(
        s,
        7.5,
        Paint()..color = const Color(0xFFFFB020),
      );
      canvas.drawCircle(
        s,
        7.5,
        Paint()
          ..color = Colors.white
          ..strokeWidth = 1.8
          ..style = PaintingStyle.stroke,
      );

      String label;
      if (dist >= 12.0) {
        final angle = math.atan2(delta.dy, delta.dx);
        final worldYawDeg = (-angle * 180.0 / math.pi).round();
        final shaftPaint = Paint()
          ..color = const Color(0xFFFFCA28)
          ..strokeWidth = 3.5
          ..strokeCap = StrokeCap.round;
        canvas.drawLine(s, e, shaftPaint);
        final head1 = Offset(
          e.dx + math.cos(angle + 2.55) * 14.0,
          e.dy + math.sin(angle + 2.55) * 14.0,
        );
        final head2 = Offset(
          e.dx + math.cos(angle - 2.55) * 14.0,
          e.dy + math.sin(angle - 2.55) * 14.0,
        );
        canvas.drawLine(e, head1, shaftPaint);
        canvas.drawLine(e, head2, shaftPaint);
        label =
            '(${wStart.dx.toStringAsFixed(2)}, ${wStart.dy.toStringAsFixed(2)})  $worldYawDeg°';
      } else {
        label = '拖动指向车头朝向...';
      }

      final tp = TextPainter(
        text: TextSpan(
          text: label,
          style: const TextStyle(
            color: Colors.amberAccent,
            fontSize: 12,
            fontWeight: FontWeight.bold,
            shadows: [Shadow(blurRadius: 5, color: Colors.black)],
          ),
        ),
        textDirection: TextDirection.ltr,
      )..layout();
      tp.paint(canvas, Offset(s.dx + 14, s.dy - tp.height - 10));
    }
  }

  @override
  bool shouldRepaint(covariant _WorldFollowPainter oldDelegate) {
    return oldDelegate.viewport.centerX != viewport.centerX ||
        oldDelegate.viewport.centerY != viewport.centerY ||
        oldDelegate.viewport.pixelsPerMeter != viewport.pixelsPerMeter ||
        oldDelegate.image != image ||
        oldDelegate.map != map ||
        oldDelegate.robotPose.x != robotPose.x ||
        oldDelegate.robotPose.y != robotPose.y ||
        oldDelegate.robotPose.yaw != robotPose.yaw ||
        oldDelegate.activeTargetId != activeTargetId ||
        oldDelegate.pendingInitialPose?.x != pendingInitialPose?.x ||
        oldDelegate.pendingInitialPose?.y != pendingInitialPose?.y ||
        oldDelegate.pendingInitialPose?.yaw != pendingInitialPose?.yaw ||
        oldDelegate.dragInitStartScreen != dragInitStartScreen ||
        oldDelegate.dragInitCurrentScreen != dragInitCurrentScreen;
  }
}
