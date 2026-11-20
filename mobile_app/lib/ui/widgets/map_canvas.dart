import 'dart:math' as math;
import 'dart:ui' as ui;

import 'package:flutter/material.dart';

import '../../models/grid_decoder.dart';
import '../../models/protocol.dart';

class MapCanvas extends StatefulWidget {
  final MapFrameData? mapData;
  final ui.Image? mapImage;
  final Pose2D? robotPose;
  final String? activeTargetId;
  final void Function(WayPoint point)? onPointTap;
  final void Function(double worldX, double worldY)? onMapLongPress;

  const MapCanvas({
    super.key,
    required this.mapData,
    required this.mapImage,
    required this.robotPose,
    this.activeTargetId,
    this.onPointTap,
    this.onMapLongPress,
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

  void _onScaleStart(ScaleStartDetails details) {
    _scaleStartPpm = _pixelsPerMeter;
    _lastFocalPoint = details.localFocalPoint;
  }

  void _onScaleUpdate(ScaleUpdateDetails details) {
    setState(() {
      if (details.pointerCount >= 2 || (details.scale - 1.0).abs() > 0.01) {
        // 双指捏合放大/缩小：保持当前跟随状态不变
        _pixelsPerMeter =
            (_scaleStartPpm * details.scale).clamp(_minPpm, _maxPpm);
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

  void _handleTapUp(TapUpDetails details, Size canvasSize) {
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
              onScaleStart: _onScaleStart,
              onScaleUpdate: _onScaleUpdate,
              onTapUp: (d) => _handleTapUp(d, canvasSize),
              onLongPressStart: (d) => _handleLongPressStart(d, canvasSize),
              child: CustomPaint(
                size: canvasSize,
                painter: _WorldFollowPainter(
                  viewport: _viewport,
                  map: widget.mapData,
                  image: widget.mapImage,
                  robotPose: pose,
                  activeTargetId: widget.activeTargetId,
                ),
              ),
            ),
            // 左上角实时位姿与操作提示 HUD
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
  final String? activeTargetId;

  _WorldFollowPainter({
    required this.viewport,
    required this.map,
    required this.image,
    required this.robotPose,
    required this.activeTargetId,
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

    // 3. 绘制默认居中的 Max_robot 机器人图标与朝向光锥
    final rc = viewport.worldToScreen(robotPose.x, robotPose.y, size);
    final angle = -robotPose.yaw; // 屏幕 Y 向下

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
        oldDelegate.activeTargetId != activeTargetId;
  }
}
