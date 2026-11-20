import 'dart:math' as math;

import 'package:flutter/material.dart';

enum JoystickMode {
  both,
  verticalOnly, // 左手：前后移动 (Vx)
  horizontalOnly, // 右手：左右转向 (Wz)
}

class VirtualJoystick extends StatefulWidget {
  final double size;
  final JoystickMode mode;
  final String label;
  final void Function(double normX, double normY) onChanged;
  final VoidCallback onReleased;

  const VirtualJoystick({
    super.key,
    this.size = 136,
    this.mode = JoystickMode.both,
    this.label = '',
    required this.onChanged,
    required this.onReleased,
  });

  @override
  State<VirtualJoystick> createState() => _VirtualJoystickState();
}

class _VirtualJoystickState extends State<VirtualJoystick> {
  int? _activePointer;
  Offset _knobOffset = Offset.zero;

  void _updateFromLocal(Offset localPos) {
    final radius = widget.size / 2.0;
    final maxTravel = radius * 0.64;
    Offset delta = localPos - Offset(radius, radius);

    // 圆盘内自由触控，但按模式突出主通道导轨反馈，手感像真实航模遥控器圆盘摇杆
    if (widget.mode == JoystickMode.verticalOnly) {
      delta = Offset(delta.dx * 0.18, delta.dy);
    } else if (widget.mode == JoystickMode.horizontalOnly) {
      delta = Offset(delta.dx, delta.dy * 0.18);
    }

    final dist = delta.distance;
    Offset clamped = delta;
    if (dist > maxTravel && dist > 0) {
      clamped = Offset(
        delta.dx / dist * maxTravel,
        delta.dy / dist * maxTravel,
      );
    }

    setState(() {
      _knobOffset = clamped;
    });

    final nx = widget.mode == JoystickMode.verticalOnly
        ? 0.0
        : (clamped.dx / maxTravel).clamp(-1.0, 1.0);
    final ny = widget.mode == JoystickMode.horizontalOnly
        ? 0.0
        : (clamped.dy / maxTravel).clamp(-1.0, 1.0);
    widget.onChanged(nx, ny);
  }

  void _release() {
    _activePointer = null;
    setState(() {
      _knobOffset = Offset.zero;
    });
    widget.onReleased();
  }

  @override
  Widget build(BuildContext context) {
    final knobRadius = widget.size * 0.22;
    final showVert = widget.mode != JoystickMode.horizontalOnly;
    final showHoriz = widget.mode != JoystickMode.verticalOnly;

    return Listener(
      behavior: HitTestBehavior.opaque,
      onPointerDown: (event) {
        if (_activePointer == null) {
          _activePointer = event.pointer;
          _updateFromLocal(event.localPosition);
        }
      },
      onPointerMove: (event) {
        if (event.pointer == _activePointer) {
          _updateFromLocal(event.localPosition);
        }
      },
      onPointerUp: (event) {
        if (event.pointer == _activePointer) {
          _release();
        }
      },
      onPointerCancel: (event) {
        if (event.pointer == _activePointer) {
          _release();
        }
      },
      child: Container(
        width: widget.size,
        height: widget.size,
        decoration: BoxDecoration(
          shape: BoxShape.circle,
          color: const Color(0xAA141C28),
          border: Border.all(
            color: _activePointer != null
                ? const Color(0xDD00E5FF)
                : const Color(0x7700D4FF),
            width: 2.2,
          ),
        ),
        child: Stack(
          alignment: Alignment.center,
          children: [
            // 十字导轨暗线
            if (showVert)
              Container(
                width: 2,
                height: widget.size * 0.72,
                color: const Color(0x26FFFFFF),
              ),
            if (showHoriz)
              Container(
                width: widget.size * 0.72,
                height: 2,
                color: const Color(0x26FFFFFF),
              ),
            if (showVert)
              const Positioned(
                top: 6,
                child: Icon(
                  Icons.keyboard_arrow_up,
                  size: 18,
                  color: Colors.white60,
                ),
              ),
            if (showVert)
              const Positioned(
                bottom: 6,
                child: Icon(
                  Icons.keyboard_arrow_down,
                  size: 18,
                  color: Colors.white60,
                ),
              ),
            if (showHoriz)
              const Positioned(
                left: 6,
                child: Icon(
                  Icons.keyboard_arrow_left,
                  size: 18,
                  color: Colors.white60,
                ),
              ),
            if (showHoriz)
              const Positioned(
                right: 6,
                child: Icon(
                  Icons.keyboard_arrow_right,
                  size: 18,
                  color: Colors.white60,
                ),
              ),
            if (widget.label.isNotEmpty && _activePointer == null)
              Positioned(
                bottom: showVert ? 24 : 10,
                child: Text(
                  widget.label,
                  style: const TextStyle(
                    fontSize: 10,
                    color: Colors.white54,
                    fontWeight: FontWeight.w600,
                  ),
                ),
              ),
            Transform.translate(
              offset: _knobOffset,
              child: Container(
                width: knobRadius * 2,
                height: knobRadius * 2,
                decoration: BoxDecoration(
                  shape: BoxShape.circle,
                  gradient: const RadialGradient(
                    colors: [Color(0xFF00E5FF), Color(0xFF007B99)],
                  ),
                  boxShadow: [
                    BoxShadow(
                      color: const Color(0x7700E5FF),
                      blurRadius: math.max(6, knobRadius * 0.45),
                    ),
                  ],
                ),
              ),
            ),
          ],
        ),
      ),
    );
  }
}
