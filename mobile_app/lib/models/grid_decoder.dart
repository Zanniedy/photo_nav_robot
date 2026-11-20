import 'dart:async';
import 'dart:convert';
import 'dart:io';
import 'dart:typed_data';
import 'dart:ui' as ui;

import 'protocol.dart';

/// 米制世界坐标系视口：以 (centerX, centerY) 为屏幕正中心，按 pixelsPerMeter 缩放。
class MapViewport {
  final double centerX;
  final double centerY;
  final double pixelsPerMeter;

  const MapViewport({
    required this.centerX,
    required this.centerY,
    required this.pixelsPerMeter,
  });

  ui.Offset worldToScreen(double wx, double wy, ui.Size canvasSize) {
    final sx = canvasSize.width / 2.0 + (wx - centerX) * pixelsPerMeter;
    final sy = canvasSize.height / 2.0 - (wy - centerY) * pixelsPerMeter;
    return ui.Offset(sx, sy);
  }

  ui.Offset screenToWorld(double sx, double sy, ui.Size canvasSize) {
    final wx = centerX + (sx - canvasSize.width / 2.0) / pixelsPerMeter;
    final wy = centerY - (sy - canvasSize.height / 2.0) / pixelsPerMeter;
    return ui.Offset(wx, wy);
  }

  ui.Rect mapDestinationRect(MapFrameData map, ui.Size canvasSize) {
    final worldMinX = map.origin.x;
    final worldMinY = map.origin.y;
    final worldMaxX = worldMinX + map.width * map.resolution;
    final worldMaxY = worldMinY + map.height * map.resolution;

    final topLeft = worldToScreen(worldMinX, worldMaxY, canvasSize);
    final bottomRight = worldToScreen(worldMaxX, worldMinY, canvasSize);
    return ui.Rect.fromPoints(topLeft, bottomRight);
  }
}

/// 解码服务端下发的 zlib_u8_b64 三值栅格并转换为 Y 轴翻转后的 RGBA8888 字节缓冲。
///
/// - 255 (-1): 未知区域 -> 透明深灰蓝（便于叠加在世界 1m 网格上）
/// - 0       : 空闲可通行 -> 亮灰白 (#DCE3EC)
/// - 100     : 障碍墙体 -> 深黑 (#0B0E14)
Uint8List decodeGridToRgba(String dataB64, int width, int height) {
  if (width <= 0 || height <= 0 || dataB64.isEmpty) {
    return Uint8List(0);
  }
  final compressed = base64Decode(dataB64);
  final rawBytes = zlib.decode(compressed);
  final expected = width * height;
  if (rawBytes.length != expected) {
    throw FormatException(
      'Grid byte count mismatch: ${rawBytes.length} != $expected',
    );
  }

  final rgba = Uint8List(expected * 4);
  for (int row = 0; row < height; row++) {
    final dstRow = height - 1 - row;
    final srcRowOffset = row * width;
    final dstRowOffset = dstRow * width * 4;

    for (int col = 0; col < width; col++) {
      final cell = rawBytes[srcRowOffset + col];
      final outIdx = dstRowOffset + col * 4;
      if (cell == 100) {
        rgba[outIdx] = 11;
        rgba[outIdx + 1] = 14;
        rgba[outIdx + 2] = 20;
        rgba[outIdx + 3] = 255;
      } else if (cell == 0) {
        rgba[outIdx] = 220;
        rgba[outIdx + 1] = 227;
        rgba[outIdx + 2] = 236;
        rgba[outIdx + 3] = 240;
      } else {
        // 未知区域设为半透明，透出底层 1m 世界网格
        rgba[outIdx] = 30;
        rgba[outIdx + 1] = 36;
        rgba[outIdx + 2] = 48;
        rgba[outIdx + 3] = 90;
      }
    }
  }
  return rgba;
}

Future<ui.Image?> buildGridImage(MapFrameData frame) async {
  if (frame.width <= 0 || frame.height <= 0 || frame.dataB64.isEmpty) {
    return null;
  }
  final rgba = decodeGridToRgba(frame.dataB64, frame.width, frame.height);
  if (rgba.isEmpty) {
    return null;
  }
  final completer = Completer<ui.Image>();
  ui.decodeImageFromPixels(
    rgba,
    frame.width,
    frame.height,
    ui.PixelFormat.rgba8888,
    completer.complete,
  );
  return completer.future;
}
