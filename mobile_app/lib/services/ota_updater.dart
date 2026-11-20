import 'dart:async';
import 'dart:convert';
import 'dart:io';

import 'package:flutter/services.dart';

const String kAppBuildId = String.fromEnvironment(
  'APP_BUILD_ID',
  defaultValue: 'dev',
);

class OtaVersionInfo {
  final bool available;
  final String buildId;
  final int sizeBytes;
  final String updatedAt;

  const OtaVersionInfo({
    required this.available,
    required this.buildId,
    required this.sizeBytes,
    required this.updatedAt,
  });

  bool get hasUpdate =>
      available && buildId.isNotEmpty && buildId != kAppBuildId;

  factory OtaVersionInfo.fromJson(Map<String, dynamic> json) {
    return OtaVersionInfo(
      available: (json['available'] as bool?) ?? false,
      buildId: (json['build_id'] as String?) ?? '',
      sizeBytes: (json['size_bytes'] as num?)?.toInt() ?? 0,
      updatedAt: (json['updated_at'] as String?) ?? '',
    );
  }
}

class OtaUpdater {
  static const MethodChannel _channel = MethodChannel('max_robot/installer');

  static Future<OtaVersionInfo?> checkVersion(String hostIp, int port) async {
    final client = HttpClient()..connectionTimeout = const Duration(seconds: 3);
    try {
      final uri = Uri.parse('http://${hostIp.trim()}:$port/app/version');
      final req = await client.getUrl(uri);
      final resp = await req.close().timeout(const Duration(seconds: 4));
      if (resp.statusCode != 200) {
        return null;
      }
      final body = await resp.transform(utf8.decoder).join();
      final decoded = jsonDecode(body);
      if (decoded is! Map<String, dynamic>) {
        return null;
      }
      return OtaVersionInfo.fromJson(decoded);
    } catch (_) {
      return null;
    } finally {
      client.close(force: true);
    }
  }

  /// 从网关流式下载最新 Max_robot.apk 并调用 Android 原生安装器。
  /// 返回值：'LAUNCHED' | 'NEED_PERMISSION'
  static Future<String> downloadAndInstall({
    required String hostIp,
    required int port,
    required void Function(double progress) onProgress,
  }) async {
    final otaDir = await _channel.invokeMethod<String>('getOtaDir');
    if (otaDir == null || otaDir.isEmpty) {
      throw StateError('无法获取本地缓存目录');
    }

    final targetFile = File('$otaDir/Max_robot.apk');
    final tmpFile = File('$otaDir/Max_robot.apk.part');
    if (await tmpFile.exists()) {
      await tmpFile.delete();
    }

    final client = HttpClient()..connectionTimeout = const Duration(seconds: 5);
    try {
      final uri = Uri.parse('http://${hostIp.trim()}:$port/app/Max_robot.apk');
      final req = await client.getUrl(uri);
      final resp = await req.close();
      if (resp.statusCode != 200) {
        throw HttpException('服务端未找到 Max_robot.apk (HTTP ${resp.statusCode})');
      }

      final total = resp.contentLength;
      int received = 0;
      final sink = tmpFile.openWrite();
      try {
        await for (final chunk in resp) {
          sink.add(chunk);
          received += chunk.length;
          if (total > 0) {
            onProgress((received / total).clamp(0.0, 1.0));
          }
        }
        await sink.flush();
      } finally {
        await sink.close();
      }

      if (await targetFile.exists()) {
        await targetFile.delete();
      }
      await tmpFile.rename(targetFile.path);
      onProgress(1.0);
    } finally {
      client.close(force: true);
    }

    final res = await _channel.invokeMethod<String>(
      'installApk',
      {'path': targetFile.path},
    );
    return res ?? 'LAUNCHED';
  }
}
