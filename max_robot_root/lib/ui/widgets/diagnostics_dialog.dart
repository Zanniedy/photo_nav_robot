import 'package:flutter/material.dart';

import '../../models/protocol.dart';
import '../../state/robot_controller.dart';

/// 整车各模块状态自检面板（由网关 0.5 Hz 低频推送实时刷新）。
class DiagnosticsDialog extends StatelessWidget {
  final RobotController controller;

  const DiagnosticsDialog({super.key, required this.controller});

  static Color statusColor(String status) {
    switch (status) {
      case 'ok':
        return Colors.greenAccent;
      case 'warn':
        return Colors.amberAccent;
      case 'error':
        return Colors.redAccent;
      default:
        return Colors.white38;
    }
  }

  static String statusLabel(String status) {
    switch (status) {
      case 'ok':
        return '正常';
      case 'warn':
        return '注意';
      case 'error':
        return '异常';
      default:
        return '待机';
    }
  }

  static IconData iconForModule(String id) {
    switch (id) {
      case 'lidar':
        return Icons.radar;
      case 'chassis_imu':
        return Icons.settings_input_component;
      case 'localization':
        return Icons.my_location;
      case 'safety_gate':
        return Icons.shield;
      case 'planner_mpc':
        return Icons.alt_route;
      case 'camera_person':
        return Icons.videocam;
      case 'led_display':
        return Icons.smart_display;
      case 'system':
        return Icons.memory;
      default:
        return Icons.developer_board;
    }
  }

  String _formatClock(DateTime? dt) {
    if (dt == null) return '--:--:--';
    String p2(int n) => n.toString().padLeft(2, '0');
    return '${p2(dt.hour)}:${p2(dt.minute)}:${p2(dt.second)}';
  }

  @override
  Widget build(BuildContext context) {
    return AnimatedBuilder(
      animation: controller,
      builder: (context, _) {
        final diag = controller.diagnostics;
        final updatedAt = controller.diagnosticsUpdatedAt;
        final overall = diag?.overall ?? (controller.connected ? 'warn' : 'error');
        final overallColor = statusColor(overall);
        final modules = diag?.modules ?? const <ModuleHealth>[];

        return Dialog(
          backgroundColor: const Color(0xFF171C26),
          shape: RoundedRectangleBorder(
            borderRadius: BorderRadius.circular(14),
            side: BorderSide(color: overallColor.withValues(alpha: 0.45), width: 1.2),
          ),
          insetPadding: const EdgeInsets.symmetric(horizontal: 28, vertical: 18),
          child: ConstrainedBox(
            constraints: const BoxConstraints(maxWidth: 680, maxHeight: 420),
            child: Column(
              mainAxisSize: MainAxisSize.min,
              children: [
                // 顶栏：总览 + 0.5Hz 刷新时间 + 手动刷新 + 关闭
                Container(
                  padding: const EdgeInsets.fromLTRB(16, 10, 8, 10),
                  decoration: const BoxDecoration(
                    color: Color(0xFF1E2634),
                    borderRadius: BorderRadius.vertical(top: Radius.circular(14)),
                  ),
                  child: Row(
                    children: [
                      Icon(Icons.health_and_safety, size: 20, color: overallColor),
                      const SizedBox(width: 8),
                      const Text(
                        '系统自检',
                        style: TextStyle(
                          fontSize: 15,
                          fontWeight: FontWeight.bold,
                          color: Colors.white,
                        ),
                      ),
                      const SizedBox(width: 10),
                      Container(
                        padding: const EdgeInsets.symmetric(horizontal: 8, vertical: 2),
                        decoration: BoxDecoration(
                          color: overallColor.withValues(alpha: 0.16),
                          borderRadius: BorderRadius.circular(10),
                          border: Border.all(color: overallColor.withValues(alpha: 0.6)),
                        ),
                        child: Text(
                          !controller.connected
                              ? '未连接网关'
                              : (diag?.summary.isNotEmpty == true
                                  ? diag!.summary
                                  : '等待自检数据...'),
                          style: TextStyle(
                            fontSize: 11.5,
                            fontWeight: FontWeight.w600,
                            color: overallColor,
                          ),
                        ),
                      ),
                      const Spacer(),
                      Text(
                        '0.5Hz · ${_formatClock(updatedAt)}',
                        style: const TextStyle(fontSize: 11, color: Colors.white54),
                      ),
                      const SizedBox(width: 4),
                      IconButton(
                        visualDensity: VisualDensity.compact,
                        tooltip: '立即刷新一次自检',
                        onPressed: controller.connected ? controller.refreshDiagnostics : null,
                        icon: const Icon(Icons.refresh, size: 18, color: Colors.cyanAccent),
                      ),
                      IconButton(
                        visualDensity: VisualDensity.compact,
                        tooltip: '关闭',
                        onPressed: () => Navigator.of(context).pop(),
                        icon: const Icon(Icons.close, size: 18, color: Colors.white70),
                      ),
                    ],
                  ),
                ),
                // 内容区：横屏两列模块状态卡片
                Flexible(
                  child: !controller.connected
                      ? const Padding(
                          padding: EdgeInsets.all(28),
                          child: Text(
                            '尚未连接到机器人网关，请先连接后查看各模块状态。',
                            style: TextStyle(color: Colors.white60, fontSize: 13),
                          ),
                        )
                      : modules.isEmpty
                          ? const Padding(
                              padding: EdgeInsets.all(28),
                              child: Row(
                                mainAxisAlignment: MainAxisAlignment.center,
                                children: [
                                  SizedBox(
                                    width: 16,
                                    height: 16,
                                    child: CircularProgressIndicator(strokeWidth: 2),
                                  ),
                                  SizedBox(width: 10),
                                  Text(
                                    '正在拉取各模块实时状态...',
                                    style: TextStyle(color: Colors.white70, fontSize: 13),
                                  ),
                                ],
                              ),
                            )
                          : GridView.builder(
                              padding: const EdgeInsets.all(12),
                              shrinkWrap: true,
                              gridDelegate: const SliverGridDelegateWithFixedCrossAxisCount(
                                crossAxisCount: 2,
                                mainAxisSpacing: 8,
                                crossAxisSpacing: 10,
                                childAspectRatio: 3.45,
                              ),
                              itemCount: modules.length,
                              itemBuilder: (_, idx) => _ModuleCard(module: modules[idx]),
                            ),
                ),
              ],
            ),
          ),
        );
      },
    );
  }
}

class _ModuleCard extends StatelessWidget {
  final ModuleHealth module;

  const _ModuleCard({required this.module});

  @override
  Widget build(BuildContext context) {
    final c = DiagnosticsDialog.statusColor(module.status);
    final badge = DiagnosticsDialog.statusLabel(module.status);
    final hz = module.hz;
    final borderColor = module.status == 'error'
        ? Colors.redAccent.withValues(alpha: 0.75)
        : module.status == 'warn'
            ? Colors.amberAccent.withValues(alpha: 0.45)
            : Colors.white12;

    return Container(
      padding: const EdgeInsets.symmetric(horizontal: 10, vertical: 7),
      decoration: BoxDecoration(
        color: const Color(0xFF202736),
        borderRadius: BorderRadius.circular(10),
        border: Border.all(color: borderColor, width: 1.0),
      ),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        mainAxisAlignment: MainAxisAlignment.center,
        children: [
          Row(
            children: [
              Icon(DiagnosticsDialog.iconForModule(module.id), size: 15, color: c),
              const SizedBox(width: 6),
              Expanded(
                child: Text(
                  module.name,
                  overflow: TextOverflow.ellipsis,
                  style: const TextStyle(
                    fontSize: 12.5,
                    fontWeight: FontWeight.w600,
                    color: Colors.white,
                  ),
                ),
              ),
              if (hz != null) ...[
                Container(
                  padding: const EdgeInsets.symmetric(horizontal: 5, vertical: 1),
                  decoration: BoxDecoration(
                    color: Colors.black26,
                    borderRadius: BorderRadius.circular(6),
                  ),
                  child: Text(
                    '${hz.toStringAsFixed(hz >= 20 ? 0 : 1)}Hz',
                    style: const TextStyle(fontSize: 10, color: Colors.white70),
                  ),
                ),
                const SizedBox(width: 5),
              ],
              Container(
                padding: const EdgeInsets.symmetric(horizontal: 6, vertical: 1),
                decoration: BoxDecoration(
                  color: c.withValues(alpha: 0.18),
                  borderRadius: BorderRadius.circular(6),
                ),
                child: Row(
                  mainAxisSize: MainAxisSize.min,
                  children: [
                    Container(
                      width: 6,
                      height: 6,
                      decoration: BoxDecoration(color: c, shape: BoxShape.circle),
                    ),
                    const SizedBox(width: 4),
                    Text(
                      badge,
                      style: TextStyle(
                        fontSize: 10.5,
                        fontWeight: FontWeight.w600,
                        color: c,
                      ),
                    ),
                  ],
                ),
              ),
            ],
          ),
          const SizedBox(height: 4),
          Text(
            module.detail,
            maxLines: 2,
            overflow: TextOverflow.ellipsis,
            style: TextStyle(
              fontSize: 11,
              color: module.status == 'error' ? Colors.red.shade200 : Colors.white70,
            ),
          ),
        ],
      ),
    );
  }
}
