import 'package:flutter/material.dart';

import '../../models/protocol.dart';
import '../../state/robot_controller.dart';

class MappingPanel extends StatelessWidget {
  final RobotController controller;

  const MappingPanel({super.key, required this.controller});

  Future<void> _showRecordPointDialog(BuildContext context) async {
    final nameCtrl = TextEditingController();
    bool asHome = false;

    final confirmed = await showDialog<bool>(
      context: context,
      builder: (ctx) {
        return StatefulBuilder(
          builder: (ctx, setModalState) {
            return AlertDialog(
              title: const Text('记录当前点位'),
              content: SingleChildScrollView(
                child: Column(
                  mainAxisSize: MainAxisSize.min,
                  children: [
                    TextField(
                      controller: nameCtrl,
                      decoration: const InputDecoration(
                        labelText: '点位名称（留空则自动编号）',
                        hintText: '例如：前台 / 走廊 / 充电桩',
                      ),
                    ),
                    const SizedBox(height: 6),
                    CheckboxListTile(
                      contentPadding: EdgeInsets.zero,
                      value: asHome,
                      title: const Text('同时设为返航点（Home）'),
                      onChanged: (v) => setModalState(() => asHome = v ?? false),
                    ),
                  ],
                ),
              ),
              actions: [
                TextButton(
                  onPressed: () => Navigator.pop(ctx, false),
                  child: const Text('取消'),
                ),
                FilledButton(
                  onPressed: () => Navigator.pop(ctx, true),
                  child: const Text('记录'),
                ),
              ],
            );
          },
        );
      },
    );

    if (confirmed == true) {
      await controller.recordCurrentPoint(
        name: nameCtrl.text,
        isHome: asHome,
      );
    }
  }

  Future<void> _showSaveMapDialog(BuildContext context) async {
    final nameCtrl = TextEditingController(text: 'floor_1');
    final confirmed = await showDialog<bool>(
      context: context,
      builder: (ctx) => AlertDialog(
        title: const Text('保存并结束建图'),
        content: TextField(
          controller: nameCtrl,
          decoration: const InputDecoration(
            labelText: '地图标识名（字母/数字/_/-）',
            hintText: 'floor_1',
          ),
        ),
        actions: [
          TextButton(
            onPressed: () => Navigator.pop(ctx, false),
            child: const Text('继续建图'),
          ),
          FilledButton(
            onPressed: () => Navigator.pop(ctx, true),
            child: const Text('保存地图'),
          ),
        ],
      ),
    );

    if (confirmed == true && nameCtrl.text.trim().isNotEmpty) {
      await controller.saveMap(nameCtrl.text.trim());
    }
  }

  @override
  Widget build(BuildContext context) {
    final points = controller.mapData?.points ?? const <WayPoint>[];
    final isSaving = controller.status.state == SysState.savingMap;

    return Container(
      decoration: const BoxDecoration(
        color: Color(0xFF171C26),
        border: Border(left: BorderSide(color: Color(0xFF2D3748))),
      ),
      padding: const EdgeInsets.all(10),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.stretch,
        children: [
          const Text(
            '建图与录点控制',
            style: TextStyle(
              fontSize: 13,
              fontWeight: FontWeight.bold,
              color: Colors.cyanAccent,
            ),
          ),
          const SizedBox(height: 8),
          FilledButton.icon(
            onPressed: isSaving ? null : () => _showRecordPointDialog(context),
            icon: const Icon(Icons.add_location_alt, size: 18),
            label: const Text('记录当前点位'),
          ),
          const SizedBox(height: 6),
          OutlinedButton.icon(
            onPressed: isSaving
                ? null
                : () => controller.setHomePoint(useCurrentPose: true),
            icon: const Icon(Icons.home, size: 18),
            label: const Text('设当前为返航点'),
          ),
          const SizedBox(height: 10),
          Text(
            '已录草稿点 (${points.length})',
            style: const TextStyle(fontSize: 12, color: Colors.white70),
          ),
          const SizedBox(height: 4),
          Expanded(
            child: points.isEmpty
                ? const Center(
                    child: Text(
                      '左手推摇杆遥控走图\n走到目标处点上方「记录当前点位」',
                      textAlign: TextAlign.center,
                      style: TextStyle(fontSize: 11, color: Colors.white38),
                    ),
                  )
                : ListView.builder(
                    itemCount: points.length,
                    itemBuilder: (_, i) {
                      final p = points[i];
                      return ListTile(
                        dense: true,
                        visualDensity: VisualDensity.compact,
                        contentPadding: EdgeInsets.zero,
                        leading: Icon(
                          p.isHome ? Icons.home : Icons.place,
                          size: 16,
                          color:
                              p.isHome ? Colors.amber : Colors.lightBlueAccent,
                        ),
                        title: Text(p.name, style: const TextStyle(fontSize: 12)),
                        subtitle: Text(
                          '(${p.x.toStringAsFixed(1)}, ${p.y.toStringAsFixed(1)})',
                          style: const TextStyle(fontSize: 10),
                        ),
                        trailing: IconButton(
                          icon: const Icon(Icons.close, size: 16),
                          onPressed:
                              isSaving ? null : () => controller.deletePoint(p.id),
                        ),
                      );
                    },
                  ),
          ),
          const Divider(height: 12),
          FilledButton.tonalIcon(
            onPressed: isSaving ? null : () => _showSaveMapDialog(context),
            icon: const Icon(Icons.save, size: 18),
            label: Text(isSaving ? '正在存图...' : '保存并完成建图'),
          ),
          const SizedBox(height: 4),
          TextButton.icon(
            onPressed: isSaving ? null : controller.cancelMapping,
            icon: const Icon(Icons.close, size: 16, color: Colors.redAccent),
            label: const Text(
              '放弃本次建图',
              style: TextStyle(color: Colors.redAccent, fontSize: 12),
            ),
          ),
        ],
      ),
    );
  }
}
