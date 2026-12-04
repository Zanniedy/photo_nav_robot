import 'package:flutter/material.dart';

import '../../models/protocol.dart';
import '../../state/robot_controller.dart';

class NavigationPanel extends StatefulWidget {
  final RobotController controller;
  final VoidCallback? onRequestInitialPose;
  final VoidCallback? onRequestMarkPoint;
  final VoidCallback? onRequestTrackDialog;
  final VoidCallback? onRequestTrackEdit;

  const NavigationPanel({
    super.key,
    required this.controller,
    this.onRequestInitialPose,
    this.onRequestMarkPoint,
    this.onRequestTrackDialog,
    this.onRequestTrackEdit,
  });

  @override
  State<NavigationPanel> createState() => _NavigationPanelState();
}

class _NavigationPanelState extends State<NavigationPanel> {
  int _navTab = 0; // 0: 点位列表, 1: 巡逻路线

  RobotController get controller => widget.controller;

  Future<void> _showQuickRecordPointDialog(BuildContext context) async {
    final nameCtrl = TextEditingController();
    bool asHome = false;
    final ok = await showDialog<bool>(
      context: context,
      builder: (ctx) => StatefulBuilder(
        builder: (ctx, setModalState) => AlertDialog(
          title: const Text('把当前机器人位置存为点位'),
          content: SingleChildScrollView(
            child: Column(
              mainAxisSize: MainAxisSize.min,
              children: [
                TextField(
                  controller: nameCtrl,
                  decoration: const InputDecoration(
                    labelText: '点位名称（留空自动编号）',
                  ),
                ),
                CheckboxListTile(
                  contentPadding: EdgeInsets.zero,
                  value: asHome,
                  title: const Text('同时设为返航点'),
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
              child: const Text('保存'),
            ),
          ],
        ),
      ),
    );
    if (ok == true) {
      await controller.recordCurrentPoint(name: nameCtrl.text, isHome: asHome);
    }
  }

  Future<void> _showCreateRouteDialog(BuildContext context) async {
    final points = controller.mapData?.points ?? const <WayPoint>[];
    if (points.isEmpty) {
      ScaffoldMessenger.of(context).showSnackBar(
        const SnackBar(content: Text('当前地图暂无点位，请先记录或长按地图添加点位')),
      );
      return;
    }

    final nameCtrl = TextEditingController(text: '日常巡逻');
    final selectedIds = <String>[];
    bool loop = true;

    final confirmed = await showDialog<bool>(
      context: context,
      builder: (ctx) {
        return StatefulBuilder(
          builder: (ctx, setModalState) {
            return AlertDialog(
              title: const Text('新建巡逻路线（按点击顺序）'),
              content: SizedBox(
                width: 360,
                child: SingleChildScrollView(
                  child: Column(
                    mainAxisSize: MainAxisSize.min,
                    crossAxisAlignment: CrossAxisAlignment.start,
                    children: [
                      Row(
                        children: [
                          Expanded(
                            child: TextField(
                              controller: nameCtrl,
                              decoration:
                                  const InputDecoration(labelText: '路线名称'),
                            ),
                          ),
                          const SizedBox(width: 12),
                          Row(
                            mainAxisSize: MainAxisSize.min,
                            children: [
                              const Text('循环'),
                              Switch(
                                value: loop,
                                onChanged: (v) => setModalState(() => loop = v),
                              ),
                            ],
                          ),
                        ],
                      ),
                      const SizedBox(height: 8),
                      Wrap(
                        spacing: 6,
                        runSpacing: 6,
                        children: points.map((p) {
                          final order = selectedIds.indexOf(p.id);
                          return FilterChip(
                            selected: order >= 0,
                            label: Text(
                              order >= 0 ? '${order + 1}. ${p.name}' : p.name,
                            ),
                            onSelected: (sel) {
                              setModalState(() {
                                if (sel) {
                                  selectedIds.add(p.id);
                                } else {
                                  selectedIds.remove(p.id);
                                }
                              });
                            },
                          );
                        }).toList(),
                      ),
                    ],
                  ),
                ),
              ),
              actions: [
                TextButton(
                  onPressed: () => Navigator.pop(ctx, false),
                  child: const Text('取消'),
                ),
                FilledButton(
                  onPressed: selectedIds.isEmpty
                      ? null
                      : () => Navigator.pop(ctx, true),
                  child: const Text('保存路线'),
                ),
              ],
            );
          },
        );
      },
    );

    if (confirmed == true && selectedIds.isNotEmpty) {
      await controller.saveRoute(
        name: nameCtrl.text,
        pointIds: selectedIds,
        loop: loop,
      );
    }
  }

  Future<void> _confirmDeleteMap(BuildContext context, MapSummary m) async {
    final sizeHint = m.sizeMb > 0 ? '（约 ${m.sizeMb.toStringAsFixed(1)} MB）' : '';
    final confirmed = await showDialog<bool>(
      context: context,
      builder: (ctx) => AlertDialog(
        title: const Text('确认删除板端地图资源？'),
        content: Text(
          '将同步永久删除机器人板端地图「${m.mapName}」$sizeHint 的全部文件：\n'
          '• 3D 点云与关键帧 (map.pcd / clouds.bin / keyframes.txt)\n'
          '• 2D 栅格图 (map.pgm / map.yaml)\n'
          '• 点位、巡逻路线与先验轨道骨架 (points.json / tracks.json)\n\n'
          '此操作不可撤销，确定删除吗？',
          style: const TextStyle(fontSize: 13),
        ),
        actions: [
          TextButton(
            onPressed: () => Navigator.pop(ctx, false),
            child: const Text('取消'),
          ),
          FilledButton(
            style: FilledButton.styleFrom(backgroundColor: Colors.redAccent),
            onPressed: () => Navigator.pop(ctx, true),
            child: const Text('确认永久删除'),
          ),
        ],
      ),
    );
    if (confirmed == true) {
      await controller.deleteMap(m.mapName);
    }
  }

  Widget _buildIdleSidebar(BuildContext context) {
    final maps = controller.savedMaps;
    return Column(
      crossAxisAlignment: CrossAxisAlignment.stretch,
      children: [
        FilledButton.icon(
          onPressed: controller.connected ? controller.startMapping : null,
          icon: const Icon(Icons.radar, size: 18),
          label: const Text('开始新建图'),
        ),
        const SizedBox(height: 6),
        Row(
          children: [
            Expanded(
              child: OutlinedButton.icon(
                onPressed:
                    controller.connected ? controller.toggleManualTeleop : null,
                icon: Icon(
                  Icons.gamepad,
                  size: 16,
                  color: controller.manualTeleopOverlay
                      ? Colors.cyanAccent
                      : Colors.white70,
                ),
                label: Text(
                  controller.manualTeleopOverlay ? '收起摇杆' : '手动摇杆',
                  style: const TextStyle(fontSize: 12),
                ),
              ),
            ),
            IconButton(
              tooltip: '从车端同步地图与标点数据',
              onPressed: controller.connected ? controller.syncAllData : null,
              icon: const Icon(Icons.sync, size: 18, color: Colors.cyanAccent),
            ),
          ],
        ),
        const Divider(height: 16),
        Row(
          children: [
            Expanded(
              child: Column(
                crossAxisAlignment: CrossAxisAlignment.start,
                children: [
                  Text(
                    '车端同步地图 (${maps.length})',
                    style: const TextStyle(
                      fontSize: 12,
                      color: Colors.white70,
                      fontWeight: FontWeight.w600,
                    ),
                  ),
                  const Text(
                    '存放在机器人端，多设备连接自动同步',
                    style: TextStyle(fontSize: 10, color: Colors.white38),
                  ),
                ],
              ),
            ),
          ],
        ),
        const SizedBox(height: 6),
        Expanded(
          child: maps.isEmpty
              ? const Center(
                  child: Text(
                    '暂无已存地图\n连上后点「开始新建图」边走边建',
                    textAlign: TextAlign.center,
                    style: TextStyle(fontSize: 11, color: Colors.white38),
                  ),
                )
              : ListView.separated(
                  itemCount: maps.length,
                  separatorBuilder: (_, __) => const SizedBox(height: 6),
                  itemBuilder: (_, i) {
                    final m = maps[i];
                    return Container(
                      padding: const EdgeInsets.symmetric(
                        horizontal: 8,
                        vertical: 6,
                      ),
                      decoration: BoxDecoration(
                        color: const Color(0xFF232B3A),
                        borderRadius: BorderRadius.circular(8),
                      ),
                      child: Row(
                        children: [
                          Expanded(
                            child: Column(
                              crossAxisAlignment: CrossAxisAlignment.start,
                              children: [
                                Text(
                                  m.mapName,
                                  maxLines: 1,
                                  overflow: TextOverflow.ellipsis,
                                  style: const TextStyle(
                                    fontSize: 13,
                                    fontWeight: FontWeight.bold,
                                  ),
                                ),
                                Text(
                                  '${m.pointCount}点 · ${m.routeCount}路线'
                                  '${m.sizeMb > 0 ? " · ${m.sizeMb.toStringAsFixed(1)}MB" : ""}'
                                  '${m.hasHome ? " · 🏠" : ""}',
                                  style: const TextStyle(
                                    fontSize: 11,
                                    color: Colors.white60,
                                  ),
                                ),
                              ],
                            ),
                          ),
                          IconButton(
                            visualDensity: VisualDensity.compact,
                            tooltip: '载入画布并直接点选标点',
                            onPressed: () async {
                              await controller.previewMap(m.mapName);
                              widget.onRequestMarkPoint?.call();
                            },
                            icon: const Icon(
                              Icons.edit_location_alt,
                              size: 16,
                              color: Colors.cyanAccent,
                            ),
                          ),
                          IconButton(
                            visualDensity: VisualDensity.compact,
                            tooltip: '同步删除板端地图与点云资源',
                            onPressed: () => _confirmDeleteMap(context, m),
                            icon: const Icon(
                              Icons.delete_outline,
                              size: 16,
                              color: Colors.redAccent,
                            ),
                          ),
                          FilledButton.tonal(
                            style: FilledButton.styleFrom(
                              padding:
                                  const EdgeInsets.symmetric(horizontal: 10),
                            ),
                            onPressed: () =>
                                controller.startNavigation(m.mapName),
                            child:
                                const Text('进入', style: TextStyle(fontSize: 12)),
                          ),
                        ],
                      ),
                    );
                  },
                ),
        ),
      ],
    );
  }

  Widget _buildPointsList(String st, List<WayPoint> points) {
    final canGoto = st == SysState.navReady || st == SysState.patrolPaused;
    final canEdit = st == SysState.relocalizing || canGoto;
    if (points.isEmpty) {
      return const Center(
        child: Text(
          '暂无点位\n点「地图标点」直接点选地图，或点「录点」记录当前位置',
          textAlign: TextAlign.center,
          style: TextStyle(fontSize: 11, color: Colors.white38),
        ),
      );
    }
    return ListView.separated(
      itemCount: points.length,
      separatorBuilder: (_, __) => const SizedBox(height: 5),
      itemBuilder: (_, i) {
        final p = points[i];
        return Container(
          padding: const EdgeInsets.symmetric(horizontal: 8, vertical: 4),
          decoration: BoxDecoration(
            color: const Color(0xFF232B3A),
            borderRadius: BorderRadius.circular(8),
          ),
          child: Row(
            children: [
              GestureDetector(
                onTap: canEdit
                    ? () => controller.setHomePoint(pointId: p.id)
                    : null,
                child: Icon(
                  p.isHome ? Icons.home : Icons.place,
                  size: 18,
                  color: p.isHome ? Colors.amber : Colors.lightBlueAccent,
                ),
              ),
              const SizedBox(width: 6),
              Expanded(
                child: Text(
                  p.name,
                  maxLines: 1,
                  overflow: TextOverflow.ellipsis,
                  style: const TextStyle(fontSize: 12),
                ),
              ),
              if (canEdit)
                IconButton(
                  visualDensity: VisualDensity.compact,
                  tooltip: '删除点位',
                  onPressed: () => controller.deletePoint(p.id),
                  icon: const Icon(Icons.delete_outline, size: 15),
                ),
              if (canGoto)
                FilledButton.tonal(
                  style: FilledButton.styleFrom(
                    visualDensity: VisualDensity.compact,
                    padding: const EdgeInsets.symmetric(horizontal: 10),
                  ),
                  onPressed: () => controller.gotoPoint(p.id),
                  child: const Text('去这', style: TextStyle(fontSize: 11)),
                ),
            ],
          ),
        );
      },
    );
  }

  Widget _buildRoutesList(
    BuildContext context,
    String st,
    List<PatrolRoute> routes,
    List<WayPoint> points,
  ) {
    final canCreateRoute =
        st == SysState.navReady || st == SysState.relocalizing || st == SysState.patrolPaused;
    return ListView(
      children: [
        if (canCreateRoute)
          Padding(
            padding: const EdgeInsets.only(bottom: 6),
            child: Row(
              children: [
                Expanded(
                  child: OutlinedButton.icon(
                    onPressed: () => _showCreateRouteDialog(context),
                    icon: const Icon(Icons.add, size: 15),
                    label: const Text('新建路线', style: TextStyle(fontSize: 12)),
                  ),
                ),
                if (st == SysState.navReady && points.isNotEmpty) ...[
                  const SizedBox(width: 6),
                  Expanded(
                    child: FilledButton.tonalIcon(
                      onPressed: () => controller.startPatrol(
                        pointIds: points.map((p) => p.id).toList(),
                        loop: true,
                      ),
                      icon: const Icon(Icons.repeat, size: 15),
                      label: const Text('全点巡逻', style: TextStyle(fontSize: 12)),
                    ),
                  ),
                ],
              ],
            ),
          ),
        ...routes.map(
          (rt) => Container(
            margin: const EdgeInsets.only(bottom: 6),
            padding: const EdgeInsets.symmetric(horizontal: 8, vertical: 4),
            decoration: BoxDecoration(
              color: const Color(0xFF232B3A),
              borderRadius: BorderRadius.circular(8),
            ),
            child: Row(
              children: [
                Expanded(
                  child: Text(
                    '${rt.name} (${rt.pointIds.length}点/${rt.loop ? "循环" : "单次"})',
                    style: const TextStyle(fontSize: 12),
                  ),
                ),
                IconButton(
                  visualDensity: VisualDensity.compact,
                  onPressed: () => controller.deleteRoute(rt.id),
                  icon: const Icon(Icons.delete_outline, size: 15),
                ),
                if (st == SysState.navReady)
                  FilledButton(
                    style: FilledButton.styleFrom(
                      visualDensity: VisualDensity.compact,
                      padding: const EdgeInsets.symmetric(horizontal: 10),
                    ),
                    onPressed: () =>
                        controller.startPatrol(routeId: rt.id, loop: rt.loop),
                    child: const Text('出发', style: TextStyle(fontSize: 12)),
                  ),
              ],
            ),
          ),
        ),
      ],
    );
  }

  @override
  Widget build(BuildContext context) {
    final st = controller.status.state;
    final task = controller.status.task;
    final map = controller.mapData;
    final routes = map?.routes ?? const <PatrolRoute>[];
    final points = map?.points ?? const <WayPoint>[];

    return Container(
      decoration: const BoxDecoration(
        color: Color(0xFF171C26),
        border: Border(left: BorderSide(color: Color(0xFF2D3748))),
      ),
      padding: const EdgeInsets.all(10),
      child: st == SysState.idle
          ? _buildIdleSidebar(context)
          : Column(
              crossAxisAlignment: CrossAxisAlignment.stretch,
              children: [
                if (st == SysState.relocalizing)
                  Container(
                    padding: const EdgeInsets.all(7),
                    margin: const EdgeInsets.only(bottom: 6),
                    decoration: BoxDecoration(
                      color: const Color(0xFF2D2612),
                      borderRadius: BorderRadius.circular(8),
                    ),
                    child: Row(
                      children: [
                        const SizedBox(
                          width: 14,
                          height: 14,
                          child: CircularProgressIndicator(strokeWidth: 2),
                        ),
                        const SizedBox(width: 8),
                        const Expanded(
                          child: Text(
                            '等待 3D 重定位通过...',
                            style: TextStyle(
                              color: Colors.amberAccent,
                              fontSize: 12,
                            ),
                          ),
                        ),
                        if (widget.onRequestInitialPose != null)
                          TextButton(
                            style: TextButton.styleFrom(
                              visualDensity: VisualDensity.compact,
                              padding: const EdgeInsets.symmetric(horizontal: 6),
                            ),
                            onPressed: widget.onRequestInitialPose,
                            child: const Text(
                              '手动设初值',
                              style: TextStyle(
                                fontSize: 11.5,
                                color: Colors.amberAccent,
                                fontWeight: FontWeight.bold,
                              ),
                            ),
                          ),
                      ],
                    ),
                  ),
                if (task != null)
                  Container(
                    padding: const EdgeInsets.all(7),
                    margin: const EdgeInsets.only(bottom: 6),
                    decoration: BoxDecoration(
                      color: const Color(0xFF162A36),
                      borderRadius: BorderRadius.circular(8),
                    ),
                    child: Text(
                      '${task.kind} (${task.currentIndex + 1}/${task.total}) → ${task.targetName}'
                      '${task.suspendedByLocalization ? "\n[定位掉线暂停中]" : ""}',
                      style: const TextStyle(
                        color: Colors.cyanAccent,
                        fontSize: 12,
                        fontWeight: FontWeight.w600,
                      ),
                    ),
                  ),
                Wrap(
                  spacing: 6,
                  runSpacing: 6,
                  children: [
                    if (st == SysState.patrolling)
                      FilledButton.tonalIcon(
                        onPressed: controller.pausePatrol,
                        icon: const Icon(Icons.pause, size: 15),
                        label: const Text('暂停'),
                      ),
                    if (st == SysState.patrolPaused)
                      FilledButton.icon(
                        onPressed: controller.resumePatrol,
                        icon: const Icon(Icons.play_arrow, size: 15),
                        label: const Text('继续'),
                      ),
                    if (st == SysState.navReady ||
                        st == SysState.patrolling ||
                        st == SysState.patrolPaused)
                      FilledButton.tonalIcon(
                        onPressed: controller.returnHome,
                        icon: const Icon(Icons.home, size: 15),
                        label: const Text('返航'),
                      ),
                    if (st == SysState.patrolling ||
                        st == SysState.patrolPaused ||
                        st == SysState.returningHome)
                      OutlinedButton.icon(
                        onPressed: controller.stopTask,
                        icon: const Icon(Icons.stop, size: 15),
                        label: const Text('停止'),
                      ),
                    if (controller.canMarkPointsOnMap &&
                        widget.onRequestMarkPoint != null)
                      OutlinedButton.icon(
                        onPressed: widget.onRequestMarkPoint,
                        icon: const Icon(
                          Icons.edit_location_alt,
                          size: 15,
                          color: Colors.cyanAccent,
                        ),
                        label: const Text('地图标点'),
                      ),
                    if (st == SysState.navReady || st == SysState.patrolPaused) ...[
                      OutlinedButton.icon(
                        onPressed: () => _showQuickRecordPointDialog(context),
                        icon: const Icon(Icons.add_location_alt, size: 15),
                        label: const Text('录点'),
                      ),
                      OutlinedButton.icon(
                        onPressed: controller.toggleManualTeleop,
                        icon: Icon(
                          Icons.gamepad,
                          size: 15,
                          color: controller.manualTeleopOverlay
                              ? Colors.cyanAccent
                              : Colors.white70,
                        ),
                        label: Text(
                          controller.manualTeleopOverlay ? '关摇杆' : '摇杆',
                        ),
                      ),
                    ],
                  ],
                ),
                const SizedBox(height: 8),
                if (controller.canEditTrack)
                  Container(
                    padding: const EdgeInsets.symmetric(
                      horizontal: 8,
                      vertical: 6,
                    ),
                    margin: const EdgeInsets.only(bottom: 8),
                    decoration: BoxDecoration(
                      color: const Color(0xFF152530),
                      borderRadius: BorderRadius.circular(8),
                      border: Border.all(
                        color: controller.trackRecording
                            ? Colors.pinkAccent
                            : Colors.cyanAccent.withValues(alpha: 0.45),
                      ),
                    ),
                    child: Column(
                      crossAxisAlignment: CrossAxisAlignment.stretch,
                      children: [
                        Row(
                          children: [
                            Icon(
                              controller.trackRecording
                                  ? Icons.fiber_manual_record
                                  : Icons.alt_route,
                              size: 15,
                              color: controller.trackRecording
                                  ? Colors.pinkAccent
                                  : Colors.cyanAccent,
                            ),
                            const SizedBox(width: 5),
                            Expanded(
                              child: Text(
                                controller.trackRecording
                                    ? '录轨中 (${controller.trackRecordPoints.length}点)'
                                    : '先验轨道 (${controller.currentTrack.nodes.length}点)',
                                style: const TextStyle(
                                  fontSize: 12,
                                  fontWeight: FontWeight.w600,
                                  color: Colors.cyanAccent,
                                ),
                              ),
                            ),
                            if (widget.onRequestTrackDialog != null)
                              InkWell(
                                onTap: widget.onRequestTrackDialog,
                                child: Padding(
                                  padding: const EdgeInsets.symmetric(
                                    horizontal: 4,
                                    vertical: 2,
                                  ),
                                  child: Text(
                                    controller.trackMode ? '轨道:开 ⚙' : '自由 ⚙',
                                    style: TextStyle(
                                      fontSize: 11,
                                      color: controller.trackMode
                                          ? Colors.cyanAccent
                                          : Colors.white60,
                                    ),
                                  ),
                                ),
                              ),
                          ],
                        ),
                        const SizedBox(height: 6),
                        Wrap(
                          spacing: 6,
                          runSpacing: 6,
                          children: [
                            FilledButton.tonalIcon(
                              style: FilledButton.styleFrom(
                                visualDensity: VisualDensity.compact,
                                padding: const EdgeInsets.symmetric(horizontal: 8),
                              ),
                              onPressed: () {
                                Navigator.of(context).pop();
                                controller.autoGenerateTrack();
                              },
                              icon: const Icon(Icons.auto_fix_high, size: 14),
                              label: const Text(
                                '一键生成',
                                style: TextStyle(fontSize: 11.5),
                              ),
                            ),
                            if (widget.onRequestTrackEdit != null)
                              OutlinedButton.icon(
                                style: OutlinedButton.styleFrom(
                                  visualDensity: VisualDensity.compact,
                                  padding: const EdgeInsets.symmetric(horizontal: 8),
                                ),
                                onPressed: widget.onRequestTrackEdit,
                                icon: const Icon(Icons.edit_road, size: 14),
                                label: const Text(
                                  '手改轨道',
                                  style: TextStyle(fontSize: 11.5),
                                ),
                              ),
                            if (!controller.trackRecording)
                              OutlinedButton.icon(
                                style: OutlinedButton.styleFrom(
                                  visualDensity: VisualDensity.compact,
                                  padding: const EdgeInsets.symmetric(horizontal: 8),
                                  foregroundColor: controller.canRecordTrack
                                      ? Colors.pinkAccent.shade100
                                      : Colors.white38,
                                ),
                                onPressed: () {
                                  if (!controller.canRecordTrack) {
                                    ScaffoldMessenger.of(context).showSnackBar(
                                      const SnackBar(
                                        content: Text(
                                          '请先完成 3D 重定位（进入「已就绪」）后再开始实时录轨',
                                        ),
                                      ),
                                    );
                                    return;
                                  }
                                  Navigator.of(context).pop();
                                  controller.startTrackRecord();
                                },
                                icon: const Icon(
                                  Icons.fiber_manual_record,
                                  size: 14,
                                ),
                                label: const Text(
                                  '实时录轨',
                                  style: TextStyle(fontSize: 11.5),
                                ),
                              )
                            else
                              FilledButton.icon(
                                style: FilledButton.styleFrom(
                                  visualDensity: VisualDensity.compact,
                                  padding: const EdgeInsets.symmetric(horizontal: 8),
                                  backgroundColor: Colors.pinkAccent,
                                ),
                                onPressed: () {
                                  Navigator.of(context).pop();
                                  controller.stopTrackRecord(
                                    save: true,
                                    replace: false,
                                  );
                                },
                                icon: const Icon(Icons.stop, size: 14),
                                label: const Text(
                                  '保存录轨',
                                  style: TextStyle(fontSize: 11.5),
                                ),
                              ),
                          ],
                        ),
                      ],
                    ),
                  ),
                SegmentedButton<int>(
                  showSelectedIcon: false,
                  segments: [
                    ButtonSegment(
                      value: 0,
                      label: Text('点位 (${points.length})',
                          style: const TextStyle(fontSize: 12)),
                    ),
                    ButtonSegment(
                      value: 1,
                      label: Text('巡逻 (${routes.length})',
                          style: const TextStyle(fontSize: 12)),
                    ),
                  ],
                  selected: {_navTab},
                  onSelectionChanged: (s) => setState(() => _navTab = s.first),
                ),
                const SizedBox(height: 6),
                Expanded(
                  child: _navTab == 0
                      ? _buildPointsList(st, points)
                      : _buildRoutesList(context, st, routes, points),
                ),
                TextButton.icon(
                  onPressed: controller.stopNavigation,
                  icon: const Icon(
                    Icons.power_settings_new,
                    size: 15,
                    color: Colors.orangeAccent,
                  ),
                  label: const Text(
                    '退出当前导航地图',
                    style: TextStyle(color: Colors.orangeAccent, fontSize: 12),
                  ),
                ),
              ],
            ),
    );
  }
}
