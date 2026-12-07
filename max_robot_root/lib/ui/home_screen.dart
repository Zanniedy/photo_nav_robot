import 'package:flutter/material.dart';

import '../models/protocol.dart';
import '../services/ota_updater.dart';
import '../state/robot_controller.dart';
import 'widgets/diagnostics_dialog.dart';
import 'widgets/map_canvas.dart';
import 'widgets/mapping_panel.dart';
import 'widgets/navigation_panel.dart';
import 'widgets/virtual_joystick.dart';

class HomeScreen extends StatefulWidget {
  final RobotController controller;

  const HomeScreen({super.key, required this.controller});

  @override
  State<HomeScreen> createState() => _HomeScreenState();
}

class _TrackDraftSnapshot {
  final List<TrackNodeData> nodes;
  final List<TrackEdgeData> edges;
  final String? selectedId;

  const _TrackDraftSnapshot(this.nodes, this.edges, this.selectedId);
}

class _HomeScreenState extends State<HomeScreen> {
  final GlobalKey<ScaffoldState> _scaffoldKey = GlobalKey<ScaffoldState>();
  bool _initialPoseMode = false;
  bool _markPointMode = false;
  bool _trackEditMode = false;
  List<TrackNodeData> _draftNodes = [];
  List<TrackEdgeData> _draftEdges = [];
  double _draftCorridor = 0.75;
  String? _selectedTrackNodeId;
  final List<_TrackDraftSnapshot> _draftUndo = [];

  @override
  void initState() {
    super.initState();
    widget.controller.addListener(_onControllerUpdate);
  }

  @override
  void dispose() {
    widget.controller.removeListener(_onControllerUpdate);
    super.dispose();
  }

  void _onControllerUpdate() {
    if (!mounted) return;
    if (_initialPoseMode && !widget.controller.canSetInitialPose) {
      _initialPoseMode = false;
    }
    if (_markPointMode && !widget.controller.canMarkPointsOnMap) {
      _markPointMode = false;
    }
    if (_trackEditMode && !widget.controller.canEditTrack) {
      _trackEditMode = false;
    }
    final toast = widget.controller.consumeToast();
    if (toast != null && toast.isNotEmpty) {
      ScaffoldMessenger.of(context)
        ..hideCurrentSnackBar()
        ..showSnackBar(
          SnackBar(content: Text(toast), duration: const Duration(seconds: 2)),
        );
    }
    setState(() {});
  }

  void _toggleInitialPoseMode() {
    if (!widget.controller.canSetInitialPose) return;
    setState(() {
      _initialPoseMode = !_initialPoseMode;
      if (_initialPoseMode) {
        _markPointMode = false;
        _trackEditMode = false;
        widget.controller.stopJoystick();
      }
    });
  }

  void _toggleMarkPointMode() {
    if (!widget.controller.canMarkPointsOnMap) return;
    setState(() {
      _markPointMode = !_markPointMode;
      if (_markPointMode) {
        _initialPoseMode = false;
        _trackEditMode = false;
        widget.controller.stopJoystick();
      }
    });
  }

  void _enterTrackEditMode() {
    if (!widget.controller.canEditTrack) return;
    final tr = widget.controller.currentTrack;
    setState(() {
      _initialPoseMode = false;
      _markPointMode = false;
      _trackEditMode = true;
      _draftNodes = List<TrackNodeData>.from(tr.nodes);
      _draftEdges = List<TrackEdgeData>.from(tr.edges);
      _draftCorridor = tr.corridorHalfWidth;
      // 不默认选中队尾，避免轻点别处时从尾巴拉一条长线过来
      _selectedTrackNodeId = null;
      _draftUndo.clear();
      widget.controller.stopJoystick();
    });
  }

  void _pushDraftUndo() {
    _draftUndo.add(_TrackDraftSnapshot(
      List<TrackNodeData>.from(_draftNodes),
      List<TrackEdgeData>.from(_draftEdges),
      _selectedTrackNodeId,
    ));
    if (_draftUndo.length > 40) {
      _draftUndo.removeAt(0);
    }
  }

  void _undoTrackDraft() {
    if (_draftUndo.isEmpty) return;
    final snap = _draftUndo.removeLast();
    setState(() {
      _draftNodes = snap.nodes;
      _draftEdges = snap.edges;
      _selectedTrackNodeId = snap.selectedId;
    });
  }

  String _nextDraftNodeId() {
    final used = {for (final n in _draftNodes) n.id};
    int k = _draftNodes.length;
    while (used.contains('n$k')) {
      k++;
    }
    return 'n$k';
  }

  void _onTrackTapWorld(double wx, double wy) {
    if (!_trackEditMode) return;
    _pushDraftUndo();
    final id = _nextDraftNodeId();
    final newNode = TrackNodeData(id: id, x: wx, y: wy);

    // 空白处加点：永远自动接入距离最近的已有节点（不再从队列尾巴乱拉长线）
    String? nearestId;
    double bestD2 = double.infinity;
    for (final n in _draftNodes) {
      final dx = n.x - wx;
      final dy = n.y - wy;
      final d2 = dx * dx + dy * dy;
      if (d2 < bestD2) {
        bestD2 = d2;
        nearestId = n.id;
      }
    }

    setState(() {
      _draftNodes.add(newNode);
      if (nearestId != null) {
        _draftEdges.add(TrackEdgeData(u: nearestId, v: id));
      }
      _selectedTrackNodeId = id;
    });
  }

  void _onTrackEdgeTap(String uId, String vId, double wx, double wy) {
    if (!_trackEditMode) return;
    _pushDraftUndo();
    final id = _nextDraftNodeId();
    final newNode = TrackNodeData(id: id, x: wx, y: wy);
    setState(() {
      _draftEdges.removeWhere(
        (e) => (e.u == uId && e.v == vId) || (e.u == vId && e.v == uId),
      );
      _draftNodes.add(newNode);
      _draftEdges.add(TrackEdgeData(u: uId, v: id));
      _draftEdges.add(TrackEdgeData(u: id, v: vId));
      _selectedTrackNodeId = id;
    });
  }

  void _onTrackNodeDragStart(String nodeId) {
    if (!_trackEditMode) return;
    _pushDraftUndo();
    setState(() => _selectedTrackNodeId = nodeId);
  }

  void _onTrackNodeMoved(String nodeId, double wx, double wy) {
    if (!_trackEditMode) return;
    final idx = _draftNodes.indexWhere((n) => n.id == nodeId);
    if (idx < 0) return;
    setState(() {
      _draftNodes[idx] = TrackNodeData(id: nodeId, x: wx, y: wy);
    });
  }

  void _onTrackNodeTap(String nodeId) {
    if (!_trackEditMode) return;
    if (_selectedTrackNodeId == null) {
      setState(() => _selectedTrackNodeId = nodeId);
      return;
    }
    if (_selectedTrackNodeId == nodeId) {
      // 再次点击当前选中节点 -> 取消选中
      setState(() => _selectedTrackNodeId = null);
      return;
    }
    _pushDraftUndo();
    final prev = _selectedTrackNodeId!;
    final existingIdx = _draftEdges.indexWhere(
      (e) => (e.u == prev && e.v == nodeId) || (e.u == nodeId && e.v == prev),
    );
    setState(() {
      if (existingIdx >= 0) {
        _draftEdges.removeAt(existingIdx);
      } else {
        _draftEdges.add(TrackEdgeData(u: prev, v: nodeId));
      }
      _selectedTrackNodeId = nodeId;
    });
  }

  void _deleteSelectedTrackNode() {
    final sel = _selectedTrackNodeId;
    if (sel == null) return;
    _pushDraftUndo();
    // 若被删节点恰好是度为 2 的中间节点 (a — sel — b)，自动桥接 a — b 不剪断轨道
    final neighbors = <String>[];
    for (final e in _draftEdges) {
      if (e.u == sel) {
        neighbors.add(e.v);
      } else if (e.v == sel) {
        neighbors.add(e.u);
      }
    }
    setState(() {
      _draftNodes.removeWhere((n) => n.id == sel);
      _draftEdges.removeWhere((e) => e.u == sel || e.v == sel);
      if (neighbors.length == 2 && neighbors[0] != neighbors[1]) {
        final a = neighbors[0];
        final b = neighbors[1];
        final exists = _draftEdges.any(
          (e) => (e.u == a && e.v == b) || (e.u == b && e.v == a),
        );
        if (!exists) {
          _draftEdges.add(TrackEdgeData(u: a, v: b));
        }
      }
      _selectedTrackNodeId = null;
    });
  }

  void _clearDraftTrack() {
    if (_draftNodes.isEmpty && _draftEdges.isEmpty) return;
    _pushDraftUndo();
    setState(() {
      _draftNodes = [];
      _draftEdges = [];
      _selectedTrackNodeId = null;
    });
  }

  Future<void> _saveDraftTrack() async {
    final ok = await widget.controller.saveTrack(
      _draftNodes,
      _draftEdges,
      corridorHalfWidth: _draftCorridor,
    );
    if (ok && mounted) {
      setState(() {
        _trackEditMode = false;
      });
    }
  }

  Future<void> _showTrackDialog() async {
    final ctrl = widget.controller;
    if (!ctrl.canEditTrack) return;
    bool enabled = ctrl.trackMode;
    double corridor = ctrl.currentTrack.corridorHalfWidth;

    await showDialog<void>(
      context: context,
      builder: (ctx) => StatefulBuilder(
        builder: (ctx, setModal) {
          final tr = ctrl.currentTrack;
          final rec = ctrl.trackRecording;
          return AlertDialog(
            backgroundColor: const Color(0xFF1A202C),
            title: Row(
              children: [
                const Icon(Icons.alt_route, color: Colors.cyanAccent, size: 20),
                const SizedBox(width: 8),
                const Text('先验轨道骨架', style: TextStyle(fontSize: 16)),
                const Spacer(),
                Text(
                  '${tr.nodes.length}节点 · ${tr.edges.length}段',
                  style: const TextStyle(fontSize: 12, color: Colors.white60),
                ),
              ],
            ),
            content: SizedBox(
              width: 440,
              child: SingleChildScrollView(
                child: Column(
                  mainAxisSize: MainAxisSize.min,
                  crossAxisAlignment: CrossAxisAlignment.stretch,
                  children: [
                    SwitchListTile(
                      contentPadding: EdgeInsets.zero,
                      value: enabled,
                      activeThumbColor: Colors.cyanAccent,
                      title: const Text(
                        '启用轨道强吸附模式',
                        style: TextStyle(fontSize: 14, fontWeight: FontWeight.w600),
                      ),
                      subtitle: Text(
                        enabled
                            ? '平时死贴骨架中心走；遇行人/箱子允许在 ±${corridor.toStringAsFixed(2)}m 内绕开并回轨'
                            : '当前为自由规划模式（仅按 A*+ESDF 自由避障）',
                        style: const TextStyle(fontSize: 11.5, color: Colors.white60),
                      ),
                      onChanged: (v) async {
                        setModal(() => enabled = v);
                        await ctrl.setTrackMode(v, corridorHalfWidth: corridor);
                      },
                    ),
                    Row(
                      children: [
                        const Text(
                          '允许绕障走廊半宽',
                          style: TextStyle(fontSize: 12, color: Colors.white70),
                        ),
                        Expanded(
                          child: Slider(
                            value: corridor.clamp(0.40, 1.20),
                            min: 0.40,
                            max: 1.20,
                            divisions: 16,
                            label: '±${corridor.toStringAsFixed(2)}m',
                            onChanged: (v) => setModal(() => corridor = v),
                            onChangeEnd: (v) => ctrl.setTrackMode(
                              enabled,
                              corridorHalfWidth: v,
                            ),
                          ),
                        ),
                        Text(
                          '±${corridor.toStringAsFixed(2)}m',
                          style: const TextStyle(
                            fontSize: 12,
                            color: Colors.cyanAccent,
                            fontWeight: FontWeight.w600,
                          ),
                        ),
                      ],
                    ),
                    const Divider(height: 18, color: Colors.white12),
                    Wrap(
                      spacing: 8,
                      runSpacing: 8,
                      children: [
                        FilledButton.tonalIcon(
                          onPressed: () async {
                            Navigator.pop(ctx);
                            await ctrl.autoGenerateTrack();
                          },
                          icon: const Icon(Icons.auto_fix_high, size: 16),
                          label: const Text('建图轨迹自动生成'),
                        ),
                        FilledButton.tonalIcon(
                          onPressed: () {
                            Navigator.pop(ctx);
                            _enterTrackEditMode();
                          },
                          icon: const Icon(Icons.edit_road, size: 16),
                          label: const Text('地图手动编辑轨道'),
                        ),
                        if (!rec)
                          FilledButton.tonalIcon(
                            style: FilledButton.styleFrom(
                              backgroundColor: ctrl.canRecordTrack
                                  ? const Color(0xFF4A1530)
                                  : Colors.white10,
                              foregroundColor: ctrl.canRecordTrack
                                  ? Colors.pinkAccent.shade100
                                  : Colors.white54,
                            ),
                            onPressed: () async {
                              if (!ctrl.canRecordTrack) {
                                Navigator.pop(ctx);
                                ScaffoldMessenger.of(context)
                                  ..hideCurrentSnackBar()
                                  ..showSnackBar(
                                    const SnackBar(
                                      content: Text(
                                        '请先等待 3D 重定位完成（进入「已就绪」）后再开始实时录轨',
                                      ),
                                    ),
                                  );
                                return;
                              }
                              Navigator.pop(ctx);
                              await ctrl.startTrackRecord();
                            },
                            icon: const Icon(Icons.fiber_manual_record, size: 16),
                            label: Text(
                              ctrl.canRecordTrack
                                  ? '遥控/推车实时录轨'
                                  : '实时录轨（需先重定位）',
                            ),
                          ),
                        if (rec)
                          FilledButton.icon(
                            style: FilledButton.styleFrom(
                              backgroundColor: Colors.pinkAccent,
                            ),
                            onPressed: () async {
                              Navigator.pop(ctx);
                              await ctrl.stopTrackRecord(save: true, replace: false);
                            },
                            icon: const Icon(Icons.stop, size: 16),
                            label: const Text('结束录轨并拼接保存'),
                          ),
                      ],
                    ),
                  ],
                ),
              ),
            ),
            actions: [
              TextButton(
                onPressed: () => Navigator.pop(ctx),
                child: const Text('关闭'),
              ),
            ],
          );
        },
      ),
    );
  }

  Future<void> _handleInitialPosePicked(
    double wx,
    double wy,
    double yaw,
  ) async {
    setState(() {
      _initialPoseMode = false;
    });
    await widget.controller.setInitialPose(wx, wy, yaw);
  }

  Future<void> _showDiagnosticsDialog() async {
    if (widget.controller.connected && widget.controller.diagnostics == null) {
      widget.controller.refreshDiagnostics();
    }
    await showDialog<void>(
      context: context,
      builder: (_) => DiagnosticsDialog(controller: widget.controller),
    );
  }

  Future<void> _showConnectDialog() async {
    final ipCtrl = TextEditingController(text: widget.controller.hostIp);
    final portCtrl =
        TextEditingController(text: widget.controller.port.toString());

    final ok = await showDialog<bool>(
      context: context,
      builder: (ctx) => AlertDialog(
        title: const Text('连接 Max_robot 网关'),
        content: SingleChildScrollView(
          child: Row(
            children: [
              Expanded(
                flex: 2,
                child: TextField(
                  controller: ipCtrl,
                  decoration: const InputDecoration(
                    labelText: '机器人 / 电脑 IP',
                    hintText: '192.168.10.42',
                  ),
                ),
              ),
              const SizedBox(width: 12),
              Expanded(
                child: TextField(
                  controller: portCtrl,
                  keyboardType: TextInputType.number,
                  decoration: const InputDecoration(
                    labelText: '端口',
                    hintText: '8765',
                  ),
                ),
              ),
            ],
          ),
        ),
        actions: [
          if (widget.controller.connected)
            TextButton(
              onPressed: () {
                widget.controller.disconnect();
                Navigator.pop(ctx, false);
              },
              child: const Text(
                '断开连接',
                style: TextStyle(color: Colors.redAccent),
              ),
            ),
          TextButton(
            onPressed: () => Navigator.pop(ctx, false),
            child: const Text('取消'),
          ),
          FilledButton(
            onPressed: () => Navigator.pop(ctx, true),
            child: const Text('连接'),
          ),
        ],
      ),
    );

    if (ok == true) {
      final parsedPort = int.tryParse(portCtrl.text.trim()) ?? 8765;
      await widget.controller.connectTo(ipCtrl.text.trim(), parsedPort);
    }
  }

  Future<void> _showQuickRecordCurrentDialog() async {
    final nameCtrl = TextEditingController();
    bool asHome = false;
    final ok = await showDialog<bool>(
      context: context,
      builder: (ctx) => StatefulBuilder(
        builder: (ctx, setModalState) => AlertDialog(
          title: const Text('记录当前位置为点位'),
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
        ),
      ),
    );
    if (ok == true) {
      await widget.controller.recordCurrentPoint(
        name: nameCtrl.text,
        isHome: asHome,
      );
    }
  }

  Future<void> _showQuickSaveMapDialog() async {
    final nameCtrl = TextEditingController(text: 'floor_1');
    final ok = await showDialog<bool>(
      context: context,
      builder: (ctx) => AlertDialog(
        title: const Text('保存并完成建图'),
        content: TextField(
          controller: nameCtrl,
          decoration: const InputDecoration(
            labelText: '地图名称（字母/数字/_/-）',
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
            child: const Text('保存'),
          ),
        ],
      ),
    );
    if (ok == true && nameCtrl.text.trim().isNotEmpty) {
      await widget.controller.saveMap(nameCtrl.text.trim());
    }
  }

  Future<void> _showOtaUpdateDialog() async {
    final ctrl = widget.controller;
    final info = await ctrl.refreshOtaInfo();
    if (!mounted) return;

    double progress = 0.0;
    bool downloading = false;
    String statusText = info == null || !info.available
        ? '未检测到网关上的 Max_robot.apk（确认已连上网关主机）'
        : (info.hasUpdate
            ? '发现新安装包: ${info.buildId} (${(info.sizeBytes / (1024 * 1024)).toStringAsFixed(1)} MB)'
            : '当前已是最新包 (${info.buildId})，仍可重新覆盖安装');

    await showDialog<void>(
      context: context,
      barrierDismissible: !downloading,
      builder: (ctx) {
        return StatefulBuilder(
          builder: (ctx, setModalState) {
            Future<void> startDownload() async {
              setModalState(() {
                downloading = true;
                progress = 0.0;
                statusText = '正在从 ${ctrl.hostIp}:${ctrl.port} 拉取新版本...';
              });
              try {
                final action = await OtaUpdater.downloadAndInstall(
                  hostIp: ctrl.hostIp,
                  port: ctrl.port,
                  onProgress: (p) {
                    setModalState(() {
                      progress = p;
                    });
                  },
                );
                if (!ctx.mounted) return;
                if (action == 'NEED_PERMISSION') {
                  setModalState(() {
                    downloading = false;
                    statusText = '请在刚打开的系统设置里开启「允许安装未知应用」，返回后再点一次立即安装';
                  });
                } else {
                  Navigator.pop(ctx);
                }
              } catch (e) {
                if (!ctx.mounted) return;
                setModalState(() {
                  downloading = false;
                  statusText = '下载或安装失败: $e';
                });
              }
            }

            return AlertDialog(
              title: const Text('局域网一键远程更新 App'),
              content: SizedBox(
                width: 380,
                child: Column(
                  mainAxisSize: MainAxisSize.min,
                  crossAxisAlignment: CrossAxisAlignment.start,
                  children: [
                    Text(
                      '本机版本: $kAppBuildId',
                      style: const TextStyle(fontSize: 12, color: Colors.white60),
                    ),
                    const SizedBox(height: 6),
                    Text(statusText, style: const TextStyle(fontSize: 13)),
                    if (downloading) ...[
                      const SizedBox(height: 12),
                      LinearProgressIndicator(value: progress),
                      const SizedBox(height: 4),
                      Text(
                        '${(progress * 100).toStringAsFixed(0)}%',
                        style: const TextStyle(fontSize: 12),
                      ),
                    ],
                  ],
                ),
              ),
              actions: [
                TextButton(
                  onPressed: downloading ? null : () => Navigator.pop(ctx),
                  child: const Text('关闭'),
                ),
                FilledButton.icon(
                  onPressed: (downloading || info == null || !info.available)
                      ? null
                      : startDownload,
                  icon: const Icon(Icons.system_update, size: 18),
                  label: Text(downloading ? '下载中...' : '立即拉取并安装'),
                ),
              ],
            );
          },
        );
      },
    );
  }

  void _onPointTapped(WayPoint pt) {
    final st = widget.controller.status.state;
    showModalBottomSheet<void>(
      context: context,
      isScrollControlled: true,
      backgroundColor: const Color(0xFF1E2532),
      builder: (ctx) => SafeArea(
        child: SingleChildScrollView(
          child: Wrap(
          children: [
            ListTile(
              leading: Icon(
                pt.isHome ? Icons.home : Icons.place,
                color: pt.isHome ? Colors.amber : Colors.lightBlueAccent,
              ),
              title: Text(pt.name),
              subtitle: Text(
                '(${pt.x.toStringAsFixed(2)}, ${pt.y.toStringAsFixed(2)})',
              ),
            ),
            if (st == SysState.navReady || st == SysState.patrolPaused)
              ListTile(
                leading: const Icon(Icons.navigation, color: Colors.cyanAccent),
                title: const Text('单点导航去这里'),
                onTap: () {
                  Navigator.pop(ctx);
                  widget.controller.gotoPoint(pt.id);
                },
              ),
            if (!pt.isHome && widget.controller.canMarkPointsOnMap)
              ListTile(
                leading: const Icon(Icons.home, color: Colors.amber),
                title: const Text('设为返航点（Home）'),
                onTap: () {
                  Navigator.pop(ctx);
                  widget.controller.setHomePoint(pointId: pt.id);
                },
              ),
            if (widget.controller.canMarkPointsOnMap)
              ListTile(
                leading:
                    const Icon(Icons.delete_outline, color: Colors.redAccent),
                title: const Text('删除该点位'),
                onTap: () {
                  Navigator.pop(ctx);
                  widget.controller.deletePoint(pt.id);
                },
              ),
          ],
        ),
        ),
      ),
    );
  }

  Future<void> _showNameAndSavePointAt(double wx, double wy) async {
    final nameCtrl = TextEditingController();
    bool asHome = false;
    final ok = await showDialog<bool>(
      context: context,
      builder: (ctx) => StatefulBuilder(
        builder: (ctx, setModalState) => AlertDialog(
          title: Text(
            '在 (${wx.toStringAsFixed(2)}, ${wy.toStringAsFixed(2)}) 新建点位',
          ),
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
              child: const Text('保存点位'),
            ),
          ],
        ),
      ),
    );
    if (ok == true) {
      await widget.controller.recordPointAt(
        name: nameCtrl.text,
        x: wx,
        y: wy,
        isHome: asHome,
      );
    }
  }

  void _onMapLongPressed(double wx, double wy) {
    final ctrl = widget.controller;
    if (!ctrl.connected) return;
    final st = ctrl.status.state;
    final canGoto = st == SysState.navReady || st == SysState.patrolPaused;
    final canMark = ctrl.canMarkPointsOnMap;
    final canInit = ctrl.canSetInitialPose;
    if (!canGoto && !canMark && !canInit) return;

    showModalBottomSheet<void>(
      context: context,
      isScrollControlled: true,
      backgroundColor: const Color(0xFF1E2532),
      builder: (ctx) => SafeArea(
        child: SingleChildScrollView(
          child: Wrap(
          children: [
            ListTile(
              leading: const Icon(Icons.my_location, color: Colors.cyanAccent),
              title: Text(
                '地图坐标 (${wx.toStringAsFixed(2)}m, ${wy.toStringAsFixed(2)}m)',
              ),
            ),
            if (canInit)
              ListTile(
                leading: const Icon(Icons.explore, color: Colors.amberAccent),
                title: const Text('手动设初始位姿（按住拖车头方向）'),
                onTap: () {
                  Navigator.pop(ctx);
                  if (!_initialPoseMode) _toggleInitialPoseMode();
                },
              ),
            if (canGoto)
              ListTile(
                leading: const Icon(Icons.navigation, color: Colors.greenAccent),
                title: const Text('直接导航去这里'),
                onTap: () {
                  Navigator.pop(ctx);
                  ctrl.gotoCoordinate(wx, wy);
                },
              ),
            if (canMark)
              ListTile(
                leading: const Icon(
                  Icons.add_location_alt,
                  color: Colors.lightBlueAccent,
                ),
                title: const Text('在此位置新建点位'),
                onTap: () {
                  Navigator.pop(ctx);
                  _showNameAndSavePointAt(wx, wy);
                },
              ),
            if (canMark)
              ListTile(
                leading: const Icon(Icons.home, color: Colors.amber),
                title: const Text('设此处为返航点（Home）'),
                onTap: () {
                  Navigator.pop(ctx);
                  ctrl.setHomePoint(x: wx, y: wy);
                },
              ),
          ],
        ),
        ),
      ),
    );
  }

  List<Widget> _buildTopQuickActions(RobotController ctrl, RobotStatus st) {
    final s = st.state;
    final btnStyle = FilledButton.styleFrom(
      visualDensity: VisualDensity.compact,
      padding: const EdgeInsets.symmetric(horizontal: 10),
    );
    final outStyle = OutlinedButton.styleFrom(
      visualDensity: VisualDensity.compact,
      padding: const EdgeInsets.symmetric(horizontal: 9),
    );

    if (!ctrl.connected) {
      return const [];
    }

    if (s == SysState.idle) {
      return [
        if (ctrl.canMarkPointsOnMap) ...[
          FilledButton.tonalIcon(
            style: FilledButton.styleFrom(
              visualDensity: VisualDensity.compact,
              padding: const EdgeInsets.symmetric(horizontal: 10),
              backgroundColor: _markPointMode ? const Color(0xFF006680) : null,
            ),
            onPressed: _toggleMarkPointMode,
            icon: Icon(
              _markPointMode ? Icons.check : Icons.edit_location_alt,
              size: 15,
              color: _markPointMode ? Colors.cyanAccent : null,
            ),
            label: Text(
              _markPointMode ? '完成标点' : '地图标点',
              style: const TextStyle(fontSize: 12),
            ),
          ),
          const SizedBox(width: 6),
        ],
        FilledButton.tonalIcon(
          style: btnStyle,
          onPressed: ctrl.startMapping,
          icon: const Icon(Icons.radar, size: 15),
          label: const Text('建图', style: TextStyle(fontSize: 12)),
        ),
        const SizedBox(width: 6),
        OutlinedButton.icon(
          style: outStyle,
          onPressed: () => _scaffoldKey.currentState?.openEndDrawer(),
          icon: const Icon(Icons.map, size: 15),
          label: Text(
            '地图(${ctrl.savedMaps.length})',
            style: const TextStyle(fontSize: 12),
          ),
        ),
      ];
    }

    if (s == SysState.mapping || s == SysState.savingMap) {
      final saving = s == SysState.savingMap;
      return [
        FilledButton.tonalIcon(
          style: btnStyle,
          onPressed: saving ? null : _showQuickRecordCurrentDialog,
          icon: const Icon(Icons.add_location_alt, size: 15),
          label: const Text('记点', style: TextStyle(fontSize: 12)),
        ),
        const SizedBox(width: 6),
        if (ctrl.canMarkPointsOnMap) ...[
          OutlinedButton.icon(
            style: outStyle,
            onPressed: saving ? null : _toggleMarkPointMode,
            icon: Icon(
              _markPointMode ? Icons.check : Icons.edit_location_alt,
              size: 15,
              color: _markPointMode ? Colors.cyanAccent : null,
            ),
            label: Text(
              _markPointMode ? '完成' : '图上标点',
              style: const TextStyle(fontSize: 12),
            ),
          ),
          const SizedBox(width: 6),
        ],
        OutlinedButton.icon(
          style: outStyle,
          onPressed:
              saving ? null : () => ctrl.setHomePoint(useCurrentPose: true),
          icon: const Icon(Icons.home, size: 15, color: Colors.amber),
          label: const Text('设返航', style: TextStyle(fontSize: 12)),
        ),
        const SizedBox(width: 6),
        FilledButton.icon(
          style: btnStyle,
          onPressed: saving ? null : _showQuickSaveMapDialog,
          icon: const Icon(Icons.save, size: 15),
          label: Text(
            saving ? '存图中' : '存图',
            style: const TextStyle(fontSize: 12),
          ),
        ),
        const SizedBox(width: 4),
        IconButton(
          visualDensity: VisualDensity.compact,
          tooltip: '已录点位与建图菜单',
          onPressed: () => _scaffoldKey.currentState?.openEndDrawer(),
          icon: const Icon(Icons.menu_open, size: 20),
        ),
      ];
    }

    // 导航 / 重定位 / 巡逻 / 返航态
    return [
      if (ctrl.canSetInitialPose) ...[
        FilledButton.tonalIcon(
          style: FilledButton.styleFrom(
            visualDensity: VisualDensity.compact,
            padding: const EdgeInsets.symmetric(horizontal: 10),
            backgroundColor: (_initialPoseMode || s == SysState.relocalizing)
                ? const Color(0xFF5A3B08)
                : null,
          ),
          onPressed: _toggleInitialPoseMode,
          icon: Icon(
            _initialPoseMode ? Icons.close : Icons.explore,
            size: 15,
            color: Colors.amberAccent,
          ),
          label: Text(
            _initialPoseMode ? '取消初值' : '设初值',
            style: const TextStyle(
              fontSize: 12,
              color: Colors.amberAccent,
              fontWeight: FontWeight.w600,
            ),
          ),
        ),
        const SizedBox(width: 5),
      ],
      if (ctrl.canMarkPointsOnMap) ...[
        OutlinedButton.icon(
          style: outStyle,
          onPressed: _toggleMarkPointMode,
          icon: Icon(
            _markPointMode ? Icons.check : Icons.edit_location_alt,
            size: 15,
            color: _markPointMode ? Colors.cyanAccent : Colors.lightBlueAccent,
          ),
          label: Text(
            _markPointMode ? '完成标点' : '地图标点',
            style: const TextStyle(fontSize: 12),
          ),
        ),
        const SizedBox(width: 5),
      ],
      if (s == SysState.patrolling)
        FilledButton.tonalIcon(
          style: btnStyle,
          onPressed: ctrl.pausePatrol,
          icon: const Icon(Icons.pause, size: 15),
          label: const Text('暂停', style: TextStyle(fontSize: 12)),
        ),
      if (s == SysState.patrolPaused)
        FilledButton.icon(
          style: btnStyle,
          onPressed: ctrl.resumePatrol,
          icon: const Icon(Icons.play_arrow, size: 15),
          label: const Text('继续', style: TextStyle(fontSize: 12)),
        ),
      if (s == SysState.patrolling ||
          s == SysState.patrolPaused ||
          s == SysState.returningHome) ...[
        const SizedBox(width: 5),
        OutlinedButton(
          style: outStyle,
          onPressed: ctrl.stopTask,
          child: const Text('停止', style: TextStyle(fontSize: 12)),
        ),
      ],
      if (s == SysState.navReady ||
          s == SysState.patrolling ||
          s == SysState.patrolPaused) ...[
        const SizedBox(width: 5),
        OutlinedButton.icon(
          style: outStyle,
          onPressed: ctrl.returnHome,
          icon: const Icon(Icons.home, size: 15, color: Colors.amber),
          label: const Text('返航', style: TextStyle(fontSize: 12)),
        ),
      ],
      const SizedBox(width: 5),
      FilledButton.tonalIcon(
        style: btnStyle,
        onPressed: () => _scaffoldKey.currentState?.openEndDrawer(),
        icon: const Icon(Icons.route, size: 15),
        label: const Text('点位/巡逻', style: TextStyle(fontSize: 12)),
      ),
    ];
  }

  @override
  Widget build(BuildContext context) {
    final ctrl = widget.controller;
    final st = ctrl.status;
    final isMapping =
        st.state == SysState.mapping || st.state == SysState.savingMap;
    final hasUpdate = ctrl.otaInfo?.hasUpdate ?? false;

    return Scaffold(
      key: _scaffoldKey,
      backgroundColor: const Color(0xFF0F131A),
      endDrawer: Drawer(
        width: 300,
        backgroundColor: const Color(0xFF171C26),
        child: SafeArea(
          child: isMapping
              ? MappingPanel(controller: ctrl)
              : NavigationPanel(
                  controller: ctrl,
                  onRequestInitialPose: () {
                    Navigator.of(context).pop();
                    if (!_initialPoseMode) _toggleInitialPoseMode();
                  },
                  onRequestMarkPoint: () {
                    Navigator.of(context).pop();
                    if (!_markPointMode) _toggleMarkPointMode();
                  },
                  onRequestTrackDialog: () {
                    Navigator.of(context).pop();
                    _showTrackDialog();
                  },
                  onRequestTrackEdit: () {
                    Navigator.of(context).pop();
                    _enterTrackEditMode();
                  },
                ),
        ),
      ),
      appBar: PreferredSize(
        preferredSize: const Size.fromHeight(46),
        child: AppBar(
          toolbarHeight: 46,
          automaticallyImplyLeading: false,
          backgroundColor: const Color(0xFF171C26),
          titleSpacing: 8,
          title: InkWell(
            borderRadius: BorderRadius.circular(8),
            onTap: _showConnectDialog,
            child: Padding(
              padding: const EdgeInsets.symmetric(vertical: 4, horizontal: 4),
              child: Row(
                mainAxisSize: MainAxisSize.min,
                children: [
                  ClipRRect(
                    borderRadius: BorderRadius.circular(5),
                    child: Image.asset(
                      'assets/icon/max_robot_icon.png',
                      width: 24,
                      height: 24,
                      errorBuilder: (_, __, ___) =>
                          const Icon(Icons.smart_toy, size: 20),
                    ),
                  ),
                  const SizedBox(width: 6),
                  Icon(
                    ctrl.connected ? Icons.wifi : Icons.wifi_off,
                    size: 15,
                    color:
                        ctrl.connected ? Colors.greenAccent : Colors.redAccent,
                  ),
                  const SizedBox(width: 5),
                  Text(
                    ctrl.connected ? ctrl.hostIp : '点击连接',
                    style: const TextStyle(fontSize: 12.5),
                  ),
                  const SizedBox(width: 8),
                  Container(
                    padding:
                        const EdgeInsets.symmetric(horizontal: 7, vertical: 2),
                    decoration: BoxDecoration(
                      color: const Color(0xFF252E3E),
                      borderRadius: BorderRadius.circular(8),
                    ),
                    child: Text(
                      SysState.labelOf(st.state),
                      style: const TextStyle(
                        fontSize: 11,
                        color: Colors.cyanAccent,
                        fontWeight: FontWeight.w600,
                      ),
                    ),
                  ),
                ],
              ),
            ),
          ),
          actions: [
            ..._buildTopQuickActions(ctrl, st),
            if (ctrl.canTeleop && !isMapping)
              IconButton(
                visualDensity: VisualDensity.compact,
                tooltip: ctrl.manualTeleopOverlay ? '隐藏双摇杆' : '显示双摇杆',
                onPressed: ctrl.toggleManualTeleop,
                icon: Icon(
                  Icons.gamepad,
                  size: 18,
                  color: ctrl.manualTeleopOverlay
                      ? Colors.cyanAccent
                      : Colors.white54,
                ),
              ),
            if (ctrl.connected)
              Padding(
                padding: const EdgeInsets.symmetric(horizontal: 2, vertical: 7),
                child: Builder(
                  builder: (_) {
                    final diag = ctrl.diagnostics;
                    final overall = diag?.overall ?? 'ok';
                    final dotColor = DiagnosticsDialog.statusColor(overall);
                    final hasErr = overall == 'error';
                    final label = hasErr
                        ? '自检(${diag?.errorCount ?? 1})'
                        : (overall == 'warn' ? '自检' : '自检');
                    return OutlinedButton.icon(
                      style: OutlinedButton.styleFrom(
                        visualDensity: VisualDensity.compact,
                        padding: const EdgeInsets.symmetric(horizontal: 8),
                        minimumSize: const Size(0, 30),
                        backgroundColor: hasErr
                            ? Colors.red.withValues(alpha: 0.22)
                            : Colors.transparent,
                        side: BorderSide(
                          color: hasErr
                              ? Colors.redAccent
                              : (overall == 'warn'
                                  ? Colors.amberAccent.withValues(alpha: 0.7)
                                  : Colors.white24),
                          width: hasErr ? 1.3 : 1.0,
                        ),
                      ),
                      onPressed: _showDiagnosticsDialog,
                      icon: Container(
                        width: 7,
                        height: 7,
                        decoration: BoxDecoration(
                          color: dotColor,
                          shape: BoxShape.circle,
                        ),
                      ),
                      label: Text(
                        label,
                        style: TextStyle(
                          fontSize: 11.5,
                          color: hasErr ? Colors.redAccent.shade100 : Colors.white,
                          fontWeight: hasErr ? FontWeight.bold : FontWeight.w500,
                        ),
                      ),
                    );
                  },
                ),
              ),
            if (ctrl.connected)
              IconButton(
                visualDensity: VisualDensity.compact,
                tooltip: '从车端同步最新地图、点位与巡逻路线',
                onPressed: ctrl.syncAllData,
                icon: const Icon(
                  Icons.sync,
                  size: 18,
                  color: Colors.cyanAccent,
                ),
              ),
            IconButton(
              visualDensity: VisualDensity.compact,
              tooltip: hasUpdate ? '发现新版本，点击一键更新' : '检查远程更新',
              onPressed: _showOtaUpdateDialog,
              icon: Badge(
                isLabelVisible: hasUpdate,
                backgroundColor: Colors.amber,
                child: Icon(
                  Icons.system_update,
                  size: 18,
                  color: hasUpdate ? Colors.amberAccent : Colors.white70,
                ),
              ),
            ),
            Row(
              children: [
                const Icon(
                  Icons.battery_full,
                  size: 14,
                  color: Colors.greenAccent,
                ),
                Text(
                  '${st.batteryPct}%',
                  style: const TextStyle(fontSize: 11, color: Colors.white70),
                ),
              ],
            ),
            const SizedBox(width: 6),
            Padding(
              padding: const EdgeInsets.only(right: 8, top: 6, bottom: 6),
              child: FilledButton(
                style: FilledButton.styleFrom(
                  backgroundColor: st.estopped
                      ? Colors.orange.shade700
                      : Colors.red.shade700,
                  foregroundColor: Colors.white,
                  padding: const EdgeInsets.symmetric(horizontal: 12),
                ),
                onPressed: ctrl.connected
                    ? (st.estopped ? ctrl.releaseEstop : ctrl.triggerEstop)
                    : null,
                child: Text(
                  st.estopped ? '解除急停' : '急停',
                  style: const TextStyle(
                    fontSize: 12,
                    fontWeight: FontWeight.bold,
                  ),
                ),
              ),
            ),
          ],
        ),
      ),
      body: SafeArea(
        child: Stack(
          children: [
            // 全屏世界坐标系跟随画布（机器人默认居中）
            Positioned.fill(
              child: MapCanvas(
                mapData: ctrl.mapData,
                mapImage: ctrl.mapImage,
                robotPose: st.pose,
                planPaths: ctrl.planPaths,
                activeTargetId: st.task?.targetPointId,
                initialPoseMode: _initialPoseMode,
                markPointMode: _markPointMode,
                trackModeEnabled: ctrl.trackMode,
                trackEditMode: _trackEditMode,
                trackOverride: _trackEditMode
                    ? TrackSkeletonData(
                        enabled: ctrl.trackMode,
                        corridorHalfWidth: _draftCorridor,
                        nodes: _draftNodes,
                        edges: _draftEdges,
                      )
                    : null,
                selectedTrackNodeId: _selectedTrackNodeId,
                trackRecording: ctrl.trackRecording,
                trackRecordPoints: ctrl.trackRecordPoints,
                pendingInitialPose: ctrl.lastInitialPose,
                onPointTap: _onPointTapped,
                onMapLongPress: _onMapLongPressed,
                onMapTapToMark: _showNameAndSavePointAt,
                onTrackTapWorld: _onTrackTapWorld,
                onTrackNodeTap: _onTrackNodeTap,
                onTrackEdgeTap: _onTrackEdgeTap,
                onTrackNodeDragStart: _onTrackNodeDragStart,
                onTrackNodeMoved: _onTrackNodeMoved,
                onInitialPosePicked: _handleInitialPosePicked,
                onCancelInitialPoseMode: () =>
                    setState(() => _initialPoseMode = false),
                onCancelMarkPointMode: () =>
                    setState(() => _markPointMode = false),
              ),
            ),
            // 地图常驻先验轨道骨架快捷悬浮条（避免 AppBar 宽度截断，直达一键生成/手改/实时录轨/开关）
            if (ctrl.canEditTrack &&
                !_trackEditMode &&
                !ctrl.trackRecording &&
                !_initialPoseMode &&
                !_markPointMode)
              Positioned(
                top: 44,
                left: 10,
                right: 62,
                child: Align(
                  alignment: Alignment.topLeft,
                  child: SingleChildScrollView(
                    scrollDirection: Axis.horizontal,
                    child: Container(
                      padding: const EdgeInsets.symmetric(
                        horizontal: 8,
                        vertical: 4,
                      ),
                      decoration: BoxDecoration(
                        color: const Color(0xD8111A26),
                        borderRadius: BorderRadius.circular(10),
                        border: Border.all(
                          color: ctrl.currentTrack.isEmpty
                              ? Colors.amberAccent.withValues(alpha: 0.7)
                              : (ctrl.trackMode
                                  ? Colors.cyanAccent.withValues(alpha: 0.75)
                                  : Colors.white24),
                        ),
                      ),
                      child: Row(
                        mainAxisSize: MainAxisSize.min,
                        children: [
                          InkWell(
                            borderRadius: BorderRadius.circular(6),
                            onTap: _showTrackDialog,
                            child: Padding(
                              padding: const EdgeInsets.symmetric(
                                horizontal: 6,
                                vertical: 4,
                              ),
                              child: Row(
                                mainAxisSize: MainAxisSize.min,
                                children: [
                                  Icon(
                                    Icons.alt_route,
                                    size: 15,
                                    color: ctrl.currentTrack.isEmpty
                                        ? Colors.amberAccent
                                        : (ctrl.trackMode
                                            ? Colors.cyanAccent
                                            : Colors.white54),
                                  ),
                                  const SizedBox(width: 4),
                                  Text(
                                    ctrl.currentTrack.isEmpty
                                        ? '先验轨道(未生成) ⚙'
                                        : (ctrl.trackMode
                                            ? '轨道:开 (${ctrl.currentTrack.nodes.length}点) ⚙'
                                            : '自由 (${ctrl.currentTrack.nodes.length}点) ⚙'),
                                    style: TextStyle(
                                      fontSize: 11.5,
                                      fontWeight: FontWeight.w600,
                                      color: ctrl.currentTrack.isEmpty
                                          ? Colors.amberAccent
                                          : (ctrl.trackMode
                                              ? Colors.cyanAccent
                                              : Colors.white70),
                                    ),
                                  ),
                                ],
                              ),
                            ),
                          ),
                          const SizedBox(width: 4),
                          FilledButton.tonalIcon(
                            style: FilledButton.styleFrom(
                              visualDensity: VisualDensity.compact,
                              padding: const EdgeInsets.symmetric(horizontal: 8),
                              minimumSize: const Size(0, 28),
                            ),
                            onPressed: ctrl.autoGenerateTrack,
                            icon: const Icon(Icons.auto_fix_high, size: 13),
                            label: const Text(
                              '一键生成',
                              style: TextStyle(fontSize: 11),
                            ),
                          ),
                          const SizedBox(width: 4),
                          OutlinedButton.icon(
                            style: OutlinedButton.styleFrom(
                              visualDensity: VisualDensity.compact,
                              padding: const EdgeInsets.symmetric(horizontal: 8),
                              minimumSize: const Size(0, 28),
                            ),
                            onPressed: _enterTrackEditMode,
                            icon: const Icon(Icons.edit_road, size: 13),
                            label: const Text(
                              '手改',
                              style: TextStyle(fontSize: 11),
                            ),
                          ),
                          const SizedBox(width: 4),
                          OutlinedButton.icon(
                            style: OutlinedButton.styleFrom(
                              visualDensity: VisualDensity.compact,
                              padding: const EdgeInsets.symmetric(horizontal: 8),
                              minimumSize: const Size(0, 28),
                              side: BorderSide(
                                color: ctrl.canRecordTrack
                                    ? Colors.pinkAccent.withValues(alpha: 0.7)
                                    : Colors.white24,
                              ),
                              foregroundColor: ctrl.canRecordTrack
                                  ? Colors.pinkAccent.shade100
                                  : Colors.white54,
                            ),
                            onPressed: () {
                              if (!ctrl.canRecordTrack) {
                                ScaffoldMessenger.of(context)
                                  ..hideCurrentSnackBar()
                                  ..showSnackBar(
                                    const SnackBar(
                                      content: Text(
                                        '请先完成 3D 重定位（进入「已就绪」）后再开始实时录轨',
                                      ),
                                    ),
                                  );
                                return;
                              }
                              ctrl.startTrackRecord();
                            },
                            icon: const Icon(
                              Icons.fiber_manual_record,
                              size: 13,
                            ),
                            label: const Text(
                              '实时录轨',
                              style: TextStyle(fontSize: 11),
                            ),
                          ),
                        ],
                      ),
                    ),
                  ),
                ),
              ),
            // 轨道手动编辑悬浮工具条
            if (_trackEditMode)
              Positioned(
                top: 48,
                left: 10,
                right: 60,
                child: Align(
                  alignment: Alignment.topLeft,
                  child: Container(
                    padding: const EdgeInsets.symmetric(
                      horizontal: 10,
                      vertical: 6,
                    ),
                    decoration: BoxDecoration(
                      color: const Color(0xEE0A242E),
                      borderRadius: BorderRadius.circular(10),
                      border: Border.all(color: Colors.cyanAccent, width: 1.3),
                    ),
                    child: Wrap(
                      spacing: 6,
                      runSpacing: 4,
                      crossAxisAlignment: WrapCrossAlignment.center,
                      children: [
                        Text(
                          '轨道编辑 (${_draftNodes.length}点/${_draftEdges.length}段)：点边插点 · 点空白连最近 · 拖节点微调 · 点两点连/断边',
                          style: const TextStyle(
                            fontSize: 11.5,
                            color: Colors.cyanAccent,
                            fontWeight: FontWeight.w600,
                          ),
                        ),
                        OutlinedButton(
                          style: OutlinedButton.styleFrom(
                            visualDensity: VisualDensity.compact,
                            padding: const EdgeInsets.symmetric(horizontal: 8),
                          ),
                          onPressed:
                              _draftUndo.isEmpty ? null : _undoTrackDraft,
                          child: const Text('撤销', style: TextStyle(fontSize: 11)),
                        ),
                        OutlinedButton(
                          style: OutlinedButton.styleFrom(
                            visualDensity: VisualDensity.compact,
                            padding: const EdgeInsets.symmetric(horizontal: 8),
                          ),
                          onPressed: _selectedTrackNodeId == null
                              ? null
                              : _deleteSelectedTrackNode,
                          child:
                              const Text('删节点', style: TextStyle(fontSize: 11)),
                        ),
                        OutlinedButton(
                          style: OutlinedButton.styleFrom(
                            visualDensity: VisualDensity.compact,
                            padding: const EdgeInsets.symmetric(horizontal: 8),
                          ),
                          onPressed:
                              _draftNodes.isEmpty ? null : _clearDraftTrack,
                          child: const Text('清空', style: TextStyle(fontSize: 11)),
                        ),
                        TextButton(
                          style: TextButton.styleFrom(
                            visualDensity: VisualDensity.compact,
                            padding: const EdgeInsets.symmetric(horizontal: 8),
                          ),
                          onPressed: () =>
                              setState(() => _trackEditMode = false),
                          child: const Text('取消', style: TextStyle(fontSize: 11)),
                        ),
                        FilledButton(
                          style: FilledButton.styleFrom(
                            visualDensity: VisualDensity.compact,
                            padding: const EdgeInsets.symmetric(horizontal: 10),
                          ),
                          onPressed: _saveDraftTrack,
                          child: const Text(
                            '保存轨道',
                            style: TextStyle(fontSize: 11.5),
                          ),
                        ),
                      ],
                    ),
                  ),
                ),
              ),
            // 实时录轨状态悬浮条（不遮挡下方双摇杆）
            if (ctrl.trackRecording && !_trackEditMode)
              Positioned(
                top: 48,
                left: 10,
                right: 60,
                child: Align(
                  alignment: Alignment.topLeft,
                  child: Container(
                    padding: const EdgeInsets.symmetric(
                      horizontal: 10,
                      vertical: 6,
                    ),
                    decoration: BoxDecoration(
                      color: const Color(0xEE3B1024),
                      borderRadius: BorderRadius.circular(10),
                      border: Border.all(color: Colors.pinkAccent, width: 1.3),
                    ),
                    child: Wrap(
                      spacing: 6,
                      runSpacing: 4,
                      crossAxisAlignment: WrapCrossAlignment.center,
                      children: [
                        const Icon(
                          Icons.fiber_manual_record,
                          size: 14,
                          color: Colors.pinkAccent,
                        ),
                        Text(
                          '正在录轨（已采 ${ctrl.trackRecordPoints.length} 点）· 可摇杆开或推车走一圈',
                          style: TextStyle(
                            fontSize: 11.5,
                            color: Colors.pinkAccent.shade100,
                            fontWeight: FontWeight.w600,
                          ),
                        ),
                        TextButton(
                          style: TextButton.styleFrom(
                            visualDensity: VisualDensity.compact,
                            padding: const EdgeInsets.symmetric(horizontal: 8),
                          ),
                          onPressed: () => ctrl.stopTrackRecord(save: false),
                          child: const Text('放弃', style: TextStyle(fontSize: 11)),
                        ),
                        OutlinedButton(
                          style: OutlinedButton.styleFrom(
                            visualDensity: VisualDensity.compact,
                            padding: const EdgeInsets.symmetric(horizontal: 8),
                          ),
                          onPressed: () =>
                              ctrl.stopTrackRecord(save: true, replace: true),
                          child: const Text(
                            '覆盖保存',
                            style: TextStyle(fontSize: 11),
                          ),
                        ),
                        FilledButton(
                          style: FilledButton.styleFrom(
                            visualDensity: VisualDensity.compact,
                            padding: const EdgeInsets.symmetric(horizontal: 10),
                          ),
                          onPressed: () =>
                              ctrl.stopTrackRecord(save: true, replace: false),
                          child: const Text(
                            '拼接保存',
                            style: TextStyle(fontSize: 11.5),
                          ),
                        ),
                      ],
                    ),
                  ),
                ),
              ),
            // 左手圆盘摇杆：前后移动 (Vx)（设初值/标点/手动编辑轨道模式下暂隐避免遮挡地图）
            if (ctrl.showJoystick &&
                !_initialPoseMode &&
                !_markPointMode &&
                !_trackEditMode)
              Positioned(
                left: 22,
                bottom: 16,
                child: VirtualJoystick(
                  size: 148,
                  mode: JoystickMode.verticalOnly,
                  label: '前后',
                  onChanged: (_, ny) => ctrl.updateLeftThrottle(ny),
                  onReleased: ctrl.releaseLeftThrottle,
                ),
              ),
            // 底部居中：慢速精控 / 标准档 一键切换胶囊按钮
            if (ctrl.showJoystick &&
                !_initialPoseMode &&
                !_markPointMode &&
                !_trackEditMode)
              Align(
                alignment: Alignment.bottomCenter,
                child: Padding(
                  padding: const EdgeInsets.only(bottom: 18),
                  child: Row(
                    mainAxisSize: MainAxisSize.min,
                    children: [
                      ActionChip(
                        visualDensity: VisualDensity.compact,
                        backgroundColor: ctrl.fineControlMode
                            ? const Color(0xDD10363A)
                            : const Color(0xDD3A2510),
                        side: BorderSide(
                          color: ctrl.fineControlMode
                              ? const Color(0xFF00E5FF)
                              : Colors.amberAccent,
                          width: 1.2,
                        ),
                        avatar: Icon(
                          ctrl.fineControlMode ? Icons.tune : Icons.bolt,
                          size: 15,
                          color: ctrl.fineControlMode
                              ? Colors.cyanAccent
                              : Colors.amberAccent,
                        ),
                        label: Text(
                          ctrl.fineControlMode ? 'ROOT精细' : 'ROOT全速',
                          style: TextStyle(
                            fontSize: 11.5,
                            fontWeight: FontWeight.w600,
                            color: ctrl.fineControlMode
                                ? Colors.cyanAccent
                                : Colors.amberAccent,
                          ),
                        ),
                        onPressed: ctrl.toggleFineControl,
                      ),
                      const SizedBox(width: 8),
                      ActionChip(
                        visualDensity: VisualDensity.compact,
                        backgroundColor: ctrl.rawOpenLoopMode
                            ? const Color(0xDD4A141C)
                            : const Color(0xDD252E3E),
                        side: BorderSide(
                          color: ctrl.rawOpenLoopMode
                              ? Colors.redAccent
                              : Colors.white30,
                          width: 1.2,
                        ),
                        avatar: Icon(
                          ctrl.rawOpenLoopMode ? Icons.developer_board : Icons.speed,
                          size: 15,
                          color: ctrl.rawOpenLoopMode
                              ? Colors.redAccent
                              : Colors.white70,
                        ),
                        label: Text(
                          ctrl.rawOpenLoopMode ? '开环 u[-1,1]' : '闭环速度',
                          style: TextStyle(
                            fontSize: 11.5,
                            fontWeight: FontWeight.w600,
                            color: ctrl.rawOpenLoopMode
                                ? Colors.redAccent
                                : Colors.white,
                          ),
                        ),
                        onPressed: ctrl.toggleRawOpenLoopMode,
                      ),
                    ],
                  ),
                ),
              ),
            // 右手圆盘摇杆：左右转向 (Wz)
            if (ctrl.showJoystick &&
                !_initialPoseMode &&
                !_markPointMode &&
                !_trackEditMode)
              Positioned(
                right: 22,
                bottom: 16,
                child: VirtualJoystick(
                  size: 148,
                  mode: JoystickMode.horizontalOnly,
                  label: '精控转向',
                  onChanged: (nx, _) => ctrl.updateRightSteering(nx),
                  onReleased: ctrl.releaseRightSteering,
                ),
              ),
          ],
        ),
      ),
    );
  }
}
