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

class _HomeScreenState extends State<HomeScreen> {
  final GlobalKey<ScaffoldState> _scaffoldKey = GlobalKey<ScaffoldState>();
  bool _initialPoseMode = false;
  bool _markPointMode = false;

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
        widget.controller.stopJoystick();
      }
    });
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
      backgroundColor: const Color(0xFF1E2532),
      builder: (ctx) => SafeArea(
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
      backgroundColor: const Color(0xFF1E2532),
      builder: (ctx) => SafeArea(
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
                pendingInitialPose: ctrl.lastInitialPose,
                onPointTap: _onPointTapped,
                onMapLongPress: _onMapLongPressed,
                onMapTapToMark: _showNameAndSavePointAt,
                onInitialPosePicked: _handleInitialPosePicked,
                onCancelInitialPoseMode: () =>
                    setState(() => _initialPoseMode = false),
                onCancelMarkPointMode: () =>
                    setState(() => _markPointMode = false),
              ),
            ),
            // 左手圆盘摇杆：前后移动 (Vx)（设初值/标点模式下暂隐避免遮挡地图）
            if (ctrl.showJoystick && !_initialPoseMode && !_markPointMode)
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
            if (ctrl.showJoystick && !_initialPoseMode && !_markPointMode)
              Align(
                alignment: Alignment.bottomCenter,
                child: Padding(
                  padding: const EdgeInsets.only(bottom: 18),
                  child: ActionChip(
                    visualDensity: VisualDensity.compact,
                    backgroundColor: ctrl.fineControlMode
                        ? const Color(0xDD10363A)
                        : const Color(0xDD252E3E),
                    side: BorderSide(
                      color: ctrl.fineControlMode
                          ? const Color(0xFF00E5FF)
                          : Colors.white30,
                      width: 1.2,
                    ),
                    avatar: Icon(
                      ctrl.fineControlMode ? Icons.tune : Icons.speed,
                      size: 15,
                      color: ctrl.fineControlMode
                          ? Colors.cyanAccent
                          : Colors.amberAccent,
                    ),
                    label: Text(
                      ctrl.fineControlMode ? '慢速精控' : '标准速度',
                      style: TextStyle(
                        fontSize: 11.5,
                        fontWeight: FontWeight.w600,
                        color: ctrl.fineControlMode
                            ? Colors.cyanAccent
                            : Colors.white,
                      ),
                    ),
                    onPressed: ctrl.toggleFineControl,
                  ),
                ),
              ),
            // 右手圆盘摇杆：左右转向 (Wz)
            if (ctrl.showJoystick && !_initialPoseMode && !_markPointMode)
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
