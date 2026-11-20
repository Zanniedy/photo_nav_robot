# Max_robot Flutter 手机端控制应用设计规范（2026-11-19）

## 1. 目标与范围

本规范对应整体系统的 **子项目 2**：构建运行在手机本地的跨平台控制应用 **`Max_robot`**（源码目录 `mobile_app/`），通过局域网单条 WebSocket 长连接（`ws://<robot_ip>:8765`）对接 RDK X5 板端 `mobile_gateway`（子项目 1），零板端网页开销完成：

1. **实时低开销 2D 栅格地图绘制**（`zlib_u8_b64` 解压、双指缩放平移、机器人位姿箭头、点位与返航点标记、巡逻路线连线）
2. **建图与触屏虚拟摇杆遥控**（15Hz 限频发送 `2001 TELEOP_VEL`，松手立即发送零速刹停）
3. **业务点位记录、返航点（Home）设置与地图保存**
4. **地图管理、3D 重定位状态监控、路线编辑、循环/单次巡逻启停、暂停/恢复、一键返航与置顶急停**
5. **专属 `Max_robot` 应用图标与名称**（内置多分辨率 `Max_robot` 图标资源与完整 Android 清单权限配置）

---

## 2. 技术选型与零冗余依赖原则

- **框架**：Flutter 3.x / Dart 3.x（Material 3 深色工业控制台主题）。
- **核心通信与压缩**：直接使用 Dart 标准库 `dart:io`（`WebSocket.connect` 与 `zlib.decode`）+ `dart:convert` + `dart:ui`（`decodeImageFromPixels` 将栅格一次性转为 GPU 纹理 `ui.Image`），**不引入任何臃肿第三方 WebSocket 或压缩插件**，确保在任意安装 Flutter SDK 的环境零插件冲突直接 `flutter build apk`。
- **Android 局域网关键权限（`android/app/src/main/AndroidManifest.xml`）**：
  - 应用名称：`android:label="Max_robot"`
  - 图标：多密度 `mipmap-*/ic_launcher.png` 及自适应前景/背景图标（绘制现代科技风机器人头像 + `MAX` 徽章）
  - 声明 `<uses-permission android:name="android.permission.INTERNET" />`
  - 声明 `android:usesCleartextTraffic="true"`，允许 Android 9+ 局域网明文 `ws://` 连接。

---

## 3. 模块结构（`mobile_app/`）

```text
mobile_app/
├── pubspec.yaml
├── assets/
│   └── icon/max_robot_icon.png              # 512x512 高清 Max_robot 应用图标与顶栏徽标
├── android/                                 # 完整可打包 Android Gradle 配置与图标资源
│   ├── build.gradle
│   ├── settings.gradle
│   ├── gradle.properties
│   └── app/
│       ├── build.gradle
│       └── src/main/
│           ├── AndroidManifest.xml          # Max_robot 名称、INTERNET、usesCleartextTraffic
│           ├── kotlin/com/maxrobot/app/MainActivity.kt
│           └── res/mipmap-{mdpi,hdpi,xhdpi,xxhdpi,xxxhdpi}/ic_launcher.png
├── lib/
│   ├── main.dart                            # 应用入口与深色工业控制台主题
│   ├── models/
│   │   ├── protocol.dart                    # 命令码 Cmd、系统状态 SysState、状态帧/地图帧/点位/路线模型
│   │   └── grid_decoder.dart                # zlib_u8_b64 解压与 RGBA 像素缓冲转换
│   ├── services/
│   │   └── gateway_client.dart              # WebSocket 长连接、req_id 异步回执匹配、自动重连与事件流
│   ├── state/
│   │   └── robot_controller.dart            # ChangeNotifier 控制器：连接管理、15Hz 摇杆节流、全业务动作封装
│   └── ui/
│       ├── home_screen.dart                 # 单屏主控台（顶栏 + 中央地图画布 + 底部动态控制抽屉 + 悬浮摇杆）
│       └── widgets/
│           ├── map_canvas.dart              # CustomPainter 2D 栅格 + 机器人箭头 + 点位/Home/路线 + 点击交互
│           ├── virtual_joystick.dart        # 触屏虚拟摇杆（自动回中、松手归零、15Hz 发送）
│           ├── mapping_panel.dart           # 建图态操作栏（录点弹窗、设返航点、草稿点列表、保存/取消建图）
│           └── navigation_panel.dart        # 空闲态选图 + 导航/巡逻态操作栏（路线创建、巡逻启停/暂停/恢复、一键返航）
└── test/
    ├── protocol_and_grid_test.dart          # 协议序列化与 zlib_u8_b64 解码单测
    └── controller_test.dart                 # 状态流转与摇杆指令封装单测
```

---

## 4. 界面交互与命令码映射细节

### 4.1 顶栏（常驻安全与连接区）
- 左侧：`Max_robot` 图标 + 连接状态圆点 + 当前 `IP:Port`（点击弹出连接设置对话框，默认 `192.168.10.42:8765`）。
- 中间：当前 `SysState` 中文胶囊标签（如 `空闲`、`建图中`、`3D重定位中...`、`导航就绪`、`巡逻中`、`已暂停`、`返航中`、`急停锁死`）+ 电量 `100%`。
- 右侧：**高对比度红色急停按钮**：
  - 非急停时显示 `急停`，点击立即发 `9001 ESTOP`；
  - `ESTOPPED` 时闪烁显示 `解除急停`，点击发 `9002 ESTOP_RELEASE`。

### 4.2 中央 2D 地图画布（`map_canvas.dart`）
- **栅格纹理缓存**：仅当收到新的 `type == "map"` 帧时调用 `zlib.decode(base64Decode(data_b64))` 转成 RGBA 纹理 `ui.Image`（`255/-1` 未知 → 深灰 `#2A2F3A`；`0` 空闲 → 浅灰白 `#DDE3EA`；`100` 障碍墙体 → 纯黑 `#101318`），4Hz 机器人位姿刷新只重绘矢量层，手机 GPU 负载极低。
- **坐标系对齐**：因为栅格第 0 行对应世界左下角 `(origin.x, origin.y)`，而屏幕 Y 轴向下，世界坐标 `(wx, wy)` 转画布图像像素为：
  - `px = (wx - origin.x) / resolution`
  - `py = height - ((wy - origin.y) / resolution)`（栅格生成纹理时同步按行翻转 `row -> height - 1 - row`，确保与真机右手系完全一致，不镜像）。
- **交互**：`InteractiveViewer` / 手势缩放平移 + 右上角「视角跟随机器人 / 居中地图」快捷按钮；在 `NAV_READY` 或 `PATROL_PAUSED` 下点击地图上的点位气泡，弹出菜单：`去这里 (4001)`、`设为返航点 (1006)`、`删除点位 (1003)`。

### 4.3 虚拟摇杆（`virtual_joystick.dart`）
- 在 `IDLE`（手动展开摇杆时）、`MAPPING`（默认常驻显示）、`NAV_READY` / `PATROL_PAUSED`（手动微调开关打开时）可用；`PATROLLING` / `RETURNING_HOME` / `RELOCALIZING` / `ESTOPPED` 自动隐藏或禁用。
- 手指按住拖动时：归一化偏移 `(nx, ny) ∈ [-1, 1]` 映射为 `vx = -ny * maxVx`（向上推前进 `vx > 0`）、`wz = -nx * maxWz`（向左推左转逆时针 `wz > 0`），定时器每 **66ms（15Hz）** 发送一次无 `req_id` 的 `2001 TELEOP_VEL`（持续喂 RDK X5 端 300ms 看门狗）。
- 手指抬起/取消触控时：立即停止定时器并连发一次 `{"cmd": 2001, "data": {"vx": 0.0, "wz": 0.0}}` 刹停。

### 4.4 底部动态任务面板
1. **`IDLE`**：大按钮 `开始新建图 (1001)`；下方横向/列表展示 `3000 LIST_MAPS` 刷新的地图卡片（显示点位数、路线数、是否含返航点），每张卡片带 `加载导航 (3001)` 与 `删除 (3006)`。
2. **`MAPPING`**：`记当前点 (1002)`（弹窗输入点名 + 勾选「设为返航点」）、`设当前为返航点 (1006)`、`保存地图 (1004)`（弹窗输入地图英文/数字标识名）、`放弃建图 (1005)`，并展示已录草稿点芯片列表（可点 `×` 发 `1003` 删除）。
3. **`RELOCALIZING`**：显示等待 3D ScanContext 重定位动画提示 + `退出导航 (3002)`。
4. **`NAV_READY` / `PATROLLING` / `PATROL_PAUSED` / `RETURNING_HOME`**：
   - 展示当前任务进度条（例如：`巡逻中 2/4 → 茶水间 [循环]` 或 `正在返航 → 充电桩`）；
   - 动作行：
     - `NAV_READY`：`开始巡逻 (4002)`（可选已有路线或勾选点位序列 + 循环开关）、`新建路线 (3004)`、`补录当前点 (1002)`、`一键返航 (4006)`、`退出导航 (3002)`；
     - `PATROLLING`：`暂停巡逻 (4003)`、`一键返航 (4006)`、`停止任务 (4005)`；
     - `PATROL_PAUSED`：`继续巡逻 (4004)`、`一键返航 (4006)`、`停止任务 (4005)`；
     - `RETURNING_HOME`：`停止返航 (4005)`。
