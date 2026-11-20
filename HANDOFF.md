# 交接文档（2026-11-20 更新）

> 本节是当前事实的唯一入口。文档后面的内容是历史实验记录；如果与本节冲突，以本节、`docs/navigation-flow.md` 和源码为准。

## 当前结论

当前方案拆成两个真机 launch，硬件和定位/导航分开启动：

```text
MID-70 点云/底盘 IMU
  → `/robot_bringup/mid70_hardware.launch.py`
  → Zhao-LIO-X5 3D 先验地图重定位
  → /processing/odometry + map TF
  → PGM/map.yaml + Nav2 NavFn 全局规划
  → /planning/global_path
  → /scan 局部滚动栅格 + 局部 A*
  → 三阶 Catmull-Rom 局部轨迹
  → v/w/a 开环速度参考
  → localization_gate
  → /cmd_vel
  → robot_bridge 速度映射
```

Zhao-LIO-X5 后端是当前唯一信任的定位来源。当前不使用 VIO、AMCL、旧因子图里程计或其他独立定位逻辑。真机默认保持 `/robot/estop=true`，定位未可信前不解除急停。

## 当前已完成

- `ros_ws/src` 按 `input`、`processing`、`planning`、`interfaces`、`application`、`bringup`、`remote`、`legacy` 分层；VIO 包和旧 `fg_odom` 入口已删除。
- 新增 `ros_ws/src/planning/control/robot_control`，实现点云局部栅格、障碍膨胀、局部 A*、约 `3 m` 局部截断、Catmull-Rom 平滑和速度参考生成。
- `robot_nav` 的全局规划桥接节点接收 `/goal_pose`，调用 Nav2 `ComputePathToPose`，发布 `/planning/global_path`。
- 新增 `robot_bringup/launch/mid70_hardware.launch.py`：只启动 MID-70、IMU 输入和底盘桥，不启动 Zhao-LIO、Nav2 或 RViz。
- 新增 `robot_nav/launch/relocalization.launch.py`：启动静态 TF、点云 `/scan` 投影、Zhao-LIO localization、Nav2 安全闸门、全局路径桥和局部控制器。
- 后端支持从 `INITIALIZING/LOST` 开始自动匹配；RViz `2D Pose Estimate` 通过 `/initialpose` 提供可信初值后重新匹配，最终仍需点云配准验证。
- `real_navigation.launch.py` 仍保留作历史总入口，但本轮真机不要和两个拆分 launch 混用。
- 真机入口向 `robot_bridge` 传入 `cmd_wz_closed_loop=false`、`cmd_vx_adapt=false`；底盘仍保留唯一的速度查表、加速度和 jerk 平滑。
- `robot_control` 输出 `/planning/local_path`、`/planning/local_costmap`、`/planning/reference_state` 和 `/localization_gate/input_cmd_vel`。
- 本机已成功编译 `zhao_lio_core`、`zhao_lio_backend`、`zhao_lio_ros2`；全量构建会因本机缺少 Livox SDK 且无法联网下载而中断。
- 板端旧 `install_mid70` 存在 isolated/merged 路径冲突；当前保留它提供硬件依赖，使用 `install_cross8`/`install_cross9` overlay 提供新 ARM64 后端和控制器，避免误用旧头文件。
- 已通过 RDK X5 Docker 交叉编译生成 ARM64 `zhao_lio_core`、`zhao_lio_backend`、`zhao_lio_ros2/zhao_lio_node` 和 `robot_control`，部署在板端 `install_cross8`、`install_cross9`。
- 交叉编译时关闭仅用于 rosbag 回放的 `ZHAO_LIO_BUILD_REPLAY`；真机 `zhao_lio_node` 已成功链接并运行。
- **新增 RDK X5 局域网任务分拣网关（`ros_ws/src/remote/robot_remote`）**：
  - 单端口零外部依赖协议栈（`:8765` 纯 Python 3.10 标准库 RFC 6455 WebSocket + 同端口 HTTP OTA `/app/version`、`/app/Max_robot.apk`），不依赖 Web 前端、`rosbridge_server` 或 FastAPI。
  - 9 状态机（`IDLE`、`MAPPING`、`SAVING_MAP`、`RELOCALIZING`、`NAV_READY`、`PATROLLING`、`PATROL_PAUSED`、`RETURNING_HOME`、`ESTOPPED`）与 22 个整数命令码：高频遥控 `100`；在线建图/录点/设返航点/原子存图 `1001`–`1006`；切导航加载先验地图 `2001`；地图/点位/巡逻路线管理 `3000`–`3006`；单点导航/单次或循环巡逻/暂停继续/停止/手动一键返航 `4001`–`4006`；软件急停 `9001`–`9002`（电量当前固定回报 `100%`，暂不启用低电自动返航）。
  - 双通道遥控与 `300 ms` 看门狗：`IDLE`/`MAPPING` 发布 `/cmd_vel`（超时或断连立即补发零速）；`NAV_READY`/`PATROL_PAUSED` 发布 `/localization_gate/input_cmd_vel`（受重定位安全闸门保护且不被闸门 20Hz 零速覆盖）；未启 SLAM 时自动融合 `/robot/yaw` 与速度积分回传位姿。
  - 低开销 2D 栅格编码（`zlib_u8_b64`，约 `2–10 KB/帧`，建图期每 `3.0 s` 推流，进入导航推一次静态底图）；`1004 SAVE_MAP` 在 `~/max_robot/maps/<map_name>/` 原子产出 3D 地图包（`map.pcd`/`keyframes.txt`/`clouds.bin`）+ 对齐三值栅格（`map.pgm`/`map.yaml`）+ 点位路线库（`points.json`）。
  - 修复 `ros_ws/src/planning/robot_nav/scripts/localization_gate_node.py`：`/zhao_lio/backend/state` 改为 `TRANSIENT_LOCAL` QoS 订阅、拒绝 `'untrusted'` 子串、默认 `state_timeout=0.0`（适配后端仅在状态跳变时发布 latched 字符串）。
  - 提供 `pure_control.launch.py`（仅底盘串口桥 + 手机网关，不启雷达/SLAM）、`mobile_gateway.launch.py`（常驻硬件 + 网关总入口，按命令码互斥启停 `mapping_session.launch.py` / `nav_session.launch.py`）以及无硬件仿真 `mobile_gateway --mock`（带实时终端日志）。50 项 `pytest` 单测与集成测试全部通过。
- **新增 `Max_robot` 手机遥控与任务管理 App（`mobile_app/` → `Max_robot.apk`）**：
  - 自定义 `Max_robot` 图标与包名，锁定横屏（`sensorLandscape`）遥控器布局：顶部状态/任务快捷栏 + 全屏世界坐标地图画布（`Max_robot` 图标默认居中、视角随车移动、`1 m`/`5 m` 米制网格、双指缩放与 `+`/`-`/回中、长按画布任意位置直接导航/录点/设返航点）+ 底部左右双圆盘独立多点触控摇杆（左手圆盘前后控制 `Vx`，右手圆盘左右控制转向 `Wz`，`15 Hz` 混控）+ 右侧滑出抽屉（手机端闭环完成建图、地图切换删除、点位增删设返航点、巡逻路线增删启动）+ 局域网一键 OTA 下载自更新。
  - 5 项 `flutter test` 单测通过；独立工具链置于 `.android_flutter_sdk/`，一键打包脚本 `tools/build_apk.sh` 输出仓库根目录 `Max_robot.apk`（当前构建号 `20261120_002406`，约 49 MB）。

## 目录和入口

```text
ros_ws/src/input/       MID-70 驱动、输入适配、底盘桥
ros_ws/src/processing/  Zhao-LIO、点云和地图处理
ros_ws/src/planning/    robot_nav、robot_control、robot_topo_planner
ros_ws/src/bringup/     真机/仿真 launch 和配置
ros_ws/src/remote/      robot_remote 局域网手机任务分拣网关（:8765 WS + HTTP OTA）
ros_ws/src/interfaces/  ROS 消息、服务和动作
mobile_app/             Max_robot Flutter 手机横屏遥控与任务管理 App 源码
Max_robot.apk           最新编译好的 Android 安装包（配合 Max_robot.apk.version）
tools/build_apk.sh      手机 APK 一键编译与构建号写入脚本
docs/navigation-flow.md 当前导航流程、话题和安全边界
docs/superpowers/specs/ 手机任务网关与 Flutter App 设计规范文档
tools/test_relocat.sh   板端无头重定位/导航启动脚本
tools/rdk_cross_build.sh RDK X5 交叉构建和部署辅助脚本
```

拆分后的真机入口（RViz + 自定义局部控制器路线）：

```text
ros_ws/src/bringup/robot_bringup/launch/mid70_hardware.launch.py
ros_ws/src/planning/robot_nav/launch/relocalization.launch.py
```

手机网关真机入口（与上方拆分入口互斥，切勿同时运行）：

```text
ros_ws/src/remote/robot_remote/launch/pure_control.launch.py    # 仅底盘串口遥控 + 手机网关（不启雷达/SLAM）
ros_ws/src/remote/robot_remote/launch/mobile_gateway.launch.py  # 常驻硬件 + 手机网关（命令码互斥拉起建图/导航）
```

先启动硬件 launch，再启动重定位 launch。不要启动旧的 `real_navigation.launch.py`，也不要手动同时启动 `mid70.launch.py`、`processing.launch.py`、`nav2.launch.py`，否则可能重复打开雷达/串口或重复发布速度。

## 地图约定

先验地图必须来自 bag 工具链，而不是手工新建的空白地图：

```text
bag → Zhao-LIO/点云处理 → 3D 地图包 + 2D PGM
```

板端同一地图目录至少包含：

```text
map.yaml       # Nav2 全局规划
map.pgm        # map.yaml 引用的 2D 栅格
keyframes.txt  # Zhao-LIO 后端关键帧
clouds.bin     # Zhao-LIO 后端关键帧点云
map.pcd        # Zhao-LIO 3D 先验地图
```

`map.yaml/map.pgm` 只用于 Nav2 规划，不参与定位；`keyframes.txt/clouds.bin/map.pcd` 只给 Zhao-LIO 3D 重定位使用。二维地图必须有可通行空间，不能只包含占用点和未知区域。

## 板端启动

目标板：`sunrise@192.168.10.42`，ROS domain：`186`。

使用已标定外参时，板端两个终端分别执行：

```bash
# 终端 1：硬件，保持急停
source /opt/ros/humble/setup.bash
source ~/max_robot/ros_ws/install_mid70/setup.bash
export AMENT_PREFIX_PATH="$HOME/max_robot/ros_ws/install_cross9:$HOME/max_robot/ros_ws/install_cross8:${AMENT_PREFIX_PATH:-}"
export CMAKE_PREFIX_PATH="$HOME/max_robot/ros_ws/install_cross9:$HOME/max_robot/ros_ws/install_cross8:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$HOME/max_robot/ros_ws/install_cross8/lib:$HOME/max_robot/ros_ws/install_cross9/lib:${LD_LIBRARY_PATH:-}"
export ROS_DOMAIN_ID=186
export ROS_LOCALHOST_ONLY=0

ros2 launch robot_bringup mid70_hardware.launch.py \
  driver_config:=~/max_robot/config/mid70.runtime.json
```

```bash
# 终端 2：重定位/导航，不重复启动硬件
source /opt/ros/humble/setup.bash
source ~/max_robot/ros_ws/install_mid70/setup.bash
export AMENT_PREFIX_PATH="$HOME/max_robot/ros_ws/install_cross9:$HOME/max_robot/ros_ws/install_cross8:${AMENT_PREFIX_PATH:-}"
export CMAKE_PREFIX_PATH="$HOME/max_robot/ros_ws/install_cross9:$HOME/max_robot/ros_ws/install_cross8:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$HOME/max_robot/ros_ws/install_cross8/lib:$HOME/max_robot/ros_ws/install_cross9/lib:${LD_LIBRARY_PATH:-}"
export ROS_DOMAIN_ID=186
export ROS_LOCALHOST_ONLY=0

ros2 launch robot_nav relocalization.launch.py \
  map:=~/max_robot/maps/bag_mid70_20261116_195353/map.yaml \
  backend_map_path:=~/max_robot/maps/bag_mid70_20261116_195353 \
  calibration_file:=~/max_robot/config/extrinsics_valid.yaml \
  processing_config:=~/max_robot/ros_ws/install_mid70/share/robot_bringup/config/zhao_lio.yaml \
  backend_config:=~/max_robot/ros_ws/install_cross9/share/zhao_lio_ros2/config/backend.yaml
```

雷达配置必须只启用一个真实 MID-70 `broadcast_code`，不能使用 `REPLACE_WITH_MID70_CODE`。启动后另开终端持续发布急停：

```bash
ros2 topic pub --rate 5 /robot/estop std_msgs/msg/Bool "{data: true}"
```

仅做静态重定位日志测试、且尚未完成实车外参确认时，才允许：

```bash
ALLOW_CANDIDATE_EXTRINSICS=1 ~/max_robot/test_relocat.sh
```

候选外参阶段必须保持急停，不发布 goal，不让底盘运动。

## 本地无头可视化

板端不启动 RViz2；本机使用相同 domain：

```bash
source /opt/ros/humble/setup.bash
source /home/lsy/cs_project/robot/ros_ws/install/setup.bash
export ROS_DOMAIN_ID=186
export ROS_LOCALHOST_ONLY=0

rviz2 -d /home/lsy/cs_project/robot/ros_ws/src/planning/robot_nav/config/nav2_live_map.rviz
```

RViz 中使用 `2D Pose Estimate` 发布 `/initialpose` 辅助匹配；使用 `2D Goal Pose` 发布 `/goal_pose`。不要调用 Nav2 `NavigateToPose`。

先观察重定位：

```bash
ros2 topic echo /zhao_lio/backend/state
ros2 topic echo /localization_gate/status
ros2 topic echo /processing/odometry
```

只有持续看到 `state=NORMAL`、`localized=true`、`nav_ready=true`，并完成现场安全检查后，才使用 RViz `2D Goal Pose`。目标点发布到 `/goal_pose`，不要同时调用 Nav2 `NavigateToPose`。

## 安全和未完成项

- 尚未完成板端真实运动闭环验收；不能把本机编译、launch 解析或静态重定位日志当作实车导航通过。
- 首次运动只使用已标定外参、空旷区域、低速、近距离目标和现场急停；先验证停车，再验证绕障。
- `/scan` 断流超过约 `0.5 s` 时，`robot_control` 输出零速；定位状态丢失时，`localization_gate` 输出零速并暂停 Nav2。
- 自定义控制器默认开启：`enable_custom_control=true`。关闭时只保留 Nav2 规划栈，不应直接作为底盘控制验收入口。
- 当前局部避障是 `/scan` 二维投影，不是完整 3D voxel；低矮障碍、高度阈值和雷达自体回波仍需现场核验。
- `robot_bridge` 仍保留底层安全平滑和速度映射；本轮只关闭重复的线速度自适应和角速度 PI，不代表底盘控制完全移除。

## 当前验证和构建

2026-11-20 真机运行状态：

```text
硬件 launch：已启动，MID-70、robot_bridge、robot_input 正常出日志
重定位 launch：已启动，Zhao-LIO、Nav2、安全闸门、局部控制器正常出日志
LIO：/processing/odometry 约 10 Hz
后端：INITIALIZING untrusted（等待默认匹配或 RViz 初始位姿）
闸门：localized=false、nav_ready=false、持续零速
急停：/robot/estop=true
RViz2：本机已启动，配置为 map 固定坐标系
```

板端当前日志会话：硬件 launch、重定位 launch、急停 publisher；不要再启动旧的 `real_navigation.launch.py`。

本轮验证命令：

```bash
python3 -m py_compile \
  ros_ws/src/planning/control/robot_control/local_path_controller.py \
  ros_ws/src/planning/robot_nav/scripts/compute_path_to_goal.py \
  ros_ws/src/planning/robot_nav/scripts/localization_gate_node.py \
  ros_ws/src/planning/robot_nav/launch/real_navigation.launch.py
git diff --check
```

本机后端编译已验证：

```bash
export ROS_LOG_DIR=/tmp/robot_control_ros_log_verify
source /opt/ros/humble/setup.bash
source ros_ws/install/setup.bash
ros2 launch robot_nav relocalization.launch.py --show-args
```

标准 RDK X5 构建优先使用 `tools/rdk_cross_build.sh`；不要混用旧 `ros_ws/build`、`ros_ws/install` 和板端 `install_mid70`。交叉构建完成后再把 ARM64 overlay 部署到板端，不能直接把本机 x86 二进制复制到 ARM 板端（纯 Python 包 `robot_remote` 可直接在板端 `colcon build --merge-install --packages-select robot_remote` 安装到 `install_mid70`）。

## 手机任务分拣网关与 Max_robot App（2026-11-20 进度与接续指南）

### 1. 架构与命令码速查
- **单端口双协议**：`mobile_gateway` 监听 `0.0.0.0:8765`（纯标准库 `ws_transport.py`，无第三方 `websockets` 版本兼容问题）：
  - `ws://<IP>:8765`：手机端实时控制、状态（`4 Hz`）、压缩栅格地图（`zlib_u8_b64`，建图期每 `3 s`）与任务事件推送。
  - `http://<IP>:8765/app/version` & `http://<IP>:8765/app/Max_robot.apk`：手机端局域网一键检测并下载自更新 APK。
- **命令码分拣表（`protocol.py` ↔ `mobile_app/lib/models/protocol.dart`，由 `test_flutter_contract_sync.py` 自动锁死一致性）**：
  - `100 TELEOP_VEL`：双圆盘摇杆混控速度 `{vx, wz}`（左手前后控制 `Vx`，右手左右控制转向 `Wz`；`300 ms` 超时或断连自动发零速）。
  - `1001 START_MAPPING` / `1002 RECORD_POINT` / `1003 SET_HOME` / `1004 SAVE_MAP` / `1005 CANCEL_MAPPING` / `1006 DELETE_DRAFT_POINT`：在线建图、录点（支持当前车体位姿或长按地图任意坐标）、设返航点、原子保存 3D+2D 地图包到 `~/max_robot/maps/<map_name>/`。
  - `2001 START_NAV`：加载指定先验地图并拉起 `nav_session.launch.py`，进入 `RELOCALIZING` 等待 `/zhao_lio/backend/state` 变为可信 `NORMAL` 后自动切入 `NAV_READY`。
  - `3000`–`3006`：手机抽屉在线查询/删除地图、增删改点位与返航点、增删巡逻路线。
  - `4001 GOTO_POINT` / `4002 START_PATROL`（`loop=false/true` 单次或循环巡逻）/ `4003 PAUSE_PATROL` / `4004 RESUME_PATROL` / `4005 STOP_TASK` / `4006 RETURN_HOME`（手动一键返航）。
  - `9001 ESTOP_ON` / `9002 ESTOP_OFF`：软件急停与解除。
- **与自定义局部控制器的边界说明**：
  - `mobile_gateway` 的导航会话（`nav_session.launch.py`）当前通过 `nav2.launch.py`（开启 `safety_gate:=true`）+ Nav2 `NavigateToPose` Action 执行单点/巡逻/返航。
  - 若后续希望手机巡逻也统一走 `robot_control`（`/goal_pose` → `compute_path_to_goal` → 三阶 Catmull-Rom `local_path_controller`），只需将 `ros_adapter.py` 中的 `send_nav_goal` 改为发布 `/goal_pose` 并基于位姿距离判定到点即可。**切勿将 `mobile_gateway.launch.py` / `pure_control.launch.py` 与 `mid70_hardware.launch.py` / `relocalization.launch.py` 同时启动**，否则会抢占底盘串口或雷达端口。

### 2. 本机无硬件联调（`--mock`）与 APK 打包/OTA 更新
> 注意：本机装有 Miniconda（Python 3.14），编译和运行 ROS 2 Humble 包必须使用系统 `/usr/bin/python3`（Python 3.10）并剥离 Conda `PATH`。

```bash
# 1) 本机编译 robot_remote 并运行全量测试（50 项 pytest + 5 项 flutter test）
env -i HOME="$HOME" USER="$USER" PATH="/usr/bin:/bin" bash -c '
  source /opt/ros/humble/setup.bash
  cd /home/lsy/cs_project/robot/ros_ws
  colcon build --build-base build_mid70 --install-base install_mid70 --merge-install --packages-select robot_remote
  source install_mid70/setup.bash
  /usr/bin/python3 -m pytest src/remote/robot_remote/test src/planning/robot_nav/test/test_localization_gate.py -q
'

# 2) 本机启动无硬件仿真网关（带实时连接/指令/摇杆/地图推送日志 + 同端口 OTA 服务）
env -i HOME="$HOME" USER="$USER" PATH="/usr/bin:/bin" bash -c '
  source /opt/ros/humble/setup.bash
  source /home/lsy/cs_project/robot/ros_ws/install_mid70/setup.bash
  ros2 run robot_remote mobile_gateway --mock --apk-path /home/lsy/cs_project/robot/Max_robot.apk
'

# 3) 修改 Flutter 源码后一键重编 APK（产物输出至 /home/lsy/cs_project/robot/Max_robot.apk）
bash /home/lsy/cs_project/robot/tools/build_apk.sh
# 手机已在局域网安装过首版 Max_robot.apk 后，无需重传微信/数据线：在 App 顶栏点蓝色系统更新图标即可一键 OTA 覆盖升级。
```

### 3. RDK X5 板端当前同步状态与下次启动步骤
- **板端地址**：有线 `sunrise@192.168.10.42`（WiFi 局域网 IP 为 `10.178.114.227`，手机连同一 WiFi 时填 `10.178.114.227:8765`；电脑与板端同网段时也可填 `192.168.10.42:8765`）。
- **当前板端状态（截至 2026-11-20 暂停点）**：
  1. 已通过 `rsync` 将最新 `ros_ws/src/remote/robot_remote/`、`ros_ws/src/planning/robot_nav/scripts/localization_gate_node.py` 以及 `Max_robot.apk`（含 `Max_robot.apk.version`，构建号 `20261120_002406`）同步至板端 `~/max_robot/`。
  2. **尚未在板端执行 `colcon build`**，板端原有 `pts/0..2` 会话（`mid70_hardware.launch.py`、`relocalization.launch.py`、`5 Hz /robot/estop` publisher）仍未停机改动。
- **下次在板端编译并启动「纯底盘遥控」测试步骤**：
  ```bash
  ssh sunrise@192.168.10.42

  # Step 1: 停掉板端现有串口/导航会话与 5Hz 急停发布，清理 FastDDS 共享内存锁
  pkill -INT -f "ros2 launch" || true
  pkill -INT -f "ros2 topic pub.*estop" || true
  sleep 2
  rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null || true

  # Step 2: 编译安装 robot_remote（纯 Python 包，直接 merge-install 进 install_mid70）并同步修复后的 localization_gate_node.py
  source /opt/ros/humble/setup.bash
  cd ~/max_robot/ros_ws
  colcon build --build-base build_mid70 --install-base install_mid70 --merge-install --packages-select robot_remote
  cp ~/max_robot/ros_ws/src/planning/robot_nav/scripts/localization_gate_node.py \
     ~/max_robot/ros_ws/install_mid70/lib/robot_nav/localization_gate_node.py

  # Step 3A: 启动纯底盘遥控（仅串口底盘桥 + 手机网关，不启雷达/SLAM）
  source /opt/ros/humble/setup.bash
  source ~/max_robot/ros_ws/install_mid70/setup.bash
  export ROS_DOMAIN_ID=186
  export ROS_LOCALHOST_ONLY=0
  ros2 launch robot_remote pure_control.launch.py
  ```
  - **实车遥控前现场检查**：确认车体物理急停旋钮已释放，且实体航模遥控器拨杆处于允许上位机串口控制档位（否则 MCU 会忽略串口速度帧）；手机连入同一 WiFi 后在 `Max_robot` App 输入 `10.178.114.227` 端口 `8765` 连接，先低速轻推左盘（前后）与右盘（转向），松手确认 `300 ms` 内平稳归零停车。
  - **Step 3B（后续切换完整激光建图 + 录点 + 导航巡逻总入口时）**：停掉 `pure_control.launch.py`，加载 `install_cross9`/`install_cross8` 环境变量（同上文「板端启动」），执行：
    ```bash
    ros2 launch robot_remote mobile_gateway.launch.py \
      driver_config:=~/max_robot/config/mid70.runtime.json \
      calibration_file:=~/max_robot/config/extrinsics_valid.yaml
    ```

## 后续工作顺序

1. 在 RDK X5 板端按上节步骤编译 `robot_remote`，先启动 `pure_control.launch.py` 完成手机横屏双圆盘真机纯底盘前后/转向、松手零速看门狗、急停与局域网 OTA 升级验证。
2. 固化板端 `install_cross8`/`install_cross9` overlay 的部署脚本，避免每次手工覆盖 Python 安装文件。
3. 使用真实外参和真实广播码：
   - 验证局部控制器时，按拆分入口先起 `mid70_hardware.launch.py` 再起 `relocalization.launch.py`，在 RViz 检查 `/map`、TF、`/scan`、`/planning/global_path`、`/planning/local_path` 与局部栅格，做低速近距离单点闭环验收；
   - 验证手机全流程任务时，启动 `mobile_gateway.launch.py`，在手机端验证在线建图（3s 栅格推流）→ 录点/设返航点 → 原子保存 3D+2D 地图 → 切换导航重定位解锁 → 单点/巡逻/暂停继续/一键返航闭环。
4. 视现场导航效果决定是否将 `mobile_gateway` 的目标下发从 Nav2 `NavigateToPose` 统一对接到 `robot_control` 局部控制器。

## Git 收尾注意

- 提交源码、配置、启动文件和文档；不要提交 `build_*`、`install_*`、`log_*`、`.android_flutter_sdk/`、`Max_robot.apk*`、回放包或 RViz 临时文件（`.gitignore` 已配置忽略）。
- `ros_ws/src/3rdparty/spdlog`、`libpointmatcher`、`pangolin` 属于外部依赖/嵌套仓库，不要把内部历史误提交为普通源码。
- 提交前使用 `git status --short` 审核范围；不要对整个工作区执行无选择的 `git add -A`、`reset` 或清理。

## 历史实验记录

以下章节保留当时的实验上下文，不能作为当前启动说明；当前入口和限制以上文为准。

## 2026-11-17 晚：按官方 Dynablox 源码移植 ROS2 并回放

- 用户明确要求直接采用 `/home/lsy/cs_project/open_source/dynablox`，不继续用自拟时序占据算法冒充 Dynablox。
  本轮先写的简化实现已撤去，未安装或运行；新增独立 `zhao_lio_x5/dynablox_ros2/`。
- 官方提交 `44a1537a7cac953a503cde13e81ebd86de3d3ebe` 的 ever-free、clustering、tracking `.cpp` 直接参与编译；
  配套 Voxblox 为官方 `dynablox/release`。保留源码快照、许可证和 SHA256；ROS1→ROS2、参数接口和 Eigen 兼容差异见包内 `SOURCE.md`。
  未编辑用户给出的上游仓库。MID70 使用官方 Voxblox `merged` 射线积分，不套用旋转雷达的 2048×64 projective 模型。
- 读取原始 `/input/lidar`，等待 LIO TF，逐点插值产生去畸变匹配副本；原始点记录、时间、强度和附加字段完整分到
  `/dynablox/kept`、`/dynablox/dynamic`、`/dynablox/pending`。不循环接回 LIO 输入，不改 LIO 内部地图。
- 6 项 C++、2 项 ROS2 接口测试通过。10.03 秒实包采样得到100帧输出，5帧完整点记录分区校验通过；
  本机平均处理9.82 ms、最大15.11 ms，另有平均171.19 ms的TF/排队等待；初始化10次保护旁路，采样窗口无新增旁路。
  这是运行验证，不是真人过滤正确率、整个人体删除率或 X5 实时性验收。
- RViz：绿=当前保留点，红=官方物体级动态检测，黄=未分类/范围外；可开关 ever-free 种子、历史体素、原始扫描、旧LIO地图和TSDF表面。
  检测阈值沿用官方示例，强动态显示仍需用户核验误删、漏删和反光/位姿影响，未宣称人体问题已解决。
- 启动 `bash tools/run_dynablox_replay.sh`，仅本机 domain182，1倍速、不循环，旧动态过滤关闭；不启动导航或底盘。
  实验记录在 `experiments/dynablox_mid70_20261117/`。下一次先确认进程状态；不要把旧LIO地图仍有行人等同于新检测分支没输出。

### Dynablox 点云接旧 PCD→2D 工具

- `bash tools/run_dynablox_map2d.sh`：在本机 domain182 启动旧 mapper 和带 Map Z Range 的 RViz，不重复启动 bag/LIO。
- 输入 `/dynablox/static_map`，输出 `/map2d` 与 `/map2d/markers`，不是旧 `/zhao_lio/map`。
- 独立配置在 `experiments/dynablox_mid70_20261117/map2d.yaml`，初值 ground_z=0、高度0.63～1.53m、分辨率0.05m。
- 二维默认黑占用、灰未知，可勾选 Dynablox TSDF surface 对照；原 Dynablox 窗口仍用于看红绿动态检测。
- TSDF点间距0.20m，0.05m投影可能稀疏；未填洞、未推断自由空间，不能当作可直接导航的地图。
- 日志、PID及运行核验在同实验目录的 `map2d.log`、`map2d.pid`、`map2d-verification.json`；真人过滤效果待用户验收。

## 2026-11-17 今日工作：X5 点云过滤、3D→2D 与地图保存

本节只记录今天做了什么、实际结果和接下来要做什么。下方 11 月 14 日等章节保留为历史，
其中“尚未建立 zhao_lio_x5 / 尚未实现前处理”的描述已经过时，以本节为准。

### 今天已经完成

1. **整理 X5 独立源码和前处理入口。**
   - 当前已有 `zhao_lio_x5/`，包含 core、backend、ROS2 和独立的
     `zhao_lio_pointcloud_preprocessor`；点云优化集中在这个前处理包，不散落到驱动里。
   - 输入链路为 `/input/lidar → 前处理 → /zhao_lio_x5/points/optimized → LIO`。
     `/input/imu` 同时供前处理和 LIO 使用。
   - 02:57 已有基础提交 `5b4b982`（`add zhao_lio_x5 pointcloud optimization replay`）。
     此后本地动态过滤、二维工具等变更不能视为已包含在该提交中；本次没有另做提交。

2. **接好带外参的回放、IMU 辅助匹配与基础过滤。**
   - 使用 `experiments/mid70_bag_20261116_195353`，前处理与 LIO 共用
     `zhao_lio_x5/zhao_lio_ros2/config/mid70_x5_visual.yaml` 中已有的外参/对齐配置。
     本轮动态过滤没有重新标定，也没有把原来的姿态对齐改成单位旋转。
   - IMU 角速度先按 TF 转到雷达系；去畸变只用于匹配副本，输出保留原始点记录、坐标和逐点时间，
     避免 LIO 二次去畸变。平移由点云匹配估计，不直接积分加速度冒充可靠位移。
   - 按用户最终确认，基础高度过滤为 **base_link 下 -0.2～4.0 m**，最低强度 **5**，
     体素尺寸 **0.10 m**。不是 MID70 上方 1.5 m。
   - 这些值在 `zhao_lio_x5/zhao_lio_pointcloud_preprocessor/config/pointcloud_optimizer.yaml`。
     缺 TF、IMU 不完整、匹配不可信时有保护性保留和状态输出。
   - 回放补充的 `imu_link → base_link` 零偏移来自现有 URDF 模型约定，**不是实测外参标定结果**。

3. **把动态过滤从逐点变化改为整簇运动判断。**
   - 用户反馈“一个人都没滤掉”，旧方案只删局部不匹配点，不能代表整个人已删除。
   - 现默认开启：自运动补偿 → 欧氏聚类 → 跨帧关联 → 位移/速度及形状检查 → 连续确认 → 整簇删除。
     不再要求人体每个点都与旧位置不重合。
   - 主要参数：聚类半径 0.35 m、至少 8 点、运动窗口 0.30 s、位移下限 0.10 m、
     速度下限 0.25 m/s、连续确认 2 次；整帧删除比例保护为 40%。
   - 新增 RViz 点簇框、ID、速度、点数和确认状态。绿色点为保留，红色点为删除；
     原始点和累计地图在过滤视图中默认隐藏，避免旧点掩盖当前效果。

4. **迁入并接通之前的 3D→2D 工具。**
   - 当前源码：`ros_ws/src/processing/map_3d_to_2d/`；独立安装目录：`install_map_3d_to_2d/`。
   - 订阅 `/zhao_lio/map`，把指定高度区间内的点投影到 `/map2d`，分辨率 0.05 m。
     RViz 的 `Map Z Range` 面板可实时调整上下限。
   - 这里的高度是 **lio_odom 地图中相对 ground_z 的高度**，不是前处理的 base_link 高度。
   - 本轮重新打开了工具、确认接收最新地图，以及面板和二维显示订阅正常。
     插件当前链接系统 `libyaml-cpp.so.0.7`，未再遇到之前缺少 `0.9` 的加载错误。
   - 针对之前整体绿色/纹理显示异常，二维默认使用 `/map2d/markers` 显示黑色占用、灰色未知；
     标准 OccupancyGrid 仍在发布，并非只画了一个替代地图。

5. **完成测试及实际回放，但没有把冒烟测试当作真人识别验收。**
   - 28 项 C++ 测试、3 项 ROS 集成测试通过。合成人形测试可整簇删除 90 点，
     覆盖自运动、静态目标、多个运动簇、目标停止和原始点记录保留。
   - 约 69 秒实包验证：293 帧执行删除，累计删除 12992 个点观测，517 次运动簇观测；
     收到 679 次里程计、34 次地图。上述不是独立人数，也不是识别准确率。
   - 开头 20 秒也删除了 8213 点；环境是否有行人未标注，不能排除采样变化、关联错误造成的误删。
   - 随后完成整段 bag 的可视化回放；最新累计地图为 73985 点。
     本轮没有实车部署、没有启动导航或底盘运动，也没有量化验证 X5 板载实时性。

6. **按要求保存了当前地图，文件带时间戳。**
   - 保存时间：**2026-11-17 14:15:34（北京时间）**。
   - 保存目录：`experiments/maps/map_snapshot_20261117_141534_006831/`。
   - 三维：`map_3d_20261117_141534_006831.pcd`，73985 点。
     含 XYZ 和统一地图时刻 `timestamp`；该时刻是 **2026-11-16 20:01:55.188740608**，
     来自 bag 的最后地图消息，**不是每个地图点原始采样时刻**。文件名使用本次保存时间。
   - 二维：`map_2d_20261117_141534_006831.pgm` 和同名 `.yaml`，2089×3434 格，
     占用 11379 格、未知 7162247 格、自由格 0。
   - 保存的是用户滑块调整后的 **ground_z=0、z_min=0.63、z_max=1.53 m**，不是初始默认 0.10～1.50 m。
     已另存 `mapper_saved.yaml`。普通 `ros2 param dump` 仍显示初始参数，不能代替实际滑块状态。
   - 同目录有原始消息 CDR、运行参数、`metadata.json`、校验结果和 `evidence/` 验证记录。
     新增 `tools/map_snapshot.py` 用于保存和重新发布快照。
   - 已校验 PCD 坐标、地图时间及文件哈希；PGM 无损还原栅格。
     独立 domain180 中重载后，三维 ROS 消息、重新投影的二维 ROS 消息与原结果一致，PCD 字节一致。

### 还没有解决、下一步要做

- **优先验收真人过滤效果。** 找出 bag 中人员实际运动的时段，逐帧对照原始点、保留点、删除点和跟踪框，
  确认是整个人体而不是少量碎簇被删除；统计漏删、静态误删和轨迹中断。不要只继续降低阈值制造红点。
- **处理确认延迟造成的历史残影。** 当前通常约需 0.4 秒确认；确认前的点已经进入 LIO，
  本方案不会回删累计地图中的旧点。后续要决定延迟入图、静态确认后入图，还是地图端清理。
- **补强复杂场景。** 人靠墙/多人靠近会粘连，远处稀疏点、遮挡、交叉、目标刚出现可能保留；
  静止的人本就不是运动过滤目标。要用真实片段定位分割、关联或匹配失败，不能承诺“所有人都滤净”。
- **继续核验地图几何和外参。** 保存地图约覆盖 X=−15.97～86.39 m、Y=−26.05～143.56 m；
  是否符合实际行走范围、是否存在漂移或残余倾斜尚未量化验收。
  保留已有对齐配置，进一步核实真实 base_link/IMU 关系，不用压平显示掩盖问题。
- **二维地图还不是可直接导航的完整地图。** 当前只投影占用点，没有射线清空/自由空间推断，
  保存结果自由格为 0；需要按导航目标补足未知与自由空间策略，并验证低矮真实障碍不会被高度/强度阈值误删。
- **最后再做板端部署和版本收尾。** 在上述效果验证后测 X5 CPU、延迟、积压及完整负载，
  再决定部署。仓库存在大量其他未提交改动；提交时只整理相关文件，不全库 add/reset。

### 留给下一次会话的状态

- 本轮可视化使用 **ROS_DOMAIN_ID=179**：整簇过滤回放和随后打开的二维工具。
  bag 已播完，节点/RViz 在本轮工作时仍保留；下一次需重新确认进程是否仍在，不能当成永久运行服务。
- domain180 只用于保存结果的重载验证，测试结束已清理，不影响 domain179。
- 最新保存内容以该目录的 `metadata.json` 为准；PCD/PGM 是快照，不会随之后拖动滑块自动变化。
- 算法细节已有包内 README，本节不重复写启动、安装或部署操作手册。

---

以下为历史交接记录。



自主巡游。机器人按预设路线在商场公共区域自主行走，可按时段切换不同路线
与停留点位。人流密集处降低速度、延长停留时间，人流稀疏处保持移动以维持曝
光，全程不越出商场授权范围。
自动避障。通过激光雷达。遇到行人靠近先减速，距离过近则停止并语音致歉；
被围住或卡住时自主后退、转向重新规划，多次失败后原地等待并上报后台，不强行
穿越人群。
主动邀客。在机器人周边数米范围内检测停留或朝它走来的行人，用语音 发起拍照邀约。同一顾客短时间内不重复骚扰，对方拒绝或不理会时停止邀
约、让出通道



## 2026-11-14 后续开发交接：点云预处理包与 zhao_lio_x5

### 用户最新方向与实际完成状态

- 用户希望把地面相关点云处理、瓷砖反光异常点处理、动态行人点处理集中到独立点云预处理功能包，后续接在 zhao_lio 前，而不是零散堆进驱动、输入适配或可视化配置。
- 用户要求将 zhao_lio 整理到当前项目，形成 `zhao_lio_x5`。当前项目根目录是 `/home/lsy/cs_project/robot`，算法源码**已经复制在** `ros_ws/src/processing/zhao_lio/`，包括 `zhao_lio_core`、`zhao_lio_backend`、`zhao_lio_ros2`；本次尚未新增 `zhao_lio_x5` 目录或同名 ROS 包，也未实现新的预处理包。
- 上轮提出的 `robot/zhao_lio_x5/` 下保留三个 ROS 包的结构只是候选方案。**待确认 `zhao_lio_x5` 是整体源码目录名，还是单独的 ROS 集成包名，以及最终放置位置**；不能把候选目录结构当作用户已经确认的迁移方案。
- 本轮只完善本地交接文档，没有移动源码、修改包名、构建部署、同步远端或操作正在运行的机器人。下文远端进程和 RViz 状态属于上次实测留存，本轮没有再次核验。

### 预处理层的职责与边界

拟议数据流（新包名和新话题名待实现时确定，图中不代表已存在接口）：

```text
MID-70 → robot_input → /input/lidar → 点云预处理包 → 处理后点云 → zhao_lio
IMU    → robot_input → /input/imu ───────────────────────────→ zhao_lio
                              └→ 按需供预处理使用，须有有效标定和时间对齐
```

| 模块 | 拟承担职责 | 不应承担或冒充的能力 |
|---|---|---|
| 驱动 / robot_input | 采集、消息规范化、时间适配和输入检查，保留标准输入供对照 | 不在输入层静默改变外参或混入未经验证的环境过滤 |
| 点云预处理包 | 组织反光异常点过滤、地面分类/处理、动态点识别或掩码，输出处理统计 | 不伪造标定，不把降低点数等同于提升定位质量，不发布运动控制 |
| zhao_lio / X5集成层 | 保留估计器、点时间处理与地图更新职责，配置预处理接入和运行参数 | 不重复进行已经完成的补偿，不把可视化冒烟当作导航验收 |

- **地面处理**：在可信姿态与外参前提下，评估地面分类、异常高度点识别等功能；不默认删除所有地面点，也不通过强行压平地图掩盖姿态误差。IMU刚性安装、旋转/平移外参、时间同步仍是独立前置问题，不能全部归入点云过滤解决。
- **反光处理**：保留瓷砖与普通地面对照数据，验证异常点过滤与真实地面/低矮障碍保留情况；具体策略和阈值待数据验证，不预设单一强度阈值即可解决。
- **动态行人处理**：优先统一动态点标记/筛选接口，再评估跨帧或检测辅助方案。需要跨帧位姿、地图反馈的方案须明确依赖，不能假定单帧预处理即可可靠识别人；若要做到“允许参与当前感知但禁止写入静态地图”，还需估计器/地图端支持，不仅是在入口删点。
- **导航边界**：静态建图过滤分支不能直接替代实时障碍物输入；行人从静态地图中剔除，不等于导航中忽略行人。当前仍不启用 Nav2 或底盘运动。

### 后续实现应保持的输入契约

1. 预处理输入使用现有 `/input/lidar`，输出到独立话题，保留原始标准输入便于回放对比；默认不修改现有实机链路，先支持禁用过滤/旁路的对照模式。
2. 保留 PointCloud2 中 x/y/z、float64绝对秒 `timestamp` 及所保留点对应的强度、标签等字段；不得把逐点时间全部换成帧时间。若做聚合/下采样，需明确代表点及时间规则，不能随意平均时间后继续宣称满足现有输入契约。
3. 保留真实 header 时间和坐标系语义；不能只改 `frame_id` 而不变换坐标。若姿态用于地面判别，优先在内部判别后保留输出点的原坐标约定；若必须变换输出坐标，需同时调整并验证算法外参约定。
4. 先确认 zhao_lio 现有逐点时间处理和运动补偿路径，再决定新增处理位置，避免重复补偿。姿态相关处理缺少标定/时间条件时应明确报告不可用，不能静默采用单位外参作为正式结果。
5. 提供输入/输出点数、各类剔除数量、空帧/丢帧、处理耗时及配置状态；拒绝或旁路策略须可诊断，避免“看起来更干净”却已破坏输入连续性。
6. 优先用录制数据离线对照，避免再次通过多个跨机大点云订阅器制造百兆链路背压；实机验证时分别记录算法处理耗时、端到端延迟和监控自身开销。

### zhao_lio_x5 整理要求与接手顺序

1. 先确认包形态和目录位置。优先保留三个现有算法包的职责，不因总体命名要求就直接合并估计器、后端与ROS封装。
2. 明确唯一活跃源码位置；若复制到新目录，不得让同一个 colcon 工作区发现两套同名 ROS 包。选择迁移、显式隔离旧副本或独立工作区，并更新构建/同步入口，不能盲目复制后直接全量构建。
3. 保留 `LICENSE`、`SOURCE.md`、`SOURCE.sha256` 来源记录，补充X5改动与新路径说明；不改原始 `/home/lsy/cs_project/liop/zhao_lio`，不丢失当前工程已有修改，不覆盖旧实验日志。
4. 整理完成后先验证“不启用新过滤”的编译和回放基线，再添加预处理包骨架及字段/时间/坐标契约测试；依次开展地面、瓷砖反光、行人穿行对照，不同时打开所有策略后仅凭画面判断。
5. 验收应覆盖静态结构保留、动态残影、地面高度/倾斜、位姿连续性、点时间有效性和X5资源开销。没有外参和精度真值时只报告观察指标，不宣称定位精度已验收。
6. 实机部署另行进行，沿用备份、独立安装空间、急停、速度隔离和生产标定门禁；不得直接用临时单位外参替换正式配置。百兆链路、完整轨迹持续增长和输入积压仍需独立解决。

## 2026-11-14 现场总结：安装外参、地面反光与动态行人

本节记录用户查看建图后的现场反馈及下一步方向。当前完成的是远程 zhao_lio 运行、本机 RViz 可视化和资源采样；**尚未完成外参/时间标定、地面高度问题归因、反光过滤或动态行人剔除**。下述现象与原因假设不能替代标定和对照实验结论。

### 1. IMU 与雷达安装姿态不一致，地面高度存在问题

- 用户反馈：现有底盘 IMU 与雷达并非同一安装姿态，目前难以做好标定；需要重点排查姿态估计与地面倾斜、高度异常之间的关系。当前观察模式使用单位旋转、零平移临时外参，不能代表真实安装关系，也不能用当前地图判定地面真实高度。
- 后续硬件方向：考虑增加独立外置 IMU，与雷达采用可靠的刚性固定，尽量明确安装轴向，并测量两者的相对位置，特别是 Z 向高度关系。目标是获得稳定、可测量的雷达—IMU 相对姿态和位置，再进行姿态估计与地面高度验证；**外置 IMU 尚未安装、接入或验证，不是已经完成的改造**。
- 标定要求：不能把“安装姿态不同”直接判定为无法标定，也不能把“刚性绑定/已知高度差”当作完整标定。后续仍需确认坐标轴方向、完整旋转和平移外参、时间对齐及 IMU 测量单位；区分雷达—IMU 相对高度、传感器离地高度和地图坐标系 Z 值，不能仅凭一个高度差确定全部姿态与高度关系。
- 验证计划：先记录安装照片、轴向和尺寸，完成输入与标定验证，再在已知平整地面进行静止及受控运动对照，记录地面法向、拟合残差和高度随时间的变化。将外参、时间积压、估计器漂移分别排查，不预先把所有高度异常归因于某一个因素；未验证前不接管导航。
- 方案变更说明：下方 2026-11-11 的“不另接外置 IMU”是当时方案；当前新增“评估与雷达刚性固定的外置 IMU”方向，旧记录保留为历史，不代表已经切换硬件。

### 2. 光滑瓷砖地面的反光问题

- 用户反馈：光滑瓷砖地面的反光是当前建图需要处理的现场问题。需要检查疑似反射异常点、地面下方点或地面缺失的具体表现，避免将其误认为真实结构写入地图；本轮尚未做专门数据标注或定量归因。
- 验证计划：对光滑瓷砖与非反光地面做对照采集，保留原始点云、强度和可用回波信息；在姿态/地面参考可信后，再评估距离、强度、邻域及跨帧一致性等过滤候选方案。
- 验收边界：对比过滤前后的异常点残留、真实地面及低矮障碍保留情况，不直接用固定 Z 截断或单一强度阈值掩盖问题。当前未部署针对瓷砖反光的专用过滤。

### 3. 行人进入建图区域，动态目标混入地图

- 用户反馈：建图时行人误入，需避免动态人体点进入静态地图形成残影或错误障碍。当前观察链路没有启用动态行人剔除，人员检测/摄像业务仍按此前隔离要求关闭。
- 采集措施：先在无人或可控人员通行条件下采集静态基线，再单独录制行人穿行数据，区分环境结构与动态目标污染。
- 算法方向：评估跨帧动态一致性、静态点确认后入图，或有标定前提的人体检测辅助屏蔽；分别检查动态点对位姿配准和地图写入的影响，不只隐藏 RViz 显示。仅作为后续候选方案，本轮未实现。
- 验收边界：检查行人离开后的地图残影、真实静态障碍的保留及新增板载算力开销；建图剔除动态目标不能等同于导航时忽略行人，实时避障仍需保留动态障碍感知。

### 下一步优先级

1. 明确外置 IMU 刚性安装方案，建立真实安装关系与时间对齐；保留此前输入积压、百兆链路与长期轨迹消息增长问题的排查。
2. 完成姿态/外参验证后，单独定位地面倾斜与高度异常，再开展瓷砖反光对照和过滤验证。
3. 在可信静态建图基线上验证行人动态点处理，并重新测量输入、建图及新增处理模块的资源开销。

本次仅补充交接总结，不修改算法、参数、标定状态或远端运行进程；此前启动状态及实验边界见下节。

## 2026-11-14 下午：zhao_lio 已在 X5 运行，本机显示地图

- 用户后续明确要求启动 zhao_lio；在原隔离实验目录完成三包 ARM 构建并运行 `run_lio_visual_only.sh --acknowledge-uncalibrated-visual-only`。本机只留建图 RViz，配置 `experiments/mid70_nav_x5_20261114_1355/lio_visual_only.rviz`，真实截图 `rviz_lio_reduced.png`。
- **未标定观察模式**：临时单位旋转/零平移，不改生产标定门禁、不伪造 valid。输出 `/smoke/zhao_lio/{map,cloud_world,path,odom}`，固定坐标系 `smoke_odom_uncalibrated`，publish_tf=false；无 Nav2、后端回环或运动命令，急停和速度隔离继续保持，Web/无关应用仍关闭。
- 首次多订阅器测试出现输入长间隔、169m位姿发散，已停算法并保留失败日志。板端网口只有100Mbps；减少跨机大点云/完整路径重复订阅并重启估计器后，120秒复测收到1199条位姿，约9.99Hz，无非有限值/倒序，窗口内相对首个位姿最大偏移3.24cm（非精度真值）；标准IMU观测约200Hz，无此前数十秒断流。
- 复测60秒整板CPU平均19.74%、峰值24.78%；zhao_lio平均17.30%单核、RSS峰值25.60MiB，输入73.74%单核，采样器22.14%单核（包含在整板结果），CPU最高52.43°C、可用内存最低6608.48MiB、swap=0。属于本次静止/未标定场景，不是完整导航或运动建图验收。
- 当前留输入+算法+本机建图窗口供观察，采样器已退出。远端算法PID记录 `lio_visual.pid`；单独停止用 `bash stop_lio_visual_only.sh`，然后才可停输入或恢复旧业务。运行中不可 `/input/reset_time`；完整路径会持续增长，长期运行和带宽背压仍待处理。详见实验 README 的算法阶段记录。

## 2026-11-14：MID-70 / X5 真实输入冒烟与 RViz

- 用户要求同步远程、关 Web/无关业务、本机 RViz 可视化及算力记录；随后明确尚未标定，改为无运动冒烟。远端使用独立 `/home/sunrise/mid70_nav_x5_20261114_1355`，未覆盖 `~/max_robot`，旧源码/配置已备份。
- 实际发现 MID-70 `192.168.10.20`，广播码 `3GGDJ6100100691`；输入6包及驱动2包完成 ARM 构建。Web、旧 ROS 业务、桌面、摄像、蓝牙/音频等已停并记录恢复清单，SSH/网络/时钟保留；运行时 mask 重启失效。
- 真实点云已在本机 RViz2 显示，ROS domain 178；底盘速度重映射到隔离话题并持续保持软件急停，未下发目标或非零速度。未标定门禁按预期拒绝 zhao_lio；没有运行 Nav2。
- 冒烟发现 Python CustomPoint 解码/转换阻塞输入；新增经过校验的原始 CDR/NumPy 转换与标准 PointCloud2 CDR 发布，IMU 改浅拷贝，仅独立重建 header，不改变测量。最终 76 个 Python 单测、3 个 ROS 集成、16 个底盘 C++ 用例通过。
- 首帧时间锚受启动排队影响，曾持续 future 拒绝；在无下游估计器时显式 `/input/reset_time` 后恢复。最终雷达约10Hz、原始IMU 200Hz、标准IMU约198Hz；仍有明显 IMU 积压及29条累计过期拒绝，**输入实时性尚未验收，不能接管导航**。
- 最终60秒整板CPU平均13.72%、最高19.75%；输入节点70.12%单核、底盘桥接9.88%、驱动4.89%，采样器自身21.41%单核计入整板；CPU最高52.13°C，最低可用内存约6.47GiB，swap=0，BPU采样为0。这些是输入+本机显示负载，不是完整导航负载。
- 当前留真实输入和本机 RViz 供查看，无关服务保持停止；停输入及恢复旧业务命令、失败/修复记录、CSV/JSON和截图见 `experiments/mid70_nav_x5_20261114_1355/README.md`。恢复业务前先停此次输入并确认现场安全；不要直接执行旧部署脚本或重启自动导航。

## 2026-11-11：mid70 分支目录迁移与输入样板

- 已创建并切换 `mid70`；保留原有未提交改动，未做 Git 提交，未部署或操作机器人。
- 目标是 MID-70 + 底盘原有 IMU，不另接外置 IMU。新入口为 `robot_bringup`，先输入时间适配，后标定，再接处理/规划。
- 用户随后明确：样机未上电，不做实物调试；处理算法使用本机 `/home/lsy/cs_project/liop/zhao_lio`。已复制其三个源码包到 processing/zhao_lio，默认关闭处理入口，外参必须显式标记已标定才可启用；详见 `docs/zhao-lio-integration.md`。
- `ros_ws/src` 按 input / processing / planning / remote / application / interfaces / bringup 分层；映射和接口见 `docs/architecture.md`，使用说明见 `docs/mid70-input.md`。
- 下方旧交接中的路径是历史布局，查找源码请按迁移表定位；历史实验产物不改写。
- 新样板不发运动、导航或外参 TF；remote 只提供拒绝型接口，未配置后端。实际底盘桥接仍会写控制帧，显式启动需要现场安全确认。
- 旧 build/install 保留；新构建使用 build_mid70/install_mid70/log_mid70。部署脚本要求确认目录迁移，Web service 路径也已更新，不能直接覆盖正在运行的旧服务。
- 本机离线验证：50 个 Python + 117 个 C++ 用例通过；旧导航耗时断言首次失败，按原启动的 OpenMP 单线程约束重跑通过。构建、测试边界及未完成的 Web 全量回归见 `docs/mid70-validation.md`；不代表实物同步、标定或导航效果。

## 2026-11-07：IMU 异常拒绝与当前项目 topo 规划

- 用户最终确认：继续修改当前 `robot`，不是切换到 `ray-sentry-ying-`；后者仅作为 topo 架构参考，未修改该仓库。
- `robot_vio` 在线与回放共用入口现有整帧 IMU 拒绝：去估计重力后的运动加速度上限 5 m/s²、角速度模长上限 1 rad/s，并拒绝非有限数和非递增时间戳。初始化前只能做重力模长一致性筛选，仍须静止启动；参数和限制见包内 README。原始 `/robot/imu`、底盘控制和连续断流恢复未修改。
- 新增 `robot_topo_planner` Nav2 插件；`robot_nav` 源码默认全局规划改为缓存骨架图搜索，仍保留 `GridBased` ID、原控制器和局部避障。起终点连接有界，动态障碍复核边；无路径时不回退全图搜索。第一版不包含动态骨架重建，详见 `ros_ws/src/robot_topo_planner/README.md`。
- 已先在本机编译并运行测试；后续远程检查与 ARM 验证见下。源码默认值变化不代表当前机器人进程已经切换；旧交接中列出的激光退化、图外外推和 TF 保活风险仍未修复。

### 远程状态、板载算力与隔离验证

- 远程确认是 `sunrise@192.168.10.42`，D-Robotics RDK X5 V1.0，8 核 Cortex-A55，当前 CPU 频率上限 1.5GHz。`max_nav_robot` 用户服务已自启，首页、JS/CSS、登录及状态接口正常，入口 `http://192.168.10.42:8000`。
- **编译前基础模式采样**：约 30 秒 `vmstat` 加 15 秒 `mpstat/pidstat`，CPU 平均空闲 84.99%，最忙核心平均利用率约 23%；内存可用 5.8GiB / 总计 6.9GiB，swap 使用 0；CPU 约 59°C。BPU sysfs 当时读数 9%，不是持续负载统计。
- 主要进程 CPU 占用（100% = 一个核心）：`person_tracker` 61.47%，`camera_node` 40.60%，Web 10.33%。BPU 使用者为人员检测进程；CPU 与 BPU 的余量不能直接互换。
- **上述不是完整导航负载**：未设置默认地图，`nav` / `slam` 未启动，定位无数据，无巡逻或前台任务。正式配置仍是 Navfn，新的 IMU 过滤与 topo 尚未启用，不能由基础模式空闲比例推断全栈实时性。
- 用户要求编译验证后，将 `robot_vio`、`robot_topo_planner`、`robot_nav` 快照放入远程 `/tmp/robot_compile_verify_20261107_1627`，使用独立 build/install、单任务低优先级构建，不覆盖正式工作区，不重启 Web/底盘，不发送运动指令。进度和退出码分别见该目录的 `compile.log` / `compile.exit`、`verification.log` / `verification.exit`；临时目录重启后可能清理。
- ARM 原生 Release 编译三个包全部成功（单任务约 37 分钟）。GoogleTest 共 **58 个用例全部通过**：topo 10、VIO 23（含 18 个估计器/IMU 用例）、robot_nav 25；colcon 连同 10 个 CTest 条目汇总为 68 条、0 失败。插件通过 Nav2 pluginlib 加载，安装配置校验为 topo 与 IMU 5m/s²、1rad/s；这些配置只在隔离安装中生效。
- ARM 地图基准：442×329 网格压缩为 392 节点、362 边，图构建 281ms；100 次查询中参考 A* 与 topo 均有 69 条可达、漏路 0。平均查询 topo 19.0ms、参考网格 A* 36.8ms，平均展开图节点 57.1 加连接搜索 3545.6（参考 16240.5）。这是离线核心算法对照，**不是 Navfn 或实机导航时延**。
- 两段已有录制（run2 642 帧、run3 1444 帧）在 ARM 完整回放，图片逐文件 SHA256 与本机数据一致；两段均 0 重置、0 IMU 拒绝，关键帧 45 / 104。单 OpenCV 线程、关闭回环时墙钟 59.621s / 134.218s，约 **10.8fps**；前后端合计均值约 85.7 / 85.5ms，P95 129.9 / 128.6ms。无独立轨迹真值，不据此宣称定位精度。
- 用同一 run2 补测 OpenCV 四线程：35.162s、**18.3fps**，前后端合计均值 47.8ms、P95 85.9ms，进程平均约占 2.05 个核心，0 重置。该低优先级离线试验含 JPEG 解码/读写，在线节点未设置相同线程限制，不能直接等同在线帧率；但说明空闲核心不自动等于 30fps 实时能力。优先分析前端耗时、线程扩展与 BPU 适配，而非只看总 CPU 空闲。
- 仍有既存 OpenCV/TBB `libtbb.so.2` / `.12` 链接冲突警告，以及原导航测试的 dangling-else 编译警告；未在本轮修改依赖。最终 Web PID 仍为 1163、重启次数 0、HTTP 200，正式安装仍为 Navfn。结果已取回本机 `/tmp/robot_arm_verify_results_20261107.tar.gz`，SHA256 `4e7fced4c48f7349e271c3e98f23dd95d9753e7d2a07b39df3645417d57b791d`。

## 2026-11-06：定位链路排查与学习型视觉前端实验（接手先读）

### 当前目标与状态边界

- 用户当前优先级：先看清运行模式和数据流，改善视觉定位，重点关注严重激光退化时是否还能可靠定位；神经网络先做可验证的实验，不直接黑箱替换整个估计器。论文、软著和实习展示是后续目标，本轮没有完成论文创新性论证或软著材料。
- 当前工作目录 `/home/lsy/cs_project/robot`，实际分支 **`stage1-voice`**。下文旧记录中的分支、部署状态和下一步计划均是对应日期的历史信息，不代表本次现场状态。
- **本轮只做本机源码检查、离线回放和测试，没有连接机器人、发运动指令或部署。** 未改在线融合节点、估计器算法、实机默认配置；没有训练或微调神经网络。
- 已补充包说明、实验报告和离线对比工具；**没有完成整个仓库的搬迁、清理或目录重构**，不要把“整理”理解成已经删除旧代码或统一了全部入口。
- 首要结论：直接用 XFeat 描述子匹配替换 KLT 效果不理想；**XFeat 补点 + KLT 连续跟踪**更有继续研究的价值，但还不能证明精度提升，更没有解决无激光定位问题。

### 目录导航与当前数据流

| 位置 | 接手用途 |
|---|---|
| `ros_ws/src/web/` | `start.sh`、FastAPI 后端、进程管理、建图/导航切换、网页控制台 |
| `ros_ws/src/robot_bridge/` | 底盘串口与 IMU 等硬件输入 |
| `ros_ws/src/robot_nav/` | 总 launch、激光里程计、EKF、全局地图定位和导航配置 |
| `ros_ws/src/robot_vio/` | 朝天相机融合节点、前端、GTSAM 估计器、离线回放与实验脚本 |
| `docs/xfeat-2026-11-06.md` | 本次神经网络前端的条件、完整指标、限制和结论 |
| `ros_ws/log/xfeat_experiment_20261106/` | 本机实验产物；按现有规则被 Git 忽略，不随代码提交 |
| `ros_ws/src/3rdparty/` | 第三方依赖；不要为整理目录而随意移动或删除 |

当前源码中的启动与定位关系如下，**不是对机器人当前进程的实时确认**：

```text
web/start.sh → FastAPI → 自动启动 rosbridge / base / points / camera / led / person
                       └─ base: ros2 launch robot_nav robot.launch.py slam:=false
建图模式 → slam_toolbox
导航模式 → map server + map_localizer + Nav2

朝天 RYS USB 相机 → fusion_odom_node 内直接 V4L2 采集 → 视觉前端 ┐
底盘 MCU → robot_bridge → IMU / 静止信息                     ├→ GTSAM 固定滞后优化
C1 激光 → lio_slam_node → 激光里程计                         ┘
优化关键帧 + IMU 外推 → /fusion_odom
优化关键帧 + 原始激光增量（不可用时 IMU 回退）
                     → /lio_ekf_odom + TF lio_odom → base_footprint → Nav2
激光地图匹配 → map_localizer → TF map → lio_odom

前向 AX USB 相机 → 人员/人脸检测、person_locator、网页预览（另一条链路）
```

- `robot_nav/config/launch_config.yaml` 当前为 `odom_source: fusion`、`compare_odom: false`；缺少 `robot_vio` 或标定文件时的 EKF 回退发生在 **launch 启动阶段**，不是运行时失效切换。
- `ekf` / `raw` 模式在依赖可用时仍可能启动融合节点做对照；`raw` 改了 TF 发布者，但不能据此认定 `/lio_ekf_odom` 也完全切到了原始激光输出。排查要同时看话题和 TF 来源。
- 视觉前端使用接收时间减 `cam_latency=0.10`，相机队列最多 3 帧；流程为 KLT → 往返检查 → 去畸变后的基础矩阵 RANSAC → 网格补点 → 关键帧 → IMU/激光/投影/平面/ZUPT 因子 → 6 秒固定滞后优化。ORB 用于回环，不是主跟踪器。
- 目前是**局部融合里程计**，不是能加载持久视觉地图的全局视觉定位系统。全局 `map → lio_odom` 仍来自激光地图匹配。
- **在线 `use_lio:false` 只关闭图中的激光因子，不会自动关闭导航输出的激光增量路径。** 离线 `vio_replay` 没有覆盖该导航输出、TF 保活或闭环导航，不能直接推断在线降级表现。
- 录制脚本独占朝天相机。不要照搬历史“停融合节点后开车”的流程：它可能是唯一的导航 TF 来源。再次采集前先停自主任务，明确底盘控制、里程计和 TF 的独立来源。

### 已确认但尚未修复的可靠性问题

| 位置 | 发现与风险 |
|---|---|
| `robot_vio/src/estimator.hpp` 的 `lio_delta()` | 没有过滤无效样本，也没有限制插值时间间隙；本机最小编译探针中，两条无效样本仍成功返回 1m 增量，相隔 10s 的样本仍能插值得到中间 0.6m 增量 |
| `robot_vio/src/fusion_odom_node.cpp` 导航输出 | 继续使用上述激光增量；只修改图内权重不能解决整条输出链路的问题 |
| `robot_nav/src/lio/lio_slam_node.cpp` | ICP 接受条件主要是点数和相对预测位姿偏差，不等同于方向可观测性检查，可能接受退化但看似合理的结果 |
| `robot_vio/src/estimator.hpp` 激光因子 | 接受的激光约束基础位置 sigma 约 1cm、没有鲁棒核；显式拒绝时主要放宽 XY，仍需检查失效时的权重策略 |
| `robot_nav/src/common/dynamic_filter.hpp` | 动态点比例超过默认 30% 时清空动态标记，会重新放行这些点 |
| `robot_vio/src/fusion_odom_node.cpp` 的 `nav_keepalive()` | 用新时间戳重发冻结位姿和零速度，TF 新鲜不等于定位正常 |
| `robot_nav/src/map_localizer_node.cpp` | 接受阈值 0.4、丢失阈值 0.3；内点率约 0.35 时可能不断拒绝匹配但重置丢失计数，长期仍显示 tracking |

另做过一次独立于 XFeat 实验的故障注入，产物在 `/tmp/robot-fusion-audit-523toB/`：

- 对 `run3` 删除第 8–16 秒的激光样本，平面位置相对完整输入基线最大偏离约 **0.85m**，重置次数为 0。
- 同一时段注入 X 方向 `+0.1m/s` 漂移（累计 0.8m），保留原有效标志，相对基线最大偏离约 **0.91m**，重置次数为 0。
- 完全关闭激光时出现 1 次重置。以上偏离是**与基线的差，不是独立真值误差**；不能据此给出定位精度。
- 这些风险本轮**均未修复**；`running`、`tracking`、TF 持续更新和“零重置”都不能单独当作定位健康证明。

### 神经网络实验做了什么

使用官方预训练 XFeat，同一离线估计器对比 3 个前端 × 2 段数据 × 有/无激光，共 **12 组**完整回放：

1. 原 C++ KLT 前端。
2. XFeat 逐帧描述子互近邻匹配 + 几何筛选。
3. XFeat 负责补点，KLT 负责连续跟踪；点数上限 192，8×8 网格、每格最多 3 点、15px 最小间隔，低于目标点数 80% 时补点。

新增/修改的实现入口：

- 新增 `ros_ws/src/robot_vio/src/feature_tracks.hpp`：导入 `id,x,y,age` CSV、验证格式/重复 ID/边界、使用原标定去畸变。
- 修改 `ros_ws/src/robot_vio/src/vio_replay.cpp`：增加 `features_dir`、`output_csv`、`opencv_threads`、`seed`；输出帧号、重置和逐帧前端诊断。缺失特征文件会明确失败，不静默当作无特征。
- 新增 `ros_ws/src/robot_vio/scripts/xfeat_tracks.py`：导出描述子或混合跟踪轨迹、真实前端计时、模型来源与配置元数据；不会自动下载、打开相机或控制机器人。
- 新增 `ros_ws/src/robot_vio/scripts/summarize_frontends.py`：汇总 JSON/CSV、绘制按重置分段的轨迹；网络耗时采用导出器计时，不能拿 C++ CSV 导入时间冒充推理时间。
- 新增 `test/test_feature_tracks.cpp`、`test/test_xfeat_tracks.py`，修改包内 `CMakeLists.txt` 注册 C++ 导入器测试；新增包内 `README.md` 和 `docs/xfeat-2026-11-06.md`。

保留激光时，**成功输出关键帧上的中位数**如下；这些是约束数量，不是定位精度：

| 数据 | 前端 | 地标 | 本次新增视觉因子 | 重置 |
|---|---|---:|---:|---:|
| run2 | KLT | 36 | 8 | 0 |
| run2 | XFeat 描述子 | 7 | 0 | 0 |
| run2 | XFeat + KLT | 49 | 12 | 0 |
| run3 | KLT | 6 | 3 | 0 |
| run3 | XFeat 描述子 | 1 | 0 | 0 |
| run3 | XFeat + KLT | 19 | 12 | 0 |

- 描述子版轨迹年龄中位数仅 1 帧，不适合后端至少 3 个关键帧观察后再三角化的要求。混合版更容易形成持续轨迹，但仍需检查其正确率。
- 无激光时，KLT / 描述子 / 混合版的重置次数分别为 `run2: 0/0/1`、`run3: 1/2/0`；**六组实验的关键帧地标中位数全为 0**。混合版在 run3 不重置，不代表能够可靠定位。
- 本机 CPU 前端平均/P95：KLT 约 `5–6/8–9ms`；混合版 run2 为 `37.70/54.50ms`，run3 为 `26.75/56.52ms`。run3 混合版中位数虽为 4.03ms，网络仍在 46.3% 的帧调用，不能宣称每帧 4ms。
- 没有独立轨迹真值，不能报告可信 ATE/RPE；只有两个短序列、一个种子，C++/Python 与 OpenCV 版本也不同。尚未验证 ARM 实时性、在线积压丢帧、相机断流或学习型前端在中途激光退化时的表现。

### 数据、环境与复现

- 原始输入未改动：`/home/lsy/max_robot/vio_data/run2`（642 帧）、`run3`（1444 帧）；相机内参 `/home/lsy/max_robot/calib/vio_camera_info.yaml`，配置 `ros_ws/src/robot_vio/config/fusion_odom.yaml`。
- 模型源码和权重：`/tmp/robot-xfeat-20261106`，来源 `https://github.com/verlab/accelerated_features.git`，提交 `e92685f57f8318b18725c5c8c0bd28c7fe188d9a`，权重 `weights/xfeat.pt`，许可证 Apache-2.0。未把第三方源码/权重加入本项目，不能作为自研网络宣称。
- 使用 **`/usr/bin/python3`**（Python 3.10、PyTorch 2.4.1、NumPy 1.21.5、OpenCV 4.7.0）；默认 `python3` 指向 Conda Python 3.14，缺少 torch/pytest，不要混用。CPU 为 i9-13900HX，本轮没有可用 GPU；C++ OpenCV 为 4.5.4。
- 回放统一 `seed=7 opencv_threads=1 loop_enable=false`；原始帧全部参与，相同标定和估计器。完整构建、导出、回放和汇总命令见 [robot_vio README](ros_ws/src/robot_vio/README.md)，完整结果见 [实验报告](docs/xfeat-2026-11-06.md)。复用本轮模型时把 README 中的 `MODEL_DIR` 设为 `/tmp/robot-xfeat-20261106`。
- 结果根目录 `ros_ws/log/xfeat_experiment_20261106/` 含 `summary.csv`、`summary.json`、`trajectories.png`；各 `run2/`、`run3/` 中有 `klt` / `xfeat` / `xfeat_klt` 的 `lio` / `visual_imu` CSV、逐帧诊断和日志，以及 `xfeat/`、`xfeat_klt/` 特征导出目录。
- **交接/换机时须另行备份原始数据、标定、模型与实验输出。** `/tmp` 可能清理，`ros_ws/log/` 不入 Git；仅复制仓库无法复现实验。重复实验用新输出目录，不覆盖已有结果。

已完成验证：新增 C++ 导入测试 **5 个**、Python 测试 **9 个**、原估计器测试 **9 个**，共 **23 个通过**；已构建更新后的回放工具和导入器测试，缺失特征目录探针按预期退出码为 2。已有 TBB2/TBB12 链接警告未处理。本轮未提交 Git。

在仓库根目录复查已有测试（不下载模型）：

```bash
/usr/bin/python3 -m pytest -q -p no:cacheprovider ros_ws/src/robot_vio/test/test_xfeat_tracks.py
ros_ws/build/robot_vio/test_feature_tracks
ros_ws/build/robot_vio/test_vio_estimator
```

### 接手顺序与工作区保护

1. **先保留当前在线默认前端，不将混合版直接部署为导航来源。** 阅读报告和回放轨迹，区分“约束增多”“未重置”和“精度提高”。
2. 优先解决无激光时地标难以形成的问题：用独立参考运动检查时间对齐、相机/IMU 外参、初始化、视差和三角化；评估持续轨迹的正确率，不只比较数量。
3. 在混合前端上研究更低频、自适应的网络补点，跟踪平均耗时、P95 和误匹配；之后再做实际 ARM 板端性能验证。
4. 补充有参考轨迹的跨场景数据和中途激光掉线/漂移实验；同时修复 `lio_delta()` 有效性/间隙检查、导航增量旁路及健康状态问题，再讨论可控实机验证。
5. 论文方向需基于明确问题、可靠基线、消融和真值评测重新论证，不能仅以“接入 XFeat”或地标数量上升作为创新/精度结论。

工作区并非干净：原有 `HANDOFF.md` 修改、网页建图点位相关后端/前端/静态资源与测试改动均需保留；`spdlog` 子模块状态、未跟踪的 `libpointmatcher/`、`pangolin/` 不属于本次清理范围。另见未跟踪文件 `:memory:.ses`，来源未确认，未处理。**不要用整体 reset/clean 或覆盖同步消除这些改动。**

## 既有系统概述与历史记录（保留原文）

平面移动机器人：2D 激光（思岚 C1）+ 底盘 MCU（串口上报 yaw + 原始 IMU）+ 朝天 USB 相机（自研 VIO），无轮速计。驱动轮在前，原地转绕前轴（≈雷达正下方）。
链路：`robot_bridge` → `lio_slam_node`（帧间 ICP）→ `lio_ekf_node` → slam_toolbox 建图 / map_localizer + Nav2（MPPI）导航，外加网页控制台 **MAX_NAV_ROBOT**（`ros_ws/src/web`）。
**11-01 晚起默认改成** `robot_vio/fusion_odom_node`（原 `vio_node`，相机 + IMU + lio 紧耦合因子图）代替 `lio_ekf_node` 给导航发 odom + TF（`launch_config.yaml` 的 `odom_source: fusion`，已在 `0819a25` 提交，**没上机器人、没实测**，见「11-01 晚」一节）；`fg_odom_node` 只在 `compare_odom: true` 时起

- git 根：`/home/lsy/cs_project/robot`，远端 `github.com/Zanniedy/photo_nav_robot`（main；10-26 的工作在 `stage1-voice`）
- 实机：**现在统一走有线** `sunrise@192.168.10.42`（本机有线口 `enp3s0` 192.168.10.88，NM 配置「有线连接 1」）。**ssh 报 `kex_exchange_identification: Connection closed` 先看本机 `ip -br addr show enp3s0` 有没有 IP**：没有的话流量会进 Clash 的 `Meta` TUN 被它断掉，看起来像机器人掉线，`nmcli connection up "有线连接 1"` 就好（11-02 机器人重启后碰到过，10-27 的「掉线」可能也是这个）。无线备用：手机热点「罗莳远」（DHCP，10-26 是 10.43.231.227，会变），用 `ROBOT=sunrise@<ip> bash rsync.sh`；以后打算走公网转发。ARM64，代码在 `~/max_robot/ros_ws`，地图在 `~/max_robot/maps`
- 同步：`bash rsync.sh`（本机执行）；**编译 + 重启用 `web/redeploy.sh [包...]`**（机器人上，ssh 里 `setsid nohup bash ~/max_robot/ros_ws/src/web/redeploy.sh robot_nav > ~/max_robot/redeploy.log 2>&1 < /dev/null &`），它会停干净、`-j4` 编译、清 FastDDS 共享内存再起后端。不要前台编译（10-26 网线松过、板子过载重启过）

## 一览（10-27 14:10）

| 模块 | 状态 |
|---|---|
| EKF yaw 参考系修复（`lio_ekf.hpp`） | 已上机器人，静止 yaw 波动 2.3°→0.01° |
| lio：关键帧 kd-tree 缓存、单线程 OpenMP、只处理最新帧、动态点过滤 | 已上机器人，lio 95%→9% CPU、odom 延迟 0.12s |
| map_localizer：动态点过滤、丢失→从当前位置外扩重定位、`/localizer/state` | 已上机器人；**丢失恢复没实测**（现场内点率 0.42~0.58，阈值已放宽） |
| 任务总状态机 `mission.py`（巡逻/丢失/恢复/人脸/等待，每 3s 打印）+ 网页「任务」页签 | 已上机器人 |
| 巡逻遇人 `greeter.py`：看到人脸 → 走向人 → ≤2m 打招呼（LED + 语音）→ 继续巡逻 | **23:15 实测流程走通**（2.4m 看到 → 1.9m 打招呼 → 8s 后继续巡逻）；当时 LED、语音没出来，原因已修（见 10-26 23:20 一节），**修完没再实测** |
| 蓝牙 LED `led_display`（眼睛动画、`/led/eyes`） | 已上机器人，开机自启，连上显示眼睛 |
| 语音 piper 预合成 wav（`voice.py`，英文） | 已上机器人，USB 声卡 HECATE G1200 |
| 人员跟踪 + 人脸 YuNet + 网页检测框 | 已上机器人，开机自启；**相机改 640x480 后要重新标定**，现在按 70° 视场估内参，人的方位不准 |
| 相机-雷达外参标定（只标 yaw） | 已上机器人，**没实测** |
| 导航降速（0.18m/s、0.5rad/s、控制 5Hz）、bt_navigator 超时 1000ms | 已上机器人，**没在导航里实测** |
| 亚博 Speech_Lib 离线命令词模块 | 不用于播报；以后可能用来听唤醒词 |
| 后端开机自启（systemd 用户服务） | 10-27 已装，没登录重启验证过 |
| 每人打一次招呼（轨迹 id 去重）、打完等待 10s、丢失滴滴 + 原地转、localizer 重定位确认修复 | 10-27 已上机器人编译，**没实测** |
| 云（ECS + EMQX） | 11-02 EMQX 已起，**没有认证、端口全开**，见「11-02」一节 |

需求（10-25 飞书「Max_robot」）：STAGE1 巡航识别到人脸后固定语音播报；STAGE2 识别到人脸后蓝牙 LED 软屏显示文字；STAGE3 识别到人脸后发信号给 AI 端交互。10-26 细化：**巡逻中看到人脸 → 搜索（走向人）→ 距离 ≤2m（靠激光+跟踪，近处人脸拍不全）→ LED `hello i am max` + 语音 → 回到眼睛、继续巡逻**。10-26 的代码都在分支 `stage1-voice`（`6d15bd9 大提交` + 之后的提交）。

接下来按顺序：
-7. **云 EMQX 安全**（11-02，见「11-02」一节）：MQTT 没有任何认证、所有端口对公网开放；管理后台密码被改过但不知道是谁改的。先确认密码、限 18083 来源 IP，再加 MQTT 用户名密码认证
-6. **4G 上云**：等买的 EC20 到货后接上机器人、切 ECM、配路由优先级；之后写 `cloud_agent`
-5. **建图时记录点位**（11-01 晚，网页 + 接口，见「11-01 晚」一节）：本机测试过，**没上机器人**。上机器人只要 `rsync.sh` + `redeploy.sh`（不带包名，不用编 ROS 包）；实测：建图中按「📌 记录当前位置」→ 保存地图 → 进导航看点位列表里有、导航过去位置对
-4. **导航改用 VIO 融合结果**（用户 11-01 定的方向）：**代码已写完、本机编译过、已提交（`0819a25`）、没上机器人**（见「11-01 晚」一节）。上机器人前先走一段有回访的路线（矩形回到起点）验证闭合误差和局部回环；出问题 `odom_source: ekf` 重启 base 回退
-3. 原地转时 lio 和 VIO 的车体平移对不上（lio 偏离 0.97m、VIO 0.39m，按「驱动轮在前、base_link 在前轴后 0.25m」应该 0.5m）：量 IMU（底盘主板）位置、确认 base_link 到底在哪
-2. 人多时 lio 退化（用户反馈）：见 11-01 第一节最后
-1. 10-30 bridge 新协议、`/robot/imu`、`/imu_odom` 已在实车跑过（10-31 冒烟测试 lio/ekf 正常）
0. **先查 10-27 14:10 的异常**（见 10-27 一节「部署后」）：base 没起来、后端有 RCLError，之后机器人掉线
1. 重新标定相机（640x480，网页相机窗口「标定」），再做相机-雷达外参标定（「人员跟随 → 相机-雷达外参」）
2. 巡逻遇人复测：看打招呼时屏和语音有没有出来；音量 `config.yaml` 的 `voice.volume`
3. 导航（降速后）和定位丢失恢复实测：「任务」页签看 丢失 → 恢复 → 巡逻；后端日志看 `外扩搜索：...`
4. 剩下的 CPU 大头：rosbridge（网页开着 ~100%，网页 `/tf` 订阅没节流）、person_tracker ~80%
5. 机器人时间：没 RTC、NTP 没生效，重启后回到 2000-01-01（10-26 用 `sudo date -s` 手动设过）。后端开机自启：10-27 已装（见 10-27 一节）
6. 跑 v3 模型转换（Softmax 放 BPU），目标 50ms/帧；实际环境拍照重新校准正式版模型

## 2026-11-02：云 ECS 上起了 EMQX、机器人 4G 方案

### ECS（`i-bp126b3r9xltdbiti0d3`，120.26.9.98）
- **本机 `ssh root@120.26.9.98` 已能免密登录**（公钥已加）。`workbench` CLI 装了（v1.0.4，`/usr/local/bin/workbench`）、Claude Skill 也装了，但**没配阿里云凭证**（`~/.workbench/config.json` 不存在），现在都走 ssh
- docker 29.9.2，`/etc/docker/daemon.json` 已配镜像加速（阿里云 + 几个公共镜像）
- EMQX：`docker run -d --name emqx --restart unless-stopped -p 1883:1883 -p 8883:8883 -p 8083:8083 -p 18083:18083 -v emqx_data:/opt/emqx/data -v emqx_log:/opt/emqx/log emqx/emqx:5.8.6`，在跑（`docker exec emqx emqx ctl status`）。安全组已放行，本机到 1883/8883/8083/18083 都通；系统 ufw 没开
- **安全问题，没处理完**：
  - MQTT 没有认证（`emqx ctl conf show authentication` 为 `[]`），公网谁都能连 1883 收发
  - 管理后台 21:4x 还能用默认 `admin`/`public` 登录，之后**被人改了密码**，不是 `public` 也不是用户打算用的那个。用户还没确认是不是自己在网页上改的；不是的话说明有人进过后台，18083 要先在安全组里只放行自己的 IP
  - 用户已经定了后台密码和 MQTT 账号用什么（**仓库是公开的，密码别写进这里**）。后台密码规则要两类字符（字母 / 数字 / 特殊字符），纯字母会被拒（`emqx ctl admins passwd` 报 Bad password）。MQTT 打算加「内置数据库 + 用户名密码」认证器（REST：`POST /api/v5/authentication`，再 `POST /api/v5/authentication/password_based:built_in_database/users`），需要先拿到后台密码
  - 正式用 8883（TLS），1883 测完关掉
- 自测：ECS 上 `apt install -y mosquitto-clients`，`mosquitto_sub -h 127.0.0.1 -t 'robot/max-001/#' -v` / `mosquitto_pub ...`（还没跑过）

### 机器人 4G（方案定了，硬件还没到）
- 目的：机器人不靠 Wi-Fi 也能主动连 ECS 走控制指令。4G 没有公网 IP，按原设计机器人主动连 MQTT 不受影响；ssh 进机器人要反向隧道（ECS 上 WireGuard 或 `autossh -R`）
- 机器人内核（RDK X5，6.1.83）4G 驱动都有（模块）：`cdc_ether` `rndis_host` `cdc_ncm` `cdc_mbim` `qmi_wwan` `cdc-wdm` `option` `usb_wwan` `ppp_generic`。没装 ModemManager / `qmicli`，apt 里有（用 ECM 模式不需要）
- 用户看中的是淘宝「移远 EC20 Cat4 USB 接口」。下单前要问商家：型号后缀是 `EC20CE...`（国内全网通）、全新不是拆机、转接板有 SIM 槽 + 天线座 + 供电、送两根天线、出厂 USB 模式（EC20 多半是 QMI，要 `AT+QCFG="usbnet",1` 切 ECM）、不锁频锁卡。备选 EC200U-CN（Cat1，一般出厂 ECM）
- SIM：别买定向流量卡；注意机卡绑定；流量估算 1Hz 状态 ~300B/s，一个月 <1GB
- 接的时候注意：机器人上已有 `usb0` `usb1`（板子自带的 USB 设备模式网卡，DOWN），4G 网卡名可能是 `usb2`/`eth1`；默认路由现在走 `wlan0`（metric 600），`eth0` 没网关（对的）；USB 已经挂了 2 个相机、声卡、CP210x、CH340，4G 要接带电源的 Hub 或单独供电（峰值 ~2A）；天线放车身外面
- 到货后：识别模块 → 切 ECM → NetworkManager 配 metric（Wi-Fi 和 4G 谁优先）→ 测连 ECS 8883

### 其他
- 11-02 21:51 机器人重启过一次（原因没查），之后时间是对的；后端是不是自己起来了没看
- 11-03 写这份文档时本机 `enp3s0` 又是 DOWN（link 断了，不是没 IP），机器人连不上：先查网线 / 机器人有没有开机

## 2026-11-01 晚：融合里程计接导航、建图时记录点位

### 融合里程计 `fusion_odom` 接导航（11-01 04:5x 写的，**已在 `0819a25 整合一下` 提交**，本机编译过，没上机器人）
- 改名：`vio_node` → `fusion_odom_node`（节点名 `fusion_odom`），`config/vio.yaml` → `config/fusion_odom.yaml`。话题、服务跟着改：`/vio_odom` → `/fusion_odom`（**有订阅才发**）、`/vio/state` → `/fusion/state`、`/vio/tracks/compressed` → `/fusion/tracks/compressed`、`/vio/reset` → `/fusion/reset`。下面「11-01」一节还是旧名字。停节点用 `pidof fusion_odom_node`
- 新参数 `nav_output`（launch 里按 `odom_source` 给）：每帧把最新关键帧用 IMU 推到最新 IMU 时刻，再接上 lio 到最新的相对运动（`estimator.hpp` 新加 `latest_kf` / `lio_delta`），发平面 odom 到 `/lio_ekf_odom`（**名字沿用，Nav2、bridge 不用改**）+ TF `lio_odom→base_footprint`，twist 在车体系。300ms 没新结果就按原位置、零速度发一次保活（`nav_keepalive`，100ms 定时器）。VIO 重新初始化时导航位姿从上一个位置接着走，不跳
- `robot.launch.py` / `launch_config.yaml`：
  - `odom_source: ekf | fusion | raw`，**默认已改成 fusion**；`vio` 是旧名字，同 fusion。没装 `robot_vio` 或没有 `~/max_robot/calib/vio_camera_info.yaml` 就自动退回 ekf（launch 打印一行）
  - fusion 模式下 lio_ekf 默认不起；`compare_odom: true`（或 `compare_odom:=true`）时起，改发 `/lio_ekf_odom_ekf`、不发 TF，`fg_odom` 也只在这时起。平时关掉省 ~30% CPU
  - `lio_slam_node` 只在 `raw` 时发 TF
- 同一批（也在 `0819a25`）还有：`vio_replay.cpp`、几个脚本（`odom_align.py`、`cam_imu_calib.py`、`cam_mount.py`、`record_vio_data.py`）跟着改名；仓库根 `ROS2源码.zip` 删了。`ros_ws/src/3rdparty/spdlog` 在 git 里是子模块指针（`b849221` 加的），`git status` 显示 ` ?` 是子模块里有未跟踪文件，别动
- **风险**：默认值已经是 fusion，下次 `redeploy.sh robot_vio robot_nav` 后导航就直接用它。闭合误差、原地转平移对不上（下面 -3）都还没解决，上机器人前先决定默认是不是先留 ekf
- 上机器人：`bash rsync.sh`，机器人上 `redeploy.sh robot_vio robot_nav`（robot_vio 编 4~6min）；看 `/fusion/state`、`ros2 run tf2_ros tf2_echo lio_odom base_footprint`

### 建图时记录点位（网页 + REST，本机测过，没上机器人）
用户要求：点位不再等建完图后在地图上手动标，改成建图时车开到哪里就记下，网页留接口和按键。
- 网页：建图模式下控制页「保存地图」下面新增「记录点位」：填点名（空 = 自动编号「点1」「点2」…）→「📌 记录当前位置」，记的是 TF `map→base_footprint`（位置 + 朝向）；列表可删；保存地图时提示存了几个点。进导航后这些点在点位列表里，能导航、排巡逻路线
- REST（要登录，只能在建图模式下记，否则 409；没 TF 503；重名 400）：
  - `POST /api/mapping/points {"name": "门口", "note": ""}`（name 可空）
  - `GET /api/mapping/points`、`DELETE /api/mapping/points/{id或名字}`
  - `POST /api/mapping/save` 返回多了 `points`（合并的点数）、`points_error`（合并失败原因，地图本身已存好）
- 存储（`annot_store.py`）：建图时还没有地图文件，点先记在 `annotations_dir/_mapping_draft.annot.json`（后端重启不丢）。保存地图时 `merge_points` 按名字并进 `<地图>.annot.json`：同名覆盖坐标、保留原点 id，地图里别的点不动。保存后草稿不清，同一次建图可以多次保存 / 换名保存；**下一次「建图」（`/api/mapping/start`）才清空**（新的坐标系）
- 代码：`backend/annot_store.py`（`DRAFT_ID`、`clear_points`、`merge_points`）、`backend/routers/stack.py`（建图接口）、`frontend/src/components/ControlPanel.vue`、`frontend/src/lib/api.js`、`backend/static`（已 `npm run build`）、`web/README.md`
- 测试：`backend/tests/test_mapping_points.py` 6 个（自动编号、重名 / 没 TF / 不在建图、删除、保存合并 + 再存不重复、覆盖同名保留别的点、开始建图清空），后端共 122 个全过（`bash backend/tests/run.sh`）
- **没做**：ROS 服务接口（现在只有 REST；要的话照 `points_server.py` 加一个）；建图时地图上不显示记录的点（只在控制页列表里）；没有键盘快捷键

## 2026-11-01：自研 VIO `robot_vio`（朝天相机 + 底盘 IMU + lio 紧耦合因子图）

微空 MicoVIO 已拆掉（`robot_bridge` 里的 vio_node / micolink 删了，`fg_odom` 的 `use_vio` 默认关）。下面那节 10-31 的 MicoVIO 记录只留作参考。

### 硬件、标定
- 相机：RYS USB Camera（Realtek `0bda:1376`），by-id `/dev/v4l/by-id/usb-RYS_USB_Camera_200901010001-video-index0`，MJPG 640x480 最高 60fps（现在用 30），**没有增益**，曝光自动（`auto_exposure=3`），`exposure_dynamic_framerate=0`（不然暗了掉帧）。装在人脸相机旁边、镜头朝天，天花板在相机上方约 1.7m（格栅吊顶，横条边缘多，真角点少）
- 内参：本机 `calibrate.py` 标的，RMS 0.26px，fx=fy=712.3，cx 339.4 cy 232.8，k1 −0.059 k2 0.145，**文件 `~/max_robot/calib/vio_camera_info.yaml`（本机、机器人都有，不在 git）**
- 外参 `cam_rpy_deg [-3.2, -3.2, 93.0]`、`cam_xyz [0.25, 0, 0.62]`（imu_link = base_link 系）：
  - roll/pitch：`scripts/cam_imu_calib.py`（原地左右转，画面角速度拟合 vs 陀螺 Kabsch）→ 光轴偏离竖直 4.5°
  - yaw：`scripts/extrinsic_check.py`（run2 直走段，ekf 位姿当真值三角化，网格搜索）→ 93°，重投影 8px。`cam_mount.py` 光流估的 76.5° 被旋转带偏（25px），别用
  - xyz 是按「挨着人脸相机」填的，没量
- **相机比 IMU 晚 ~100ms**（`cam_imu_calib.py` 互相关 0.933，`cam_latency: 0.10`）。原来估的 30ms 时，车一动三角化重投影 70~150px、一个地标都进不了图

### 代码 `ros_ws/src/robot_vio`
- `src/frontend.hpp`：KLT 金字塔 + 往返检查 + 基础矩阵 RANSAC（去畸变像素）+ 网格补点，只要结构张量 λmin/λmax ≥ 0.15 的角点（格栅横条边缘点不要），点数掉到 80% 才补。原型 `robot_vio/scripts/frontend_proto.py`
- `src/estimator.hpp`：GTSAM `IncrementalFixedLagSmoother`（lag 6s）。每关键帧 X(Pose3 T_W_imu)/V/B，地标 L(Point3) 显式进图：
  - IMU：CombinedImuFactor；开机静止 1s 标陀螺零偏、调平
  - 视觉：GenericProjectionFactor（Huber，1.5px），地标 ≥3 个关键帧、视差角 ≥1.5°、重投影 ≤3px 才进图
  - lio：相邻关键帧间 `/lio_odom` 平面相对运动（x y yaw，前一帧 yaw 系），晚到的先挂着等；被拒帧区间平移 σ=1m；**不加 Huber**（σ 只有 1cm，加了加速度计一漂 lio 就被压没）
  - 平面软约束（z、roll/pitch 不变、v_z=0）、ZUPT（`/imu_odom/still`）
  - 局部回环 `src/loop_closure.hpp`：滑出 lag 前的关键帧（地标世界坐标 + ORB 描述子）进库；新关键帧在 2m 内、20s 以前的库帧里 ORB 匹配 + PnP，高度 / 倾角 / 修正量检查 + 连续两次一致 → 当前关键帧加 x/y/yaw 约束。初始化后 5s 内不进库
  - 第一版是「每关键帧整窗重建 + 最老帧固定先验」：合成绕圈 10m 漂 1.5m、板子上 470ms/次，已换掉
- `src/vio_node.cpp`：自己开相机（V4L2）、订阅 `/robot/imu` `/lio_odom` `/imu_odom/still`（回调只进队列，处理线程里喂估计器），发 `/vio_odom`（child `imu_link`，**不发 TF**）、`/vio/state`（JSON 1Hz：帧率、点数、地标、各类因子数、三角化拒绝原因计数、回环）、`/vio/tracks/compressed`（5Hz，有订阅才画），服务 `/vio/reset`。配置 `config/vio.yaml`，`robot.launch.py` 跟 base 一起起（没装包或没内参文件就不起）
- 单测 `test/test_estimator.cpp` 9 个（合成天花板地标 + 平面运动 + 绕圈两周 + lio + 回环），本机过
- 板子上：后端 2~5ms/次，前端车动时 50~75ms/帧（瓶颈），实际处理 11~26 帧/秒，`vio_node` ~170% CPU

### 工具 `robot_vio/scripts`（机器人上跑的要先停 vio_node：相机只能一个进程开）
- `record_vio_data.py --out <目录> --drive [--fwd 2 --turn 90 --turns 4 --pause 5]`：原始 MJPG 帧（不解码）+ frames.csv + ros2 bag（imu/scan/lio/ekf/fg/still）
- `bag_to_csv.py <目录>`（本机，ROS 环境）→ CSV；`vio_replay <目录> config/vio.yaml [key=value ...]`（`build/robot_vio/vio_replay`，几秒跑完一段）
- `cam_imu_calib.py`（时间差 + 光轴倾角）、`extrinsic_check.py`（ekf 位姿当真值搜 yaw / 时间差 / 位置）、`cam_mount.py`（粗估朝向，别信 yaw）
- 数据：本机 `~/max_robot/vio_data/run2`（直走 1.05m + 左转 85°）、`run3`（直走 2.05m + 原地一整圈），卷尺量的直走距离是真值

### 真机离线回放结果（11-01，run2 / run3）

| 来源 | 直走误差 run2 / run3 | 静止抖动 | 备注 |
|---|---|---|---|
| lio 原始 | +8.3% / +6.7% | 2.6~3.8mm | 多出来的大头是静止段抖动，不全是尺度 |
| EKF（导航现在用的） | +9.1% / +6.8% | 1.7~2.5mm | 转角用固件 yaw，一圈少 6° |
| `/fg_odom` | +2.6% / +1.6% | 0~1mm | |
| 图：lio + IMU | −2.7% / +3.3% | ~1mm | |
| 图：视觉 + IMU（不用 lio） | +10.5% / +21.7% | | 地标进不了图，run3 重置 1 次：**底盘加速度计撑不起纯 VIO** |
| **图：lio + IMU + 视觉** | **+2.6% / +2.3%** | ~1mm | 地标中位 36 / 5（原地转时相机≈在旋转中心，没视差） |

- 这两段里提升主要来自 IMU（ZUPT + 陀螺）压住 lio 的静止抖动，**视觉贡献还小**；局部回环没触发过（没回访），**真机没验证**
- 原地转时车体中心偏离：lio/EKF 0.97m、VIO 0.39m，理论 0.5m（驱动轮在前、base_link 在前轴后 0.25m）——lio 平移和 VIO 打架，没查完

### 坑
- 底盘不执行 PC 指令（遥控器开着 / 没电）时 smoke_drive 会「超时」，lio 静止抖动看起来像车在晃——11-01 有一轮因此误判成「lio 在这个位置退化」，作废
- 机器人上 `pgrep -f vio_node` 会匹配到 ssh 命令自己，停节点用 `pidof vio_node`
- 停了 vio_node 要恢复：网页状态页重启 base，或 `POST /api/proc/base/restart`（要先登录）
- `gtsam_unstable` 没导出 CMake target，用 `find_library`；机器人上编 `robot_vio` ~4~6min（GTSAM 模板重，测试文件也要编）
- 机器人已有固定 8G swap（`/swapfile`，fstab），不用再开

## 2026-10-31 ~ 11-01：微空 MicoVIO 接入（已拆）、三路 odom 对齐、因子图里程计

### MicoVIO（`robot_bridge/src/vio_node.cpp` + `micolink.hpp`）
- 串口 by-id `/dev/serial/by-id/usb-MicoAir_MicoVIO_4fdb5d9202795825-if00`（USB CDC，115200 只是名义值），固件 2.10.10。10-31 23:54 USB 掉过一次重新枚举（ACM0→ACM1），by-id 不受影响，节点 2s 自动重开
- 协议 MicoLink（没有官方文档，按实测 + 微空网页 usbmon 抓包）：`EF | dev 14 | sys 01 | id | seq | len | payload | 累加和`，小端。**要 DTR 拉高 + 主机每秒一帧心跳**才输出。浏览器 Web Serial 会在串口上留 `PARMRK`（0xFF 收成 FF FF），节点 `cfmakeraw` 清掉
- 消息：0x56 位姿 ~60Hz（hdr、两个时间戳、9 个 float：位置/速度/欧拉角度）；0x59 status 1Hz；0x01 心跳；0x58 固定 52B 没用。**没有原始 IMU、光流、测距**。跟踪看 hdr：`0f 01 xx` = 跟踪（xx 特征点数），`08 00 ff` 没初始化，`1d/0d 03 ff` 不跟踪；flag 字段不是跟踪状态
- 设备系 z 朝下（左转 yaw 变负），节点绕 x 转 180° 转成 ROS 约定
- 话题：`/vio/yaw`（Float32 度，跟踪且特征点 ≥ `min_features` 30 才发）、`/vio/state`（JSON 1Hz）、`/vio_odom`（`publish_odom` 默认关）
- 实测：**yaw 好用**（每转 90° 和 lio 差 ≤7°，静止不漂）；**平移不能用**：装得低，直走 0.1~0.2m/s 时 VIO 速度≈0、位置不动（特征点 77→52，地面在画面里移动太快），原地转反而报 0.2m/s。要用平移得装高再测
- 朝上对天花板不行（10-31 在本机测过：不初始化 / status 1025）；网页「安装角度」是水平面内的 yaw 安装角，不是朝上朝下，测试时改成了 180°
- 脚本：`scripts/micolink_dump.py`（原始帧录 csv，要先停 vio_node，两个进程同时读会把帧拆坏）

### 三路 odom 对齐冒烟测试
- `scripts/odom_align.py`：录 `/lio_ekf_odom`（参考）、`/lio_odom`、`/fg_odom`、`/imu_odom`、`/vio_odom`，2D 相似变换拟合（转角、镜像、尺度、残差）
- `scripts/smoke_drive.py`：低速自动路线（直走 1.0 → 左转 90 → 0.8 → 右转 90 → 0.6，`--back` 是回程），前方 ±30° <0.7m 停，转弯按 ekf yaw 闭环。**遥控器要关**，人在旁边
- 结果：lio/ekf 对齐（残差 7mm）。imu_odom yaw 对、位置不能用（转弯时跳 2~3m）。VIO 见上
- **原地转的旋转中心不在 base_link**：6 段原地转拟合出旋转中心在 base_link 系 (+0.20, −0.06)m（ekf、lio 一致，残差 5cm），基本就是雷达位置。要么 `base_link→laser` 的 0.25 错了（雷达其实在底盘中心），要么底盘真绕雷达附近转。**等量了再改**
- 静止时 lio 位置也抖 3~9cm（10-31 23:5x 末尾 8s：std 34mm、峰峰 94mm），ekf 只压了一点；匀速直走时 lio 每秒位移在 6cm / 25cm 之间交替跳，没查

### 因子图里程计 `robot_nav/src/fg_odom/`（11-01，和 EKF 并行，只做对比）
- GTSAM 4.2（`ros-humble-gtsam`，本机、机器人都装了）`IncrementalFixedLagSmoother`，滑窗 3s。每帧 lio 一个节点 X(k)（Pose2）+ 陀螺零偏 B(k)；每段 VIO 一个 yaw 偏差 O(s)（断开 >0.5s 就算 VIO 重新初始化，开新的一段）
- 因子：lio 帧间相对位姿（被拒帧平移大方差）；陀螺 z（`/robot/imu`）积分约束帧间转角、估零偏；`/vio/yaw`（Huber）；`/imu_odom/still` 时 ZUPT。**位置只来自 lio**
- 输出 `/fg_odom`（不发 TF，Nav2 仍用 `/lio_ekf_odom`）、`/fg/state`（JSON：零偏、VIO 偏差 / 段数、因子数、`solve_ms`）、服务 `/fg_odom/reset`。参数都在 `fg_odom_node` 里（`use_gyro` / `use_vio` / `use_zupt` 可关）
- CMake：`gtsam_unstable` 没导出成 target，用 `find_library`；没装 GTSAM 就跳过，launch 里找不到可执行文件也不起
- 单测 `test_fg_odom` 4 个（静止标零偏；陀螺 + VIO 把 lio 3% 转角误差 >10° 压到 <2°；VIO 重新初始化 yaw 不跳；全关只跟 lio），本机、机器人都过
- 实车（11-01 00:4x，同一条冒烟路线）：和 EKF 终点差 4cm、残差 2.7cm；运动时每秒位移跟 lio 一致（ZUPT 没误判）；**静止位置 std 0.1~0.4mm**（ekf 5~27mm、lio 6~34mm）；零偏 0.01~0.02°/s；25 帧 lio 被拒、VIO 重新初始化 1 次都正常接上
- **没做**：转角谁更准没有真值（三者每次转弯差 ~2°）；机器人上每帧 9~26ms（单核 ~30%），可以调 `lag`、iSAM2 重线性化参数

### 人多时 lio 退化（11-01 用户反馈，还没处理，没录数据）
现在的 lio 在人多时容易坏的几处（看代码得出，没在人群里实测过）：
- 雷达离地约 0.8m，正好扫人的躯干；人一多，墙被挡掉一大半
- 动态点过滤 `dyn_max_ratio` 0.3：动态点超过 30% 就当运动预测错了、**整帧不过滤**——人多恰好就是这种时候
- 站着不动的人不算动态，会被写进关键帧（scan-to-keyframe），人走开后这一块就对不上
- ICP 偏离预测超过 0.1m / 0.08rad 就拒绝，被拒帧只信 yaw、平移不测；连续被拒 10 帧重置关键帧。人群里会一串串被拒，位置就停住或跳
- lio 的 yaw 预测用的还是固件 `/robot/yaw`（静止会漂、转弯后带偏）
- `/lio_odom` 的协方差是固定值，没有按 ICP 的退化方向给，因子图 / EKF 不知道哪个方向不可信
计划：先在人多的地方录一段 bag（`/scan /robot/imu /vio/yaw /lio_odom /imu_odom/still`）能回放复现，再按影响大小改

## 2026-10-30：底盘新固件 IMU 数据实测、去噪、惯性积分

底盘 MCU 已刷新固件（`~/Downloads/上位机通信接口文档.md` v1.0）：**921600 8N1，下行 19B 不变，上行 42B @1kHz**（Yaw、Yaw_Speed、Pitch、Roll、Acc[3]、Gyro[3]）。

- 新固件下旧 bridge（115200、上行 10B）一帧都收不到，`/robot/yaw` 没有发布者。**已改，见下面「bridge 改新协议」**
- 接口文档 11.1 节有 6 个示例帧多一个字节（20B），6.3 节伪代码还按 10B 上行写，已在本机那份改正（原文件 `.md.bak`）
- 脚本（不依赖 ROS，要独占串口，先停 base）：
  - `robot_bridge/scripts/imu_dump.py`：只发 EN=0 心跳（车不会动），解析上行，每秒打印统计，`--csv` 存每帧，`--selftest` 用文档示例帧自测
  - `robot_bridge/scripts/imu_analyze.py`：离线分析 CSV（numpy），自动切静止段，输出去噪前后、各级处理后积分的对比
- 数据：机器人 `~/imu_static.csv`（静止 60s）、`~/imu_run1.csv`（300s：4 个朝向各静止、原地转、135~198s 遥控开、最后静止），本机拷在 `/tmp/imu_data/`（重启会丢）

### 数据特点（实测）

| 项目 | 结果 |
|---|---|
| 链路 | 1000Hz，300s 内 CRC 错 0 |
| 陀螺零偏 x/y/z | −0.30 / +0.50 / −0.003 °/s；分辨率 0.03125°/s |
| 静止噪声 std | 陀螺 0.16/0.12/0.11 °/s；加速度 0.01~0.02 m/s² |
| 噪声频段 | 约 70% 在 10~50Hz（峰在 21~22Hz、30Hz）；相邻采样相关 0.99，1kHz 是过采样，有效带宽几十 Hz |
| 单点尖峰 | 陀螺静止时偶尔一帧跳 ±7.8°/s（250 LSB）下一帧就回来，300s 里 gz 12 次，gx/gy 各 1~2 次 |
| 倾角 | 绕 x +3.58°、绕 y −2.12°（共约 4.2°）。5 个朝向静止拟合：**全是 IMU 安装倾角，地面倾角 ≈0**（残差 0.03°），所以一个固定旋转就能调平 |
| \|g\| | 9.784 |

**「IMU 垃圾」主要是固件的姿态融合，不是传感器本身**：
- 固件 Pitch/Roll 转完弯后错 3~4°（真值 +3.5°，转完显示 −0.76°、−0.63°），要几十秒才慢慢回来
- 同时固件 Yaw 在**车静止时**还在走：71~84s 这段 14s 走了 +6.1°，陀螺积分只有 +0.04°。104~123s 也走了 +1.0°
- 300s 总转角：固件 Yaw −718.3°（顺时针为正），自己积分陀螺比它多约 12°。其中约 7° 是上面静止时固件自己走的，另外约 5° 出在转动过程里，**没有真值（雷达那时停着），分不清是陀螺比例误差还是固件的问题**
- 原始 Gyro[2] 静止时很稳：零偏扣掉后静止段积分只有 0.01~0.76°

### 处理链（`imu_analyze.py`，都是因果的，可搬进 bridge 在线跑）

1. 去单点尖峰：和前后两点都差 >3°/s、前后两点彼此接近，就换成前后均值（只晚 1 帧）
2. 减陀螺零偏：第一段静止的均值
3. 2 阶 Butterworth 低通 10Hz（biquad）
4. 姿态：四元数积分陀螺，初始姿态由重力方向给（调水平）；Mahony 修正（kp=1/s，\|a\|≈g 时用加速度计把 roll/pitch 拉回，不动 yaw）
5. 里程计：加速度转世界系减 g → 积分速度、位置；ZUPT（\|ω\|<0.5°/s 且 \|\|a\|−g\|<0.05 连续 50ms 速度清零）

去噪前后（静止段，`imu_run1.csv`）：

| 通道 | 前 std | 后 std | 前 峰峰 | 后 峰峰 |
|---|---|---|---|---|
| gx °/s | 0.159 | 0.102 | 4.92 | 2.28 |
| gy °/s | 0.120 | 0.081 | 2.79 | 1.08 |
| gz °/s | 0.107 | 0.074 | 1.60 | 1.24 |
| ax m/s² | 0.0133 | 0.0075 | 0.80 | 0.18 |
| ay m/s² | 0.0200 | 0.0150 | 0.73 | 0.42 |
| az m/s² | 0.0089 | 0.0056 | 0.27 | 0.06 |

运动段 gz 峰值 193.4 → 193.3°/s、总转角 −730.95° → −730.97°：10Hz 低通不吃转动信号。

惯性积分（每段静止末尾比：倾角误差 = 算出的重力方向 vs 加速度计；位置 = 水平漂移，真值是车只在原地转，135~198s 遥控开过）：

| 方案 | 倾角误差最大 | 位置漂移 @19s | @65s | @135s | @299s |
|---|---|---|---|---|---|
| 原始（当水平、g=9.81） | 76° | 240m | 5.2km | 21km | 112km |
| + 调水平 | 73° | 118m | 3.8km | 15km | 89km |
| + 减零偏 | 10.7° | 5.8m | 452m | 5.9km | 33km |
| + 去尖峰 + 低通 | 10.7° | 5.8m | 451m | 5.9km | 33km |
| + Mahony 倾角修正 | **0.10°** | 0.6m | 36m | 105m | 233m |
| + ZUPT | 0.10° | 0.00003m | 0.75m | 1.15m | 23m |

结论：
- **姿态能用**：调水平 + 减零偏 + Mahony 后倾角误差 ≤0.1°（固件 3~4°）；yaw 用去尖峰、减零偏后的 Gyro[2] 积分，静止不漂（固件会漂）
- **位置不能单靠 IMU**：最好的组合在原地转、静止为主的 300s 里还漂 23m，主要是 135~198s 那 60s 运动里漂的。加速度二次积分误差随时间平方涨，只能给 lio_ekf 当辅助（静止检测 / ZUPT、短时间预测），不能当里程计
- 低通对积分几乎没影响（积分本身就是低通），对静止检测、控制反馈有用
- **没做**：拿雷达当真值验陀螺比例（base 跑着时 `ros2 bag record /robot/imu /lio_odom` 录一段转圈的，比两边转角）

### bridge 改新协议 + IMU 积分里程计（10-30）

- `common.hpp`：`PcUpFrame` 42B；`UpFrameParser`（CRC 不过丢 1 字节重新对齐、滤掉 NaN/Inf）；`UpFrameAverager`（N 帧平均，Yaw 取最后一帧）。`serial.yaml` 波特率 921600
- `robot_bridge_node`：
  - `/robot/yaw`、`/robot/yaw_speed` 照旧（10 帧平均 → 100Hz，`yaw_avg_frames`），下游 EKF / lio 不用改。**这还是固件融合的 Yaw，转弯后会带偏、静止时会走**，以后要换成自己积分的陀螺
  - 新话题 `/robot/imu`（`sensor_msgs/Imu`，SensorDataQoS，`imu_link` 系，5 帧平均 → 200Hz，`imu_avg_frames`）：原始陀螺（rad/s）和加速度，**不带姿态**（`orientation_covariance[0] = -1`），协方差按静止实测
  - 时间戳：帧里没有时间，同一批到达的帧按 1ms 往前推，保证单调
- 新节点 `imu_odom_node`（`robot.launch.py` 跟 base 一起起）：订阅 `/robot/imu`，处理和 `imu_analyze.py` 一样（开机静止 2s 标零偏、调水平，四元数积分，Mahony 修倾角，ZUPT），发 `/imu_odom`（`nav_msgs/Odometry` 50Hz，`imu_odom` → `imu_link`）和 `/imu_odom/still`（Bool，静止状态变化时发）。服务 `/imu_odom/reset` 重新标定。**不发 TF、不进 EKF**
  - 开机 2s 内车要静止（有人推车会重新开始标定）
  - `imu_link` 和车头的 yaw 关系没标，位置方向只在 imu 自己的系里有意义
- 单测 `test/test_imu.cpp` 7 个（文档示例帧、重新对齐、分块到达、平均、标定调平、标定期间被推、yaw 积分 + ZUPT、匀加速积分），加上 `test_cmd_control` 共 18 个全过
- 拿 `imu_run1.csv` 喂 C++ 实现回放（200Hz，`/tmp/imu_replay/replay.cpp`）：yaw 和 Python 一致；静止段倾角误差 0.74°（只用前 2s 标定，Python 版是全部静止段，所以更好）；300s 后位置漂 61m（Python 23m，差别同样在标定段长短），只能当参考

## 2026-10-27：开机自启、每人打一次招呼、定位丢失滴滴 + 原地转

### 开机自启（已装、重启验证过）
- systemd **用户服务** `web/max_nav_robot.service`（linger 已开，开机不用登录），`web/install_service.sh [--now|--remove]` 安装；改了 .service 要重跑。日志仍在 `/tmp/max_ui.log`
- `redeploy.sh` 检测到服务已启用就改走 `systemctl --user stop/start`（不然服务外再起一个后端抢 8000）
- 用户服务的原因：重启不要 sudo；PulseAudio 在用户会话里。开机到网页能开约 30~60s

### 10-27 实测问题（13:26~13:28）
- 只打一次招呼：第一轮打完 24s 用户就取消了（`cooldown` 20s 挡着）；第二轮打完 11s 后定位丢失，丢失/恢复期间遇人状态机不 tick
- 定位丢失后恢复不了：打完招呼（人在 1.4m）继续巡逻 10s 内点率掉到 0.26 → lost；之后外扩搜索每次都搜满 40m（**19s/次**，132 万个位姿），全图最好只有 0.38~0.45 < `recover_score` 0.5，5 分钟没恢复。机器人在原地，局部 0.5m 圈也只有 0.4 左右，原因没查清（人围着挡激光？），40m 半径太浪费 CPU，可以考虑限到 8m

### 改动（13:57 已上机器人编译、重启；**没实测**）
- 打招呼按 person_tracker 轨迹 id 去重（`greeter.py`）：画面里多个人时挑最近的、没打过的，`/person/approach` 新字段 `target_id` 指定走向这条轨迹（`robot_interfaces` 改了，要重编 `robot_interfaces person_locator`）；中途 tracker 换成打过的人不算锁定。轨迹丢了再出现是新 id，会再打。`greet.hold` 8→**10s**（打完等待），`cooldown` 20→3s
- 巡逻中定位丢失（`mission.py` + `config.yaml` 的 `lost:`）：每 `beep_interval` 10s 播 `web/voice/beep.wav`（滴滴，`voice.py` 找不到 `<名字>_<语言>.wav` 就用 `<名字>.wav`）；原地转 `turns` 1 圈（`turn_speed` 0.4rad/s，约 16s，`ros_link.turn()` 10Hz 发 `/cmd_vel`），转完还没恢复就停着继续滴。恢复 / 巡逻取消 / 急停时停转停滴。没在巡逻时丢失不滴不转
- `map_localizer` 外扩搜索确认：两次搜索之间机器人在转，原来按 map→base 比一致永远对不上；候选改存 map→odom，确认时按里程计推到当前时刻再比
- 测试：后端 116 个、person_locator 34 个、`test_global_search` 6 个全过
- 上机器人：`bash rsync.sh`，机器人上 `setsid nohup bash ~/max_robot/ros_ws/src/web/redeploy.sh robot_interfaces person_locator robot_nav > ~/max_robot/redeploy.log 2>&1 < /dev/null &`
- 实测要看：几个人站在路线上各打一次、打完等 10s 继续巡逻、同一个人不再打；遮激光让定位丢失 → 滴滴 + 原地转一圈（人在旁边、遥控器在手）

### 部署后（14:10 检查，没查完）
- 13:51 第一次 redeploy 失败：ssh 里命令敲了两遍，两个 colcon 同时编 `robot_interfaces`，生成文件被写坏（`JSONDecodeError: Expecting ',' delimiter`）。**redeploy 只起一个**，进度看 `cat ~/max_robot/redeploy.log` 到「完成」
- 13:53 重跑成功（3 个包 3min56s），13:57:39 服务起来，网页 200
- 14:09 检查：服务 active，rosbridge / points / camera / led / person 在跑，**但 base（robot_bridge、sllidar、lio_slam、lio_ekf）不在进程列表**，状态机一直「定位 无数据」；`/tmp/max_ui.log` 里有两次 `RCLError: failed to initialize wait set: the given context is not valid`（没看到是哪个进程的）
- 紧接着机器人 ping 不通、ssh `kex_exchange_identification: Connection closed`，像是在重启或断电，原因没查
- 下一步：机器人回来后 `uptime` 看是不是重启过；网页状态页看 base 进程日志（或 `grep -B3 -A6 Traceback /tmp/max_ui.log`）；base 起不来先在状态页手动重启 base 看报错。重启过的话时间会回到 2000-01-01（没 RTC），要 `sudo date -s`

## 2026-10-26 23:20：打招呼时 LED、语音没出来

- 23:15 实测：任务日志 `[搜索] 看到人脸 2.4m` → `[打招呼] 距离 1.9m` → 8s 后 `继续`，流程对，但屏和语音都没出来
- LED：`/led/state` 一直 `连接失败: Device ... was not found`。BlueZ 里还挂着到屏的旧连接（`bluetoothctl info` 显示 `Connected: yes`）——之前重启时 led_node 被强杀，连接没断，屏被占着不广播。手动 `bluetoothctl disconnect` 后马上连上。**修复**：`led_node` 连接失败时查 `bluetoothctl info`，是 `Connected: yes` 就先断掉再重连
- 语音：`paplay` 本身正常（退出码 0），但 USB 声卡 sink 音量只有 **20%**（-42dB），听不见。**修复**：`voice.py` 播放前 `pactl set-sink-volume <device> <volume>%`，`config.yaml` 的 `voice.volume`（默认 100，-1 = 不动）。单测 1 个，后端 111 个全过

## 2026-10-26 晚：巡逻遇人实测 1 —— 看到人后不走过去、反而开走

- 现象（21:50 第一次实测，人在 2.3m）：任务日志 `[搜索] 看到人脸 2.3m，走过去` → 3s 后 `[空闲] 目标丢了` → 巡逻继续去「客厅」，用户感觉在远离。1s 后又 `暂停（定位丢失）`
- 原因：person 日志里只有 `approach 已取消`，没有 `锁定 #..`，也没发导航目标。`/person/approach` 刚开始时 person_tracker 还在 searching（要在 `face_within` 1.5s 内再看到这张脸才锁定，检测只有 2.3Hz、257ms/帧），`/person/state` 里还没有 `target`；greeter 把「还没锁定」也算成「目标丢了」，3s（`lost_timeout`）就取消 approach、恢复巡逻。机器人那 3s 只是停下，之后的移动是巡逻往下一个点开
- 修复（`greeter.py`）：锁定过目标以后才按 `lost_timeout` 判丢；锁定前等 person_tracker 自己的 `search_timeout`（5s，失败时 approach 返回 failed），再加 `greet.lock_timeout`（8s）兜底。单测 2 个（共 109 个全过）
- **没解决**：如果 5s 内一直没再看到脸（人转身、检测太慢），还是会放弃继续巡逻；可以把 `person_tracker.yaml` 的 `face_within` 调到 3s。定位丢失是另一个问题，没查

## 2026-10-26 晚：person / led 开机自启 + 自检

- `config.yaml` 的 `autostart` 加了 `led`、`person`（之前要在状态页手动起）。person 常驻约占 1 个核
- 状态页「自检」新增：
  - USB 声卡：`serial_devices.speaker` = `/dev/snd/by-id/usb-_HECATE_G1200-00`（权限不够提示加 audio 组）
  - 人脸检测：模型文件（`person_tracker.yaml` 的 `model_path` + `_outputs.json`、`face_model`）→ 进程在跑 → 1s 内有 `/person/state` → `face_model` 已加载 → `det.hz` ≥ 0.5，显示检测频率和耗时
  - LED 屏：有蓝牙适配器 → 没被 rfkill 屏蔽 → 进程在跑 → `/led/state` `connected`；连不上时显示 led_node 报的错
- `ros_link` 多订阅 `/led/state`（transient local），加 `person_info()`、`led_state()`；单测 `tests/test_diag.py` 2 个，后端共 107 个全过

## 2026-10-26 晚：巡逻路线参数文件

- `~/max_robot/patrol.yaml`（`config.yaml` 的 `patrol_file`，每台一份，不进仓库）按**点位名**写路线：`maps: {<地图名>: {routes: [{name, points, loop}]}}`，示例 `backend/patrol.example.yaml`
- `backend/patrol_file.py`：后端启动时同步所有地图，`stack.start_nav`（起导航 / 切地图）时再同步那张，所以改了文件重新进导航就生效。同名路线以文件为准，网页 / API 建的其他路线不动，文件里删掉的路线不会删。点名找不到、地图不存在只写日志（「巡逻路线 ... 没生成」）
- **只生成路线，不自动开始巡逻**（用户选的）：`POST /api/v1/tasks {"type": "patrol", "route": "家里一圈"}`
- 网页「任务」页签顶上「巡逻」一行：选路线（当前导航地图的，记住上次选的）→「一键巡逻」；巡逻中换成「停止巡逻」（cancel 巡逻任务）。没开导航显示「先开导航」，地图没路线提示去写 patrol.yaml。**没在浏览器里实际点过**
- 机器人上已放一份：`map_20261014_181452` 的「家里一圈」= 客厅 → 厨房 → 卧室 → 家，循环。只有这张图有点位；`map_20261022_181620`（10-26 用来导航的）一个点都没有，要先在网页上标点再写进文件
- 单测 `tests/test_patrol_file.py` 3 个，后端共 101 个全过

## 2026-10-26 晚：piper TTS 固定话语

- 需求：打招呼时用 USB 声卡说一句固定的话，中英两种模式。中文「你好，我是麦斯。你可以对我说：你好麦斯，开始对话。」（7.7s），英文 "Hello, I am Max. You can say, hello Max, to start a conversation with me."
- **机器人上不跑 piper**（板子负载已经 11~12）：本机预先合成 wav，跟仓库一起 rsync
  - `web/voice/phrases.yaml`：话语和音色；`web/voice/gen_voice.py` 合成 `<名字>_<语言>.wav`（现在是 `greet_zh.wav` / `greet_en.wav`，已进仓库）；`length_scale` 调语速（>1 变慢），现在中文 1.25、英文 1.0。**用户最后定了用英文原速**（`voice.lang: en`），中文 chaowen / xiao_ya 都试听过，没选
  - 本机环境：仓库根 `.venv_piper`（piper-tts 1.8.0 + pyyaml、unicode-rbnf、sentence-stream、transformers，已加进 .gitignore）；音色在 `~/max_robot/piper_voices/`（hf-mirror 下载）。改话语：改 phrases.yaml → `.venv_piper/bin/python ros_ws/src/web/voice/gen_voice.py --play` → rsync
  - 中文用 `zh_CN-chaowen-medium`（男声，CC0）。**huayan 走 espeak 音素，中文发音很怪，用户否了**；xiao_ya（女声）数据集只许非商用
  - chaowen / xiao_ya 是拼音音素，要 g2pW：`g2pw.tar.gz`（hf-mirror 的 piper-checkpoints 数据集）解压到 `piper_voices/g2pW/`，再从 `g2pW==0.1.1` 的 wheel 里取 `bopomofo_to_pinyin_wo_tune_dict.json`、`char_bopomofo_dict.json`、`bert-base-chinese_s2t_dict.txt` 放进同一目录（不装这个包，它依赖 torch）。分词器 bert-base-chinese 第一次从 hf-mirror 下到 `~/.cache/huggingface`
  - 坑：本机 `ALL_PROXY=socks://...` 会让 transformers 下载报 `Unknown scheme for proxy URL`，脚本里已去掉；报 `wave.Error: # channels not specified` 是合成前就出错了，往上翻真正的异常
- 后端 `voice.py`：起一个播放子进程，不等结束，上一句没播完先停掉；默认 `paplay`（PulseAudio），`device` 填 sink 名，也可以换成 `aplay -q` + `plughw:CARD=...`。没有 `XDG_RUNTIME_DIR`（setsid nohup 从 ssh 起的后端）时补 `/run/user/<uid>`
- `config.yaml`：`voice:`（`enabled`、`lang: zh|en`（现在 en）、`player`、`device`）；`greet.voice: greet`（进 greet 时播 `greet_<lang>.wav`，`""` = 不播）
- 试播：`cd ros_ws/src/web/backend && python3 voice.py greet en`
- 单测 `tests/test_voice.py` 3 个 + `test_greeter.py` 加 1 个
- 机器人上：USB 声卡已插（`/dev/snd/by-id/usb-_HECATE_G1200-00`，ALSA card 1 `G1200`），`voice.device` 按 by-id 绑定 sink `alsa_output.usb-_HECATE_G1200-00.analog-stereo`；声卡拔了 paplay 会失败，后端日志有「语音播放退出码」

## 2026-10-26 深夜：CPU 开销、稳定性

现象：导航时点云对不上地图（score 0.13）、nav2 拒绝目标、ros2 命令行卡住。根因都是板子过载（load 10~25）和重启留下的 FastDDS 残留。

| 改动 | 效果（机器人实测） |
|---|---|
| lio ICP 关键帧缓存：`ICPSequence` 只在换关键帧时 `setMap`（法向量 + kd-tree），以前每帧对同一个关键帧重建 | 单帧匹配本机 9.1→1.4ms（-84%），`test_lio_deskew` 里有对比计时 |
| `scan_to_dp` 去掉 `std::execution::par_unseq`（几百个点，TBB 调度比计算贵） | — |
| lio 只处理最新一帧（积压的旧帧丢掉，DEBUG 日志） | odom 延迟 1.3~3s → 0.12s |
| lio 进程 `OMP_NUM_THREADS=1`、`OMP_WAIT_POLICY=PASSIVE`（`robot.launch.py`）：libpointmatcher 默认 8 个 OpenMP 线程各自旋 10% | **lio 95% → 9% CPU** |
| 相机 640x480（`camera.yaml`）+ 只按 `publish_rate` 10Hz 发布 | camera_node 100% → 33% |
| nav2 `bt_navigator.default_server_timeout` 20→1000ms | 负载高时 bt_navigator 不再卡 inactive |
| 降速：MPPI `vx_max` 0.25→0.18、`wz_max` 0.8→0.5、原地转 0.6→0.5；`controller_frequency` 10→5Hz（`model_dt` 0.2、`time_steps` 20，预测仍 4s） | MPPI 计算量减半，每帧位移/转角小，lio、定位跟得上（没实测导航） |
| 周期日志关掉（`[IMU]` `[RX]` `[CMD]` `ICP ok` 等改 DEBUG），只打丢失相关：`ICP 开始被拒` / `ICP 恢复` / `reset keyframe` / 定位状态切换 / 外扩搜索结果 | — |
| 任务层：nav2 拒绝目标 / action server 不在线时巡逻暂停 5s 重试同一个点，不再一路跳过 | — |
| 定位阈值：`min_inlier_ratio` 0.5→0.4，判丢失还要被拒这串的平均内点率 < `lost_score` 0.3，恢复门限 0.6→0.5（现场正常跟踪 0.42~0.58） | — |

- **相机换了 640x480，原来 1280x720 的标定不能用了**：要在网页相机窗口重新标定；没标之前 person_tracker 按 `fallback_hfov_deg`（70°）估内参，人的方位不准
- **重启用 `web/redeploy.sh`**（停后端 → 停残留进程 → 可选编译 `-j4` → 清 `/dev/shm/fastrtps_*` → 起后端），ssh 里要 `setsid nohup ... &`。后端收到 SIGINT 60s 都退不干净，不清共享内存的话新节点之间发现不了（命令行卡住、`/map` 没发布者）
- 机器人 23:3x 自己重启过一次（时间回到 2000-01-01：没 RTC、NTP 没生效，查不到原因；用本机时间 `date -s` 设回去了）；后端没有开机自启
- 当时还没解决：rosbridge（网页开着时 ~100%，网页 `/tf` 订阅没节流）、person_tracker 80%

## 2026-10-26 晚：动态点过滤、定位丢失后外扩重定位、任务总状态机

### 动态点过滤 `robot_nav/src/common/dynamic_filter.hpp`

- 和约 0.3s 前的一帧比（相邻两帧只隔 0.1s，人顺着身体方向走时两帧点还重叠，看不出动）：历史帧按里程计增量链变换到当前车体系，当前点到历史帧最近点距离 > `speed·dt + margin` 就算动态，再沿扫描顺序扩张到同一物体（相邻 < 0.12m）
- 动态点 > `max_ratio`(30%) 说明运动预测错了，本帧不过滤；刚露出来的背景只会被丢 ~0.3s
- 用在两处：`lio_slam_node`（ICP 前把动态点 range 置 +inf，**不能用 NaN**：`scan_to_dp` 只判 `r<min||r>max`，NaN 会漏过去；关键帧也不含动态点）和 `map_localizer_node`（匹配和评分前去掉）
- 参数（两个节点同名）：`dyn_enable` `dyn_speed`(0.5m/s) `dyn_margin`(0.06m) `dyn_ref_dt`(0.3s) `dyn_max_ratio`(0.3)。lio 在 `config/lio_slam.yaml`，localizer 没有 yaml，默认值在代码里
- lio 日志每 3s 打一次 `dynamic points dropped: n/total`；localizer 的动态比例在 `/localizer/state` 的 `dynamic`

### 定位丢失 → 外扩重定位 `map_localizer`

- 状态机（`/localizer/state`，String JSON 2Hz：`state` `score` `rejects` `dynamic` `recover{score,radius,confirming}` `why`）：
  - `tracking` ──连续 `lost_after_rejects`(20 帧≈2s) 被拒──▶ `lost` ──（`auto_recover`）──▶ `recovering`
  - `recovering`：每帧先按预测做普通匹配，内点率 ≥ `recover_score`(0.6) 直接回 `tracking`（短暂遮挡）；否则每 `recover_interval`(1s) 做一次**从最后可信位姿开始一圈圈往外扩**的搜索（`global_search.hpp`，半径 0.5/1/2/4/8/16/40m，每圈位置步长 0.15m × 360° yaw 步长 5°，粗评分 top 8 再 GN 精配；某一圈内点率 ≥ 0.6 就停，不再外扩）。**连续两次搜到的位姿一致**（0.3m / 10°）才采用 → `tracking`
  - 收到 `/initialpose` 任何状态都回 `tracking`；服务 `/localizer/relocalize`（Trigger）手动进 `recovering`
  - 候选位置只取地图已知空闲格、离墙 ≥0.15m
- 实测正常跟踪的内点率 0.51~0.58（10-26，score 门限 `min_inlier_ratio` 0.5），所以恢复门限定 0.6；**真实地图上的搜索耗时、误报率没测**，单测在合成 10x8m 房间：近处第 1 圈 5ms，3m 外 60ms，乱点不误报
- 单测 `test/test_global_search.cpp`（搜索 3 个 + 动态过滤 3 个）

### 任务总状态机 `web/backend/mission.py`

- 状态：空闲 / 巡逻 / 丢失 / 恢复 / 人脸（greeter search，走向人）/ 等待（greeter greet，屏显示 hello）/ 暂停（其他原因的 waiting）
- 定位 `lost`/`recovering` → 取消遇人、`pause_patrol("lost")`（导航停下）；回到 `tracking` → `resume_patrol()`。`task_runner` 里 `wait_reason=lost` 不走 `wait_timeout` 自动继续
- greeter 现在由 mission 驱动：定位丢失/恢复中不 tick
- **每 3s 打一行当前状态**：后端输出 `[状态机] ...`（`/tmp/max_ui.log`）+ 网页「任务」页签单独一栏「状态机（每 3s）」，不混进事件日志；状态变化（`状态机 巡逻 → 丢失` 等）进任务日志
- 例：`[巡逻 12s] | 巡逻 running 2/5 → 门口 | 定位 tracking 0.55 动态 3% | 遇人 空闲`
- 单测 `tests/test_mission.py` 4 个，后端共 105 个全过

## 2026-10-26：EKF 修复、外参标定、人脸、LED 巡逻打招呼、任务日志

### 一、定位「静止都会飞」：EKF 融合了两个参考系不同的 yaw

- 现象：机器人静止，网页上位姿来回抖。探针实测（10s，1Hz）：`/lio_odom` yaw 稳在 16.9°，`/robot/yaw`（MCU）稳在 -86.7°，`/lio_ekf_odom` yaw 却在 -80.3 ~ -82.6° 之间跳，map→base yaw 跟着 ±1°
- 原因：`lio_ekf.hpp` 的 `update_yaw` 把 MCU 绝对 yaw 直接当观测，`update_lio` 又用 lio 自己参考系的 yaw，两者差 104°（lio 重启过、MCU 没断电就会这样）。100Hz 的 MCU 观测和 10Hz 的 lio 观测轮流把 yaw 往两边拉
- 修复：初始化（`set_state`）后第一帧 MCU yaw 只记偏差 `yaw_off = x_yaw - mcu_yaw`，之后用 `mcu_yaw + yaw_off` 当观测；节点日志打一行 `/robot/yaw aligned to lio frame: offset ... deg`
- 单测 `robot_nav/test/test_lio_ekf.cpp`（3 个：静止 104° 偏差不跳、对齐后跟随 MCU 转动、跨 ±180°），本机过；`test_velocity_kf` 也过
- **已上机器人并复测**（10-26 20:55）：编译、重启后端（base 跟着重启）后静止 12s，`/lio_ekf_odom` yaw 波动 0.01°（修复前 2.3°），位置抖动约 1cm。重启后要重新开导航、给初始位姿
- 当时板子 load 11~12（8 核）：`lio_slam` 163%、`person_tracker` 110%、`camera_node` 95%、rosbridge 95%。`/scan` 10Hz、`/lio_odom` 16Hz、`/lio_ekf_odom` 23Hz 都正常，不是掉帧

### 二、相机-雷达外参标定（只标相机 yaw）

- `person_locator/extcal.py`：每帧画面里只有一个人时，记 (框中心 u, 相机算的方位 θc, 激光里那个人的方位 θl)，都在 base_link 下。修正量 = median(θl−θc)，3×MAD 外剔除；人左右覆盖 ≥20° 时再用针孔模型 `u−cx = fx·tan(ψ−θl)` 粗估 fx，和当前内参差 25% 以上就提示重标内参。单测 `test/test_extcal.py` 7 个
- 节点：`/person/extcal_start`、`/person/extcal_solve`、`/person/extcal_save`（std_srvs/Trigger）；结果写 `~/max_robot/calib/camera_extrinsic.yaml`，**`robot.launch.py` 启动时读里面的 yaw** 放进 `base_link→camera_link`（文件没有或坏了就当 0）。保存后要重启 base
- 网页「人员跟随」下面「相机-雷达外参」：开始采集 / 停止并计算 / 保存，显示样本数、跳过原因、方位覆盖直方图、yaw、残差、fx 粗估
- 用法：机器人不动，画面里只站一个人，1~5m 处左右慢慢走到覆盖格基本变绿。不需要开导航（采样走 base_link，不经过 map）

### 三、人脸检测 + 巡逻遇人打招呼

- `person_locator/face.py`：OpenCV `FaceDetectorYN`（YuNet `face_detection_yunet_2023mar.onnx`，要 OpenCV ≥4.8，机器人是 4.11；本机系统 Python 的 4.5.4 跑不了）。**只在人体框上半部分里找**：整张 640x360 要 80~90ms，裁剪后约 17ms。模型在机器人 `~/max_robot/models/`，不在 git 里（opencv_zoo 下载，sha256 `8f2383e4...52fa4`）
- `person_tracker`：参数 `face_model`、`face_conf`、`require_face`（默认 true，approach 只锁最近 `face_within`=1.5s 内看到过脸的人）。`/person/state` 加了 `boxes`（归一化的人体框/人脸框，1s 内的）、轨迹的 `face_age`、`det.faces`/`face_ms`。检测统计挪到 map TF 之前，没开导航也能看到检测在跑
- 到达人面前时发 `/person/arrived`（String JSON），给语音用
- 网页：相机窗口预览叠检测框（绿=人、红=正脸、黄=侧脸），旁边「启动检测/停止检测」直接起停 `person` 进程（不在 autostart，用户要求先当调试选项）；「人员跟随」面板标题旁也有同样按钮
- 后端 `greeter.py`（巡逻遇人状态机，`config.yaml` 的 `greet:`）：
  - idle：巡逻中看到人脸且 ≤ `detect_distance`(5m) → search：暂停巡逻、发 `/person/approach`（停在 `approach_distance` 1.5m），屏不变
  - search：跟踪距离 ≤ `greet_distance`(2m) → greet（**这一段不要求看到脸**，近处人脸拍不全，用激光+跟踪的锁定目标距离）；目标丢 3s / approach 结束还没进 2m / 40s 超时 → 回 idle 继续巡逻
  - greet：LED 显示 `text`（`hello i am max`），`hold` 8s 后屏换回眼睛、取消 approach、恢复巡逻；之后 `cooldown` 20s 不再触发；中途用户取消巡逻也会收尾
  - `ros_link.py` 加了 `/person/approach` action 客户端、`/led/text`、`/led/eyes` 发布；`task_runner` 加 `pause_patrol` / `resume_patrol`
- 网页新页签「任务」（`TaskLogPanel.vue`，接口 `GET /api/tasklog?since=`）：上面是当前巡逻/前台任务和遇人状态机，下面是只记任务逻辑的日志（`tasklog.py`，巡逻开始/暂停/继续/完成、搜索、打招呼、放弃原因、急停），不会被 ROS 节点输出刷掉
- 实测步骤：状态页起 `led`、`nav`、`person` → 开一条巡逻路线 → 人站在路线附近 → 「任务」页签应依次出现 搜索 → 打招呼 → 空闲（继续巡逻），屏 眼睛 → hello i am max → 眼睛

### 四、LED

- `ledctl.eyes_gif()`：32x16 蓝色双眼，眨眼、左右看，循环（约 10KB）；`led_cli eyes [--color r,g,b]`
- `led_node`：新话题 `/led/eyes`（Empty）；参数 `idle: eyes`（连上屏先显示眼睛；改成 `""` 就不管屏上原来的内容）、`eyes_color`
- 后端进程列表加了 `led`（不在 autostart）
- 机器人上第一次用要做的都做了：`sudo rfkill unblock bluetooth` + `bluetoothctl power on`（**重启后又被软屏蔽过一次没确认，10-26 重启后看是 unblocked**）、`pip3 install --user bleak==3.0.2`、`~/max_robot/fonts/cusong16.ttf`
- 坑：本机 10-25 调试留下的 `led_node` 一直占着屏，机器人报 `Device ... was not found`；屏同一时间只能连一台

### 五、网页其他

- 去掉了地图上的「轨迹」图层（前端每帧往数组里存位姿，最多 5000 个点，用户嫌乱、开销大）；`rviz.launch.py` / `rviz_sim.launch.py` 去掉了 `odom_path_node`（累积 `/lio_odom_path`、`/lio_ekf_path`）
- Nav2 的 `/plan`、`/local_plan` 还在显示（不累积）

### 六、网络

- 机器人无线：热点「罗莳远」优先级 20（DHCP）；TP-LINK_BF09(_5G) 自动获取、优先级 0。热点配置里原来多挂了个 `192.168.10.33/24`，和有线同网段会把有线搞断，已删
- 本机 `rsync.sh` / `fetch_arm64_deps.sh` 默认 `ROBOT` = 有线 192.168.10.42
- 10-26 下午机器人断电重启过一次（有线 ARP 不回、扫段只有本机），之后恢复

### 七、其他发现

- 语音模块（亚博 Speech_Lib，CH340 串口 `1a86:7522`）是离线固定命令词：`speech_read()` 只返回命令词 ID，`void_write(id)` 只能播芯片里预存的第 id 条音频；改词条要去厂家平台重新生成固件烧录。`ROS2源码.zip`（项目根，未进 git）是亚博 X3/R2 小车的工作空间，只有调用代码，没有 Speech_Lib 本身。用户说语音具体待定
- `rviz.launch.py` 里 laser TF 没有 yaw 90°，和 `robot.launch.py` 不一致，两个同时跑会冲突（没改）
- 机器人上 `pytest` 坏了（`_pytest.scope` 缺失），板上只能做 import 检查

## 2026-10-25：蓝牙 LED 软屏 `led_display`

屏：16×32 全彩点阵软屏，蓝牙名 `LED 16*32-D932FE-L`，地址 `7D:39:31:D9:32:FE`，官方 App「LEDCanvas」（安卓包名 `com.led.ledcanvas`，主板是杰理蓝牙芯片）。网上没有公开协议，**协议是反编译 LEDCanvas v1.6.3 安卓包（jadx）得到的**，关键代码在 App 的 `com.led.ledcanvas.ble.{BleManager,BleSendManager,ImageAgreement}`。

### 协议

- BLE，不用配对、不用密码。**同一时间只能连一台**，手机 App 连着时电脑/机器人连不上
- 服务 `C820`：`C821` 写命令、`C822` 写大块数据（write without response）、`C823` notify 回复
- 服务 `AE00`（`AE01`/`AE02`）是杰理 OTA，刷固件用，**代码里不碰，别往里写**
- 每条命令 = 负载 + CRC16/MODBUS（初值 0xFFFF、多项式 0xA001），**CRC 大端**。例：亮度 30 = `00 01 01 1e 7c d0`
- 常用命令（负载，不含 CRC）：亮度 `00 01 01 <1..100>`；开关屏 `00 03 00 01 <0/1>`（加 CRC 后补 0 到 16 字节）；速度 `00 02 00 01 <v>`（同样补到 16 字节）；旋转 `51 01 01 <0/1>`；时钟 `0e 01 0a <样式> <24h> <显示日期> <年 u16> <月-1> <日-1> <时> <分> <秒>`。App 里还有 `50 01 01 01`（重置）、`52 ...`（设密码），**没测、库里没做，别乱发**
- 图片、动画、文字都是**直接发 32×16 的 GIF 文件**，屏自己解码（App 自带素材就是 32×16 GIF）：
  1. `C821` 发 `08 02 05 <slot> <GIF 的 CRC32C u32 大端>`，slot 0 = 立即显示
  2. 屏回 `08 02 xx 01` = 开始传；`xx xx xx 03` = 屏上已经是这张，不用传
  3. `C822` 逐包发：`01 08 02 | 总长 u32 | 序号 u16 | 本包长 u16 | 数据 | CRC16`，**每包等屏回 `01 01 .. .. .. 01` 再发下一包**
  4. 最后一包确认后 `C821` 发 `01 02 01 01`，屏回 `01 02 01 01` 成功；第 4 字节 >1 是校验错误
- 每包数据长度 = ATT MTU − 26（和 App 一致）。BlueZ 协商到 517，每包 491 字节，34KB 的 GIF 71 包、几秒发完。**bleak 在 BlueZ 上不先 `_acquire_mtu()` 会一直报 MTU=23**，每包只剩 7 字节，库里已处理

### 代码 `ros_ws/src/led_display`（ament_python）

- `led_display/ledctl.py`：协议库，**不依赖 ROS**，`LedPanel` 异步类（`brightness`、`power`、`speed`、`rotate`、`clock`、`send_gif`、`show_image`、`show_text`）；`prepare_gif` 把任意图片/GIF 转成 32×16（`contain` 留黑边 / `cover` 裁剪铺满 / `stretch`），`text_gif` 文字渲染成 GIF，宽于 32 像素就从右往左滚动
- `led_display/cli.py`：`ros2 run led_display led_cli text "你好" --color 0,255,0`、`brightness 50`、`gif <文件> --fit cover`、`power off`、`clock`；`-v` 打印收发字节
- `led_display/led_node.py`：常驻节点，保持长连接、断了 5s 重连
  - 订阅 `/led/text`（String，纯文字或 JSON `{"text": "...", "color": [r,g,b]}`）、`/led/gif`（String，机器人上的文件路径）、`/led/brightness`（UInt8）、`/led/power`（Bool）
  - 发布 `/led/state`（String JSON `{connected, showing, error}`，transient local）
  - 上传一张要 1~3s，期间来多条只发最新的
  - 参数 `config/led.yaml`：`address`、`font_path`、`color`、`brightness`、`reconnect_interval`、`verbose`
- 给巡航用（STAGE2）：识别到人后 `ros2 topic pub --once /led/text std_msgs/msg/String "{data: '欢迎光临'}"`，或者节点里发同样的消息
- 字体：`cusong16.ttf` 是 LEDCanvas 安装包里的 16 点阵宋体，16 像素高最清楚。**有版权、仓库是公开的，没放进 git**；放到 `~/max_robot/fonts/cusong16.ttf`（本机已放）。找不到时按顺序退回 wqy-microhei / Noto Sans CJK / DroidSansFallback，都没有就报错。从安装包取：`unzip -j LEDCanvas-*.apk assets/fonts/cusong16.ttf -d ~/max_robot/fonts/`
- 依赖：`python3-pil`（apt）、`bleak`（pip，本机系统 Python 装的是 `pip3 install --user bleak==3.0.2`）

### 测试

- 单测 7 个（CRC、命令字节、分包、GIF 尺寸、文字滚动），全过：`cd ros_ws/src/led_display && PYTHONPATH=. /usr/bin/python3 -m pytest test/`
- 本机连真屏测过：亮度、发 192×192 的 GIF（转成 32×16、50 帧、34KB）、「hello 你好」滚动、`led_node` 收 `/led/text` + `/led/brightness` 后 `/led/state` 显示 `connected: true`
- **没测**：开关屏、速度、旋转、时钟、`/led/gif`、长时间挂着断线重连

### 上机器人（还没做）

10-25 机器人 192.168.1.124 能 ping 通但 ssh 超时，没上去看。上机器人前要先确认：
1. 机器人有没有蓝牙：`ls /sys/class/bluetooth`、`systemctl is-active bluetooth`、`bluetoothctl show`。RDK X5 没有就插 USB 蓝牙棒
2. 装依赖：`pip3 install --user bleak==3.0.2`（机器人是 Python 3.10，bleak 3.x 支持）、`sudo apt install python3-pil`
3. 拷字体到机器人 `~/max_robot/fonts/`
4. rsync，`make_remote.sh --packages-select led_display`，先 `ros2 run led_display led_cli -v brightness 30` 测通再起节点
5. 要的话加进网页后端 `config.yaml` 的进程列表（参照 `person`）

### 坑

- **扫不到任何蓝牙设备**（周围设备也一个都没有）：适配器卡在 discovering 状态，`bluetoothctl power off && bluetoothctl power on` 就好
- 屏和 BlueZ 连着时不再广播，`BleakScanner` 扫不到，库里会退回按地址直接连
- `package.xml` 注释里不能出现 `--`（XML 不允许），否则 colcon 把包识别成普通 python 包，不生成 ament 索引，`ros2 run` 报 `Package not found`
- 10-25 本机先做的独立版在 `~/ledctl`（自带 venv），和仓库里的 `ledctl.py` 一样，以仓库为准

## 2026-10-23：本地 /api/v1 与任务层

> 设计 `docs/superpowers/specs/2026-10-23-robot-api-v1-design.md`，实施计划 `docs/superpowers/plans/2026-10-23-robot-api-v1.md`（Task 1~9 已完成并提交，Task 10 上机验证没做）。**全部只在本机测过，还没 rsync 到机器人。**

### 做了什么

- **机器人身份**：`~/max_robot/robot.yaml`（`robot_id`、`name`、`api_tokens`），**不在仓库里**（rsync `--delete` 会覆盖仓库里的配置）。没有这个文件时后端照常起，`robot_id` 为 `unset-<hostname>`、`configured: false`。网页状态页「机器人身份」可设 id、名字、生成 / 删除 token（token 只在生成时显示一次）。文件权限 0600；文件坏了不会被覆盖写回
- **`/api/v1`**：统一返回 `{"ok": true, "data": ...}` / `{"ok": false, "code", "msg"}`，调用方看 `code`；认证 `Authorization: Bearer <token>` 或网页 cookie；所有返回带 `robot_id`。接口列表和错误码见 spec 第 5 节
- **任务层**（`backend/task_runner.py`，纯 Python 状态机）：`goto`（多点依次）、`guide`（限速单点，默认 0.15m/s）、`patrol`（按路线巡航，可 wait / resume，等待期间可插 goto/guide 子任务）。同时只有一个前台任务；下发前检查导航是否在跑、建图模式、定位分数、`map_id`、急停
- **ROS 连接**（`backend/ros_link.py`）：后端进程内的 rclpy 节点，用 NavigateToPose action 发导航、拿结果，取代原来子进程 `ros2 action send_goal`；限速发 `/speed_limit`（`nav2_msgs/SpeedLimit`）
- **地图标识**：`map_id` = 地图名，`version` = yaml+pgm 的 sha1 前 12 位。巡航路线存在 `<地图名>.annot.json` 的 `routes` 字段。切地图时结束正在跑的任务
- **软件急停**：`robot_bridge` 订阅 `/robot/estop`（Bool，transient local），true 时输出 0、平滑状态清零。后端 `POST /api/v1/estop` 取消所有任务并拒绝新任务，要手动 `/estop/release`；急停状态存文件，后端重启后仍在。ROS 没连上时急停接口报错（不会假装成功）。网页状态页可急停 / 解除。**只是软件保护，不替代遥控器和硬件急停**
- **旧接口**（`/api/points_goto`、`/api/nav/waypoints`、`/api/nav/cancel`）保留，内部改走任务层；网页上航点导航现在也是逐个单点 NavigateToPose，状态页不再出现「航点:」
- 事件推送 `WS /api/v1/events?token=<token>`：1Hz 状态 + `task_state`、`progress`、`person_found`、`waiting`、`resumed`、`wait_timeout`、`estop`

给上层（语音、平板、云）最常用的调用：

```bash
R=http://192.168.1.124:8000; H="Authorization: Bearer <token>"
curl -s -H "$H" -H 'Content-Type: application/json' -X POST $R/api/v1/guide -d '{"point": "A会议室"}'   # 返回 task_id
curl -s -H "$H" $R/api/v1/tasks/<task_id>     # 状态、剩余距离、预计时间
curl -s -H "$H" -X POST $R/api/v1/estop
```

### 配置（`backend/config.yaml` 的 `tasks:`）

- `min_score: 0.0`：定位分数门限，**0 = 不检查**，要上车看 `/localizer/score` 正常值后再定
- `wait_on_person: false`：巡航中发现人自动停下等待，人员检测没实测前**默认关**
- `guide_speed 0.15`、`person_distance 3.0`、`wait_timeout 120`、`person_cooldown 30`

### 测试

- 本机：`bash ros_ws/src/web/backend/tests/run.sh`（干净环境 + ROS + 仓库根 `.venv_web`；第一次要建 venv，命令在 run.sh 注释里），10-23 晚 88 个全过；`robot_bridge` 急停 gtest 在 `test_cmd_control`
- 上机验证（**全部没做**，会让机器人动，人要在场、遥控器在手边）：plan Task 10 Step 1~8
  1. rsync、`make_remote.sh --packages-select robot_bridge`、重启后端，日志里没有「任务层连不上 ROS」
  2. 状态页设 `robot_id`（spec 里举例用 `max-001`，还没正式定；设了就不能再改，上云后 MQTT 账号和 topic 都用它）、生成 token；`~/max_robot/robot.yaml` 权限 `-rw-------`
  3. 旧功能回归：点名导航、点航点、取消、切地图
  4. curl 下发 goto，`/api/v1/events` 看到 running → succeeded
  5. guide 限速：实际线速度应 ≤0.18。**超很多说明 Humble 的 MPPI 不认 `/speed_limit`**，改在 `ros_link.set_speed_limit` 里用 `ros2 param set /controller_server FollowPath.vx_max`
  6. 巡航：建路线 → patrol → wait → 插 guide → resume → cancel
  7. 急停：立即停车、任务 canceled、新任务返回 `ESTOPPED`、网页手动 cmd_vel 也不动；重启后端后仍急停；release 后起步平缓
  8. 看 `/localizer/score` 正常值和跟丢时的值，定 `min_score`

### 已知缺口

- ROS 服务 `/points/goto` 和 `/person/approach` 直接发导航，不经过任务层，任务层不知道它们发的目标（急停仍会让 bridge 停车）
- 剩余时间按「剩余距离 / 限速」粗估
- 后端重启时正在跑的任务直接中断

## 2026-10-23：云连通测试（进行中）

已定：**在自己的 ECS 上用 docker 自建 EMQX**（不用阿里云 IoT 平台）；目前只有一台机器人；云上**不做**实时视频和远程遥控。

ECS：阿里云华东1（杭州），实例 `i-bp126b3r9xltdbiti0d3`，Ubuntu 22.04，2 核 4G，40G ESSD，公网 IP **120.26.9.98**（非弹性 IP，释放重建会变），私网 172.23.98.134，100Mbps 峰值按流量计费，已装 docker 扩展。10-23 新建。**11-02 进展（能 ssh、EMQX 已起、下面第 1、2 步已做）见「11-02」一节**。

10-23 测试结果：
- 本机 → ECS：ping 通，0 丢包，延迟 31~121ms（平均 58）；端口只有 22 通，80/443/1883/8883/8083/18083 都不通（EMQX 没装 / 安全组没放行）
- 本机 ssh `root@120.26.9.98` 报 `Permission denied (publickey)`：ECS 上没有本机公钥
- 机器人 → ECS：没测成，当时机器人两个 IP（192.168.1.124 / 192.168.10.42）都连不上

下一步：
1. 控制台「远程连接」(Workbench) 登进去，把本机 `~/.ssh/id_ed25519.pub` 加进 `~/.ssh/authorized_keys`，确认用户名（root 还是 ecs-user）
2. ECS 上 docker 起 EMQX；安全组放行 TCP 1883（调试）/ 8883（正式，TLS），管理后台 18083 只放行自己的 IP
3. 机器人开机，ping、连 1883，然后机器人和 ECS 用 topic `robot/max-001/...` 互发一条消息；看机器人上有没有 `mosquitto_pub` / `paho-mqtt`
4. 再写云端的 spec（cloud_agent 只调本地 `/api/v1`，见 10-22 第一节「上云」）

还没定：MQTT 认证方式（用户名密码 / 每台证书）、TLS 证书来源、ECS 要不要换成弹性公网 IP 或绑域名、云端后端用什么写

## 2026-10-22：底盘控制闭环、速度估计、lio 去畸变、网页功能

> 本节改动已在 `745b9f1 等待模型ing` 提交，已 rsync 到机器人并编译、重启生效。

### 网络（先看这个）

- 机器人自带 Wi-Fi，已连路由器 `TP-LINK_BF09_5G`，**无线 IP 192.168.1.124**；有线 eth0 是 192.168.10.42
- 网页后端监听 0.0.0.0:8000，所以 Win 主机、平板连同一个 Wi-Fi 后直接开 `http://192.168.1.124:8000` 就行，**不用再拖网线**
- 拖着网线跑会被线拽住：10-22 实测同一指令速度忽快忽慢、后退测出正速度，都是线的问题
- 路由器 DHCP 最好给机器人绑定固定 IP；ssh/rsync 走无线时把 `rsync.sh` 和下面命令里的 IP 换成 192.168.1.124

### 改了什么

**底盘控制（`robot_bridge`）**
- `src/cmd_control.hpp`（新，纯函数，有单测）：
  - 前馈从直线改成实测 (u, 稳态速度) 查表：`cmd_wz_table_u/v`、`cmd_vx_table_u/v`。转向表是 10-14 阶跃实测点，前进表还是旧线性模型取的点，**待稳态实测替换**
  - 转向前馈分两种：原地转保留起步死区补偿；前进中（|vx|≥`cmd_moving_v_full`=0.1）不抬死区，小转向按比例输出，边走边转连续
  - 角速度 PI 闭环：陀螺 yaw_speed 反馈（扣 bias，轻 EMA），叠加在前馈上，`cmd_wz_closed_loop` 开关，陀螺 0.2s 无数据自动退回纯前馈
  - 线速度没有快反馈：用 `/lio_ekf_odom` 速度慢慢修正前馈增益 k，前进/后退各一个（底盘前后不对称：0.2m/s 指令前进 0.17、后退 0.23），k∈[0.8,1.3]；实测速度 < 指令×30% 视为失速（遥控接管/卡住），不调 k
  - 速度平滑改为 S 曲线（加速度 + 加加速度限制）：`cmd_vx_acc 0.4 / dec 0.6 / jerk 1.5`，`cmd_wz_acc 1.2 / dec 1.8 / jerk 5`
- 所有控制参数可 `ros2 param set /robot_bridge_node ...` 在线改
- 调参话题 `/robot/cmd_debug`（Float32MultiArray，50Hz，有订阅才发）：`[target_vx, cur_vx, meas_vx, u_vx, k_vx, target_wz, cur_wz, meas_wz, u_wz, i_wz]`

**速度估计（`lio_ekf_node`）**
- **之前 `/lio_ekf_odom` 的 twist 全是 0**，而 Nav2 controller 的 odom 就是它，MPPI 一直以为车是静止的
- 新增 `VelocityKf`（`lio_ekf.hpp`）：odom 系匀速 KF，只吃 lio 位置，dt 用扫描时间戳；输出车体系 twist.linear，twist.angular.z 用陀螺
- `q_vel_acc=0.05`：仿真里速度噪声 0.04m/s、阶跃滞后约 0.2s；稳态速度标准差约 0.1（bridge 用 0.15 做门限）
- lio 被拒帧（只转 yaw、平移没测）用 `pose.covariance[0]=1e6` 标记，速度估计跳过

**lio 高速跟踪（`lio_slam_node`）**
- 扫描去畸变 `Deskew`（`lio_math.hpp`）：雷达一圈 0.1s，1rad/s 时一帧首尾差 5.7°，4m 处错开 0.4m。按点的采集时刻用匀速模型补偿。合成测试（0.35m/s + 1rad/s）：去畸变前 ICP 误差 3cm/2.4°，去畸变后≈0
- **`deskew_reversed: true` 是按 sllidar 驱动反转数组推断的，没实测**。原地快转时墙反而更糊就改 false 对比
- 运动中（>0.05m/s）预测加匀速平移；静止不加（会把 ICP 噪声正反馈成漂移）；被拒帧速度每帧衰减 0.7
- 关键帧点集只算一次缓存

**Nav2（`nav2_params.yaml`）**
- 慢但顺：`vx_max 0.25`、`wz_max 0.8`，`ax_max/ax_min/az_max` 与 bridge 一致
- RotationShim `angular_dist_threshold` 0.6→1.0rad：只有大偏差才原地转，其余边走边转；原地转速 0.6
- MPPI 采样噪声 `vx_std 0.15 / wz_std 0.3`，加 `TwirlingCritic`（weight 10）抑制左右摆

**网页**
- 顶栏「速度」：目标/实际速度曲线（线速度、角速度两张图，蓝=目标、橙=实际），时间窗 10/30/60s、暂停、导出 CSV
- 相机和速度曲线改为地图与右侧面板之间的停靠栏，左边缘拖宽度
- 地图工具栏加 ⟲ / ⟳ 旋转 90°、点角度复位、Alt+滚轮 5° 细调；只改显示，发出的坐标仍是 map 系
- 控制页「导航」加点名搜索框：回车（同名或唯一匹配）或点列表项直接导航
- **标注/点位改存地图旁 `<地图名>.annot.json`**，地图目录拷走标注跟着走；旧 `~/max_robot/annotations/` 文件仍能读，下次保存写到新位置；地图目录不可写时退回旧目录

### 测试情况

- 本机单测：`robot_bridge/test_cmd_control` 8 个、`robot_nav` 的 `test_velocity_kf` / `test_lio_deskew` / `test_scan_matcher_2d` 共 10 个，全过
- 实车阶跃（脚本在机器人 `/tmp/motion_test.py`，重启会丢）：只有第一轮可信（之后网线缠上）：转向 0.3/0.6/1.0 开环 0.39/0.59/1.05，闭环 0.32/0.59/1.02
- **没实车验证的**：S 曲线平滑和边走边转的手感、去畸变方向、新 Nav2 参数、点名导航、标注存到地图旁
- 低速原地转（0.3rad/s）贴着死区，有黏滑，闭环追不满，可能要加大 `cmd_wz_ki` 或把原地转最低速度抬到能稳定转的值

### 已知问题

- controller_server 一直报 `Extrapolation Error ... map → base_footprint`（TF 比请求时刻晚约 57ms），lio TF 用的是扫描时间戳。`transform_tolerance` 0.5 兜住了，没影响控制，以后可以处理
- 遥控器优先级最高，没关时 MCU 不执行 PC 指令：表现为 bridge 日志里指令正常、实测速度 0

### 下一步：Win 主机 / 平板交互接口

> 10-23 已按这里的范围做成本地 `/api/v1`（见上面 10-23 第一节），API token 也做了。下面是当时定范围的记录；第 4 条人员定位结果的数据还没接。

已定：
- 传输：复用机器人 FastAPI 后端，加一组 `/api/v1` 接口。HTTP 请求/应答，WebSocket 推送状态和导航进度。网页、Win、平板共用
- 网络：机器人 Wi-Fi，Win 和平板连同一路由器
- 第一版功能：
  1. 点位查询 + 按名导航：列出/搜索点位；单点或多点依次导航；返回结果（到达/失败/取消）和进度（剩余距离、预计时间）
  2. 状态与控制：位姿、模式和地图、是否在导航、定位是否可靠（`/localizer/score`）；取消导航、急停
  3. 点位管理：新增/修改/删除，含"把当前位置存成点"
  4. 人员定位结果：先定格式（人的方位角、距离、置信度、时间戳），等 person_locator 第 3 步做完再接数据

还要定：
- 认证：网页现在是 cookie 登录；给 Win/平板建议加固定 API token（请求头带，配在 `config.yaml`），内网够用
- Win 端用什么语言、要不要写客户端示例（用户说先不写）
- 已有可复用的：`GET/POST/PATCH/DELETE /api/points`、`POST /api/points_goto`、`GET /api/status`、`POST /api/nav/cancel`；ROS 侧 `/points/{list,get,set,delete,goto}`。缺导航结果/进度回传（现在 points_goto 发出就返回）、急停、统一的错误码

### 再往后：上云（只是方案，没写代码）

需求：云端管理地图数据，下发 xy 目标点或控制指令。

**连接：机器人主动连云。** 机器人在路由器 NAT 后面，云连不进来。机器人上起一个常驻 `cloud_agent` 进程，开机主动连云并保持长连接。推荐 MQTT over TLS（每台机器人一套证书或密钥），可以用阿里云 IoT / 华为 IoTDA / AWS IoT，也可以自建 EMQX / Mosquitto：断线重连、QoS1 不丢、遗嘱消息报掉线，4G 弱网也能用。如果云端是自己写的后端，也可以改成机器人主动连 WebSocket，道理一样。

**指令和数据分开走：**

| 内容 | 通道 | 要点 |
|---|---|---|
| 目标点、按点名导航、取消、暂停 | MQTT 下行 | 带 `cmd_id`（去重）和有效期（过期不执行）；机器人先回 ack，导航结束再回结果 |
| 位姿、状态、导航进度、电量 | MQTT 上行 | 约 1Hz；不要把 `/scan`、`/tf` 推上云 |
| 地图（pgm / yaml / posegraph / annot.json） | HTTPS 对象存储，预签名 URL | 几 MB 不走 MQTT；MQTT 里只发"有新地图 + 版本 + 下载地址" |
| 遥控 | 尽量不走云 | 延迟 100~500ms 还会抖。必须做的话，保留 bridge 的 0.5s cmd_vel 超时停车 |

**坐标要和地图版本绑定（最容易踩的坑）。** xy 只在某一张地图里有意义，重新建图后原点和朝向都会变。
- 每张地图有 `map_id` + 版本（文件哈希）
- 下发 xy 必须带 `map_id@version`，和机器人当前地图对不上就拒绝并报错
- 优先按点名下发（"去 A 点"），由机器人本地查坐标。点位已经和地图存在一起（`<地图名>.annot.json`），正好配合

**安全判断留在本地，云只能"请求"：**
- 本地急停和遥控器优先级永远最高
- 定位不可靠（`/localizer/score` 低）时拒绝执行导航
- 云下发的速度上限只能比本地配置低
- 断网时，正在执行的任务按配置继续或原地停；恢复后补报结果

**和 Win / 平板共用一层。** `cloud_agent` 不直接操作 ROS，只调用本地 `/api/v1`。网页、Win、平板、云四个入口用同一套指令和状态逻辑。所以顺序是：**先做本地 `/api/v1`，云只是多一个 MQTT↔HTTP 转发器**。

开发阶段要从外网调试，可以先用 Tailscale / ZeroTier 组网直接访问网页和 ssh，只用于调试，不要当正式方案。

10-23 已确认：在自己的 ECS 上自建 EMQX；目前只有一台机器人；云上不做实时视频和远程遥控。进展见 10-23 第二节。

## 2026-10-22：BPU 模型 v2 + 人员跟踪 / 走到人面前

> 核心代码（detector/geometry/tracker/person_tracker_node、ApproachPerson.action）在 `ce97711 人脸识别`；之后加的网页调试、`/person/state`、approach_client、单测、相机外参在 `615cdad`。都已 rsync 到机器人，`robot_interfaces`、`person_locator` 已编译。模型细节见 `ros_ws/src/person_locator/MODEL_HANDOFF.md`

### 模型（调试版）

- 用网页连拍的 122 张照片重新校准，出了 v2：`~/rdk_x5_mapper/yolo26/model_output/`，第一版（棋盘图校准）留在 `model_output_v1_chessboard/`
- 板上对比浮点 ONNX（122 张，score≥0.35）：

  | | 召回 | 多检 | 框中心水平偏差 均值/P95 |
  |---|---|---|---|
  | v1 棋盘图 | 95/97 | 132 | 2.4 / 6.1px |
  | v2 真实照片 | 92/97 | 1 | 3.4 / 8.6px |

  v2 漏的都是原模型就只有 0.4~0.55 分的糊图、画面边缘的人。**这一版只用来调通流程，正式版要在实际工作环境拍照重新校准**（照片只有一个人、一种光照）
- 已装到机器人：`~/max_robot/models/yolo26s_seg_bpu.bin` + `yolo26s_seg_bpu_outputs.json`（v1/v2 对比用的副本在 `models/v1`、`models/v2`）
- 速度（`hrt_model_exec perf` profile）：整模型 117ms，其中 BPU 只有 24ms；两个注意力层的 Softmax 在 CPU 上算（15+15ms），前后量化/反量化约 43ms，子图间搬数据约 13ms
- v3：`~/rdk_x5_mapper/yolo26/config_v3.yaml` 用 `node_info` 把两个 Softmax 放到 BPU（int16），输出到 `model_output_v3/`。`node_info` 放在 `calibration_parameters` 下报 `Wrong key`，已挪到 `model_parameters` 下，**还没跑**。命令：
  ```bash
  sudo docker run --rm -v ~/rdk_x5_mapper:/workspace openexplorer/ai_toolchain_ubuntu_20_x5_cpu:v1.2.8-py310 bash -c \
    'cd /workspace/yolo26 && hb_mapper makertbin --model-type onnx --config config_v3.yaml > /dev/null 2>&1; grep -iE "Wrong key|SchemaError|Softmax" hb_mapper_makertbin.log | tail -4; tail -1 hb_mapper_makertbin.log' \
    && sudo chown -R $USER:$USER ~/rdk_x5_mapper/yolo26
  ```
  还报错就去容器里 horizon_nn 源码 grep `node_info` 看 schema 写法
- 原来的 `rdk_x5_mapper` 容器已经没了，现在都用 `docker run --rm` 临时起（镜像还在）

### 人员跟踪节点 `person_tracker`

`ros2 run person_locator person_tracker --ros-args --params-file .../config/person_tracker.yaml`，网页后端进程名 `person`（不在 autostart，状态页手动启动）。要 camera、base、导航都在跑（跟踪系是 `map`）

- 定位：检测框左右边缘去畸变 → 方位扇形（框宽 ×0.6）→ 激光扇形内距离取 20% 分位 → 所在激光簇的质心往后推 0.12m（激光只打到前表面）→ 人在 map 下的位置
- 跟踪（`tracker.py`）：匀速卡尔曼。轨迹只由相机检测创建；之后激光簇（宽 0.1~1.0m）也能更新，所以人走远检测不到时还能跟。丢失条件：2s 没任何更新；或者人在相机视野内 5m 以内，相机却 3s 没看到（防止轨迹漂到柱子上）
- 锁定：开始时锁离机器人最近的人，中途有更近的人也不换；目标丢了再锁当前最近的
- 相机外参：相机在雷达正上方 0.72m，`base_link→camera_link` 改为 `0.25 0 0.62`（robot/rviz launch）。**相机和雷达的相对 yaw 默认 0，没标定过**
- 检测只取 person 通道、不算 mask（`detector.py`），1280x720 的 jpeg 按 1/2 直接解码成 640x360，省掉缩放。板上和批量测试结果一致（21 张框数全对，偏差中位 6.6px）
- 实测板子负载很高（load 16，导航全开），检测约 180ms/帧、4Hz

### 走到人面前 `/person/approach`

- action `robot_interfaces/action/ApproachPerson`：goal `distance`（默认 3m）、`timeout`、`search_timeout`（默认 5s 内要看到人）；feedback `state`（searching / approaching / arrived / lost）、目标 id、人的位置和距离
- 目标点在「机器人→人」连线上离人 distance 处，车头朝人；已经在 distance 以内就原地转向人，不后退
- 参数 `face_front`（运行中可改，每次开始时读）：
  - `false`：导航中人移动超过 0.5m 就更新目标点
  - `true`：锁定后用前 3 次相机观测平均出人的位置并**记住**，直到这次导航结束都按记住的位置走。人的朝向现在假设为面朝机器人（只有人体框，没有人脸/朝向）；以后换人脸或 pose 模型只改 `_facing()`
- 调用方式：
  - 命令行：`ros2 run person_locator approach_person --distance 3`
  - Python：`from person_locator.approach_client import approach_person; ok, msg = approach_person(node, 3.0)`（node 要在 executor 里 spin）
  - ROS：`ros2 action send_goal /person/approach robot_interfaces/action/ApproachPerson "{distance: 3.0}" --feedback`
  - 网页调试用服务：`/person/approach_start`、`/person/approach_cancel`（std_srvs/Trigger，按当前参数）
- 中途目标丢了会继续开往最后的目标点，结果里注明

### 网页调试

- 控制页「人员跟随」：face_front 开关、停在离人多远、开始/取消、状态、记住的位置、检测频率/耗时/测到距离的框数、轨迹列表
- 地图图层「人员跟踪」：橙圈=轨迹、绿圈=锁定的目标、**红点=记住的位置**（导航结束后变淡保留，方便对比）、粉箭头=导航目标
- 数据来源 `/person/state`（std_msgs/String JSON，5Hz）；参数通过 `/person_tracker/set_parameters` 改。RViz 可看 `/person/markers`

### 实测步骤（还没做过）

1. 网页状态页启动 `person`，控制页「人员跟随」显示「在线」
2. 人站在机器人前 2~4m：轨迹列表应出现一个人，「测到距离」不为 0，地图上橙圈和激光点里的人重合
3. 「测到距离」一直是 0：多半是方位不对，激光扇形没扫到人。先查相机内参（fx=2770 对应只有 26° 视场，不像真的）和相机相对雷达的 yaw
4. 橙圈和激光里的人左右错开：调 `robot.launch.py` 里相机的 yaw
5. 点「开始」，看能不能停在人前 3m、车头朝人；再分别试 face_front 开/关、人走动、人走出画面

### 测试

- 纯逻辑单测 23 个（几何、跟踪、解码），全过：`cd ros_ws/src/person_locator && PYTHONPATH=. /usr/bin/python3 -m pytest test/`（用系统 python，不要用 conda 的）
- 本机和机器人都编译通过，节点在机器人上跑了几分钟没出错（期间修了 Marker 字段类型导致的崩溃）

## 2026-10-21：网页相机窗口 + 真机在线标定

目标：做相机真机标定（人员定位第 1 步）。机器人上没有显示器，所以把标定流程搬进网页，在相机浮窗里操作。

### 已完成

- 相机设备按 by-id 固定：`/dev/v4l/by-id/usb-AX_USB2.0_AX_USB2.0-video-index0`（index1 是元数据节点，打不开图像）。实测 MJPG 1280x720 约 26fps。串口原本就是 by-id，没改
- `person_locator/camera_node.py`：MJPG 原始码流直接转发，不解码
  - `/camera/image_raw/compressed`：全分辨率
  - `/camera/preview/compressed`：1/2 分辨率、10Hz，有订阅者才编码，给网页用
  - `/camera/camera_info`：`~/max_robot/calib/camera_info.yaml` 存在才发，文件变了自动重载
  - 读帧失败约 1s 会自动重开相机
- `person_locator/calib_node.py`：在线标定，复用 `calibrate.py` 的算法
  - `/calib/preview/compressed`：叠加角点和已覆盖区域
  - `/calib/status`：JSON，2Hz
  - 服务 `/calib/{capture,calibrate,save,reset}`（Trigger）和 `/calib/auto`（SetBool）
  - 标定在后台线程跑；保存时先写 tmp 再 rename，旧文件留 `.bak`，原图存到 `~/max_robot/calib/images/`
- `person_locator/config/camera.yaml`：两个节点的参数，棋盘 8x11 内角点、25mm
- `calibrate.py`：`check_pose_diversity` 改为返回 `(ok, msgs)`，命令行用法不变
- web 后端
  - `config.yaml` 新增进程 `camera`、`calib`，`camera` 加入 autostart
  - 自检里加了相机设备
  - `stack.py` 用 `STANDALONE` 统一管理可单独启动和重启的进程
- web 前端
  - 新增 `components/CameraWindow.vue`：可拖动、可缩放的浮窗，有「预览 / 标定」两种模式，标定模式下有采集、自动、标定、保存、清空按钮，结果显示 RMS、fx/fy/cx/cy、D、视场和警告
  - 顶栏加「相机」按钮；`lib/ros.js` 加 `callService`；状态页能重启 camera/calib
  - 已 `npm run build`
- 已 rsync 到机器人，`make_remote.sh --packages-select person_locator robot_interfaces` 编译通过
- 后端已在机器人上用 `setsid nohup bash ros_ws/src/web/start.sh > /tmp/max_ui.log` 起来，uvicorn 和 camera_node 进程都在

### 未验证 / 待做

1. ~~网页相机预览、标定、保存~~：用户已在实机上标完；结果已拷回 `person_locator/config/camera_info.yaml`，**但 fx=2770、RMS 1.07 可疑**，详见 `ros_ws/src/person_locator/MODEL_HANDOFF.md` 第四节
2. 之后新增：网页相机「拍照 / 连拍 / 下载 zip」，存到 `~/max_robot/captures/`（camera_node `/camera/snapshot` + 后端 `routers/captures.py`），实机测过
3. **模型部分（YOLO26-seg 转 X5 BPU）单独写在 `ros_ws/src/person_locator/MODEL_HANDOFF.md`**，接手模型先看那份。~~第一版用棋盘图校准~~：10-22 已用真实照片出了 v2 并上板，见上面 10-22 第二节
5. calib_node 的 CPU 占用没测过（每帧都要全尺寸解码加找角点）。卡的话降低处理帧率，或者只在 1/2 图上检测
6. ~~相机外参是假值~~：10-22 按实测改为雷达正上方 0.72m（`0.25 0 0.62`）；**相对 yaw 还没标**
7. ~~本轮和上一轮的改动都还没 git commit~~：已在 `30915ed camera` 提交
8. ~~人员定位第 2、3 步~~：10-22 完成第一版（YOLO26s-seg 人体检测 + 激光取距离 + 跟踪 + 走到人面前），见上面

### 远程操作的坑

- 本机 ssh/scp 会加载 miniconda 的 OpenSSL 报 version mismatch，要用 `env -u LD_LIBRARY_PATH PATH=/usr/bin:/bin /usr/bin/ssh sunrise@192.168.10.42 ...`（rsync.sh 里已经这样处理了）
- ssh 里后台起服务要 `setsid nohup ... < /dev/null &`，否则 ssh 会一直挂着不退出

## 接手后第一件事

10-23 之前的代码都已提交（`git status` 里 `ros_ws/src/3rdparty/` 下的 libpointmatcher、pangolin、spdlog 未跟踪，不是项目改动，别加进去）。10-25 新增的 `ros_ws/src/led_display/` 和本文件的改动**还没提交**；仓库根的 `Weixin Image_*.png` 是需求截图，也没跟踪。要做的是把 10-23 的代码同步上机器人：

```bash
# 本机（rsync.sh 里是有线 IP 192.168.10.42，走 Wi-Fi 时改成 192.168.1.124）
cd /home/lsy/cs_project/robot && bash rsync.sh
# 机器人：cd ~/max_robot/ros_ws && bash make_remote.sh --packages-select robot_bridge
# 机器人上重启后端：pgrep -f "uvicorn main:app" 拿 PID 再 kill（不要 pkill -f），然后
#   setsid nohup bash ~/max_robot/ros_ws/src/web/start.sh > /tmp/max_ui.log 2>&1 < /dev/null &
```

然后按 10-23 第一节「上机验证」逐项测。10-23 晚机器人两个 IP 都连不上，开机后先确认 IP（`ip -br addr`），Wi-Fi 的 IP 可能因 DHCP 变了。

登录：用户名 `max_robot`，密码默认也是 `max_robot`（`web/backend/config.yaml` 的 `auth.password`，部署前要改）。

## 实机待验证清单（10-15 那批）

1. ~~建图保存~~、~~点位~~、~~rosbridge 只听本机~~、~~自动初始位姿~~：后来实际用过，没再报问题
2. **导航摇摆**：参数 10-22 又改过（RotationShim 阈值 1.0rad、TwirlingCritic），见 10-22 第一节
3. **性能**：`/map`、`/scan` 走后端 WebSocket 代理在 ARM 上卡不卡，没专门测过

## 10-15 那两轮改了什么（存档）

### 建图保存失败
`web/backend/routers/stack.py`：原来判断 `data=0`，SaveMap 实际返回 `result=0`，导致成功也报失败，posegraph 也没存。已改为 `result=0`，超时 20s → 45s，serialize_map 失败只写日志。

### 导航时"左转一下右转一下"
原因：大角度转向时 MPPI 采样少（600 条、单次迭代），叠加 bridge 转向死区（小角速度被抬到约 0.45rad/s）和 0.1~0.35s 指令滞后，wz 正负来回跳。
改法：`robot_nav/config/nav2_params.yaml` 中 `FollowPath` 改为 `RotationShimController`，`primary_controller` 为 MPPI，偏差超过 0.6rad 先以 0.8rad/s 原地转正。MPPI 参数未动。

### 绘图标注与点位
- 存储：`~/max_robot/annotations/<地图名>_<hash>.json`，每张地图一个文件，含 `shapes` 和 `points`。`web/backend/annot_store.py` 负责读写（fcntl 文件锁，网页和 ROS 节点共用）
- 形状：直线、箭头、折线、多边形、矩形、圆、手绘、文字；只做标注，**不影响导航**
- 前端：`lib/annot.js`（状态、自动保存、撤销）、`lib/draw.js`（渲染/命中测试）、`components/AnnotPanel.vue`（标注页）、`MapView.vue`（绘图/标点/选择/擦除工具）
- REST：`GET/POST /api/points`、`GET/PATCH/DELETE /api/points/{名字或id}`、`POST /api/points_goto {"names": [...]}`、`GET /api/annotations`、`PUT /api/annotations/shapes`
- ROS：新包 `ros_ws/src/robot_interfaces`（`NamedPoint.msg` + 5 个 srv），节点 `web/ros_nodes/points_server.py`，服务 `/points/{list,get,set,delete,goto}`。`map` 留空 = 当前导航地图。由后端 `autostart` 里的 `points` 进程拉起
- 详细用法见 `ros_ws/src/web/README.md`

## Web UI 结构速览

```
web/
  start.sh                 一键启动（只起后端，其余由后端按 config.yaml autostart 拉起）
  max_nav_robot.service    systemd 模板
  backend/
    config.yaml            端口、登录、地图目录、进程命令、autostart
    main.py                FastAPI 入口 + 登录中间件
    auth.py                HMAC cookie 登录（密钥每次启动随机）
    process_mgr.py         进程组管理、日志缓冲、一次性 ros2 命令
    maps.py / state.py     地图搜索、默认地图/初始位姿持久化
    annot_store.py         标注与点位存储
    routers/               stack(模式/地图/导航) annotations commands diag rosproxy(/ros 代理)
    static/                前端构建产物（npm run build 输出）
  frontend/src/            Vue 3 源码（lib/person.js + components/PersonPanel.vue：人员跟随调试）
  ros_nodes/points_server.py
```

改前端后：`cd ros_ws/src/web/frontend && npm install && npm run build`，再 rsync。

## 已知坑

- **本机 colcon 会被 miniconda 的 Python 3.14 劫持**，生成的 ROS 接口 import 报 `rosidl_typesupport_c` 错。编译接口包要用干净环境：
  `env -i HOME=$HOME PATH=/usr/bin:/bin bash -c 'source /opt/ros/humble/setup.bash && colcon build --packages-select robot_interfaces'`
- ssh 里 `pkill -f xxx` 会把 ssh 命令自己杀掉，用 PID 或脚本文件
- `timeout ros2 launch` 超时后子节点会变孤儿继续占串口（雷达报 `SL_RESULT_OPERATION_TIMEOUT`）。网页后端按进程组停止，不会有这个问题
- 串口用 by-id 路径，ttyUSB0/1 上电会对调
- 雷达 x 轴朝车体左侧，`base_link→laser` yaw=+90°；MCU `Wz>0` 是顺时针，bridge `cmd_wz_sign=-1`
- 安全：走明文 HTTP，只适合内网，不要把 8000 映射到公网；密码记得改。`/person/approach_start` 也走这个代理，能让机器人动，同样只能内网用
- 本机跑 Python 单测用 `/usr/bin/python3`：conda 环境里 cv2 和 numpy 2 不兼容
- 机器人上 `pkill -f person_tracker` 会把 ssh 自己杀掉，用 `pgrep -f lib/person_locator/person_tracker` 拿 PID 再 kill

### 2026-11-19 真机 3D 重定位与导航安全链路

当前真机主链路是：**初始 LOST → Zhao-LIO 3D ScanContext 找候选 → 3D 点到面配准验证 → 放行 Nav2 goal → 低速移动**。真机不使用 `map_localizer_node`、`relocalize_node.py`、AMCL 或 2D scan-to-map 做定位。

已落地：

- `zhao_lio_backend` 在 localization 模式加载 `keyframes.txt`、`clouds.bin`、`map.pcd`，用重力对齐的 3D ScanContext 进行全局候选检索。
- 候选不是最终位姿；每个候选都会进入三维鲁棒点到面配准，检查 6DoF 可观性、内点比例、RMSE 和候选歧义，失败保持 `LOST`。
- `zhao_lio_ros2` 仅在后端状态可信时发布 `map → lio_odom`、3D backend pose 和 path；`INITIALIZING`、`LOST`、`SUSPECT` 不广播占位 TF。
- `localization_gate_node.py` 订阅 `/zhao_lio/backend/state`，只在 `NORMAL`/`OBS_DEGRADED` 时启动或恢复 Nav2，并把定位丢失、状态超时、速度命令超时统一变成零速度。
- `nav2.launch.py` 的 `backend3d` 模式只把二维 `map_server` 地图用于 Nav2 规划代价地图；它不参与初始位姿、ScanContext 检索或 3D 配准。
- `real_navigation.launch.py` 已固定使用 `backend3d`，不会启动 2D localizer；旧 2D 节点仅保留给历史回放对照。

外部算法目录的使用边界：

- `/home/lsy/cs_project/open_source/scancontext` 用作 ScanContext 算法参考；当前工程内已有不依赖外部运行时的 C++ 实现，避免把上游 CC BY-NC-SA 源码直接混入 GPL 工程。
- `/home/lsy/cs_project/open_source/TEASER-plusplus` 暂未接入真机主链路。TEASER++ 需要可靠的点对应关系，不能把两个无对应关系的点云直接当 ICP 使用；当前由 ScanContext 提供候选、Zhao-LIO 3D 点到面配准完成验证，先保证能编译和实时运行。

真机启动前必须确认急停、遥控器接管和底盘周围无障碍，并替换真实外参、驱动配置和 3D 地图包：

```bash
source /opt/ros/humble/setup.bash
source ros_ws/install/setup.bash
export ROS_DOMAIN_ID=186
export ROS_LOCALHOST_ONLY=1

ros2 launch robot_nav real_navigation.launch.py \
  map:=/home/lsy/cs_project/robot/ros_ws/src/planning/robot_nav/maps/map_20261012_112835.yaml \
  calibration_file:=/path/to/valid_extrinsics.yaml \
  driver_config:=/path/to/mid70.json \
  backend_map_path:=/path/to/zhao_lio_map_package \
  launch_rviz:=true
```

`backend_map_path` 必须是包含以下文件的目录：

```text
keyframes.txt
clouds.bin
map.pcd
```

验证顺序：

1. 启动后检查 `/zhao_lio/backend/state` 先为 `INITIALIZING` 或 `LOST`，`/localization_gate/status` 的 `nav_ready` 为 `false`，确认 `/cmd_vel` 为零。
2. 不需要在 RViz 点 `2D Pose Estimate`。机器人采集到首个完整 3D 关键帧后，后端自动执行 ScanContext 候选和三维配准。
3. 只有 `/zhao_lio/backend/state` 变为 `NORMAL trusted` 或 `OBS_DEGRADED trusted` 且闸门 `nav_ready=true` 后，Nav2 才允许接受 goal。
4. 第一轮只发 0.5~1m 的近距离 goal，确认底盘低速、急停、取消 goal 和定位丢失停车，再扩大测试范围。
5. 定位丢失时应看到状态回到 `LOST untrusted`、闸门输出零速、Nav2 被暂停；恢复后使用 `RESUME`，不重复 configure。

回放验证也使用同一套 3D backend localization，不能同时启动旧的 AMCL、2D localizer、TopoPlanner 或另一套底盘速度链路。二维地图可以继续存在，但只作为 Nav2 的规划输入。

本机验证：`robot_bringup`、`zhao_lio_backend`、`zhao_lio_ros2`、`robot_nav` 在独立临时构建空间定向构建通过；后端 2 个测试和 `robot_nav` 6 个测试共 8 个测试全部通过。原工作区因历史分层迁移残留旧 CMake cache，未覆盖原有 build 目录。

## 遗留 / 以后可做

- 雷达点云稀少时 ICP 退化、里程计漂移（老问题，未处理）
- 形状目前纯标注；以后要"禁行区"可以把多边形写进 costmap（keepout filter）
- 网页没有 HTTPS；机器人后端重启需重新登录
