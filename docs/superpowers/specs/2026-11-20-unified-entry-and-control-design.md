# 笔记本+板载测试与手机启动统一架构设计规范（2026-11-20）

## 1. 背景与目标

当前仓库 `mid70` 分支同时存在两套真机运行链路：

1. **笔记本 + 板载拆分入口**（`mid70_hardware.launch.py` + `relocalization.launch.py`）：使用 NavFn 全局规划（`compute_path_to_goal.py`）+ 自定义局部控制器（`robot_control/local_path_controller.py`：`/scan` 滚动栅格 + 局部 A* + 三阶 Catmull-Rom + 开环速度参考），静态 TF 树为 `imu_link → base_link → base_footprint`。
2. **手机任务分拣网关入口**（`mobile_gateway.launch.py` → `mapping_session.launch.py` / `nav_session.launch.py`）：导航走 Nav2 `NavigateToPose`（`bt_navigator` + `controller_server`），未接入 `robot_control`；且 `mobile_gateway.launch.py` 内置了反向静态 TF（`base_footprint → base_link → imu_link`），与 `zhao_lio` 发布的 `lio_odom → imu_link` 冲突导致 `imu_link` 双父节点断链。

### 核心设计目标
- **底层 100% 同源，顶层仅替换入口**：将硬件底座、在线建图会话、3D 重定位与 `robot_control` 导航控制会话收敛为唯一一套标准运行层。前期通过「笔记本（SSH + RViz2）+ RDK X5 板载」完成建图、重定位、局部避障与控制调参；验收通过后，仅将顶层启动命令替换为 `mobile_gateway.launch.py`，底层节点、TF 树、参数与控制行为零改动。
- **导航控制统一为 `robot_control`**：弃用真机导航中的 Nav2 `controller_server` / `bt_navigator` / `behavior_server` / `smoother_server` / `waypoint_follower` 5 个重型 C++ 节点，仅保留 `map_server` 与 `planner_server`（NavFn 全局规划），显著降低 RDK X5 CPU/内存与 FastDDS 共享内存负担。
- **消除控制器与手机摇杆抢占**：修复 `local_path_controller.py` 空闲时 20 Hz 持续发零速覆盖 `NAV_READY` / `PATROL_PAUSED` 手机摇杆指令的问题，并补齐取消与到点/失败状态回报。
- **手机端基于 `home` 点辅助 3D 重定位**：手机端切换导航加载地图时，若地图存在 `home` 点，自动向 `/initialpose` 注入一次 `home` 初值辅助 `zhao_lio` 首帧 3D 点到面配准（仍须通过后端配准校验与 `localization_gate` 安全闸门才放行运动）。

---

## 2. 三层同源运行架构

整个板端运行栈严格划分为**三层**，层间职责正交、无重复硬件句柄与无重复静态 TF：

```text
[第 3 层：顶层触发入口（唯一替换点）]
  ├─ 模式 A（笔记本 + 板载测试期）：
  │    • 板载终端 1 常驻：mid70_hardware.launch.py
  │    • 板载终端 2 按需拉起：mapping_session.launch.py 或 relocalization.launch.py
  │    • 笔记本端：RViz2（Domain 186）观察状态、发 /initialpose 与 /goal_pose；CLI 调 save_map_cli 存图
  │
  └─ 模式 B（最终手机启动期）：
       • 板载唯一自启动：mobile_gateway.launch.py
         ├─ Include 第 1 层 mid70_hardware.launch.py
         └─ 常驻 mobile_gateway (:8765 WS + HTTP OTA)，由 ProcessSupervisor 按命令码互斥启停第 2 层
       • 笔记本仍可随时接入 Domain 186 打开 RViz2 旁路监控或手动覆盖 /initialpose
        │
        ▼
[第 2 层：互斥业务会话层（绝不打开雷达/串口，不重复发常驻静态 TF 与 /scan）]
  ├─ 建图会话：ros_ws/src/remote/robot_remote/launch/mapping_session.launch.py
  │    ├─ robot_bringup/processing.launch.py (backend_mode:=mapping, publish_tf:=true)
  │    └─ map_3d_to_2d/mapper (/zhao_lio/map → /map2d)
  │
  └─ 导航会话：ros_ws/src/planning/robot_nav/launch/relocalization.launch.py
       （robot_remote/launch/nav_session.launch.py 直接 Include 委托给本文件）
       ├─ robot_bringup/processing.launch.py (backend_mode:=localization, publish_tf:=true)
       ├─ robot_nav/nav2.launch.py (safety_gate:=true, planner_only:=true)
       │    └─ map_server + planner_server + localization_gate
       ├─ robot_nav/compute_path_to_goal.py (/goal_pose → ComputePathToPose → /planning/global_path)
       └─ robot_control/local_path_controller.py (/planning/global_path + /scan → /localization_gate/input_cmd_vel)
        │
        ▼
[第 1 层：常驻硬件与基础支撑底座]
  └─ ros_ws/src/bringup/robot_bringup/launch/mid70_hardware.launch.py
       ├─ livox_ros2_driver_node (/sensors/raw/lidar) + robot_input (/input/lidar, /input/imu)
       ├─ robot_bridge_node (cmd_wz_closed_loop:=false, cmd_vx_adapt:=false, 订阅 /cmd_vel)
       ├─ 唯一静态 TF 树：
       │    • imu_link → base_link (0, 0, 0, RPY=0)
       │    • base_link → base_footprint (0, 0, -0.9, RPY=0)
       │    • imu_link → mid70_link (由 calibration_file 读取并做合法性校验)
       └─ pointcloud_to_laserscan_direct.py (/input/lidar → /scan)
```

### TF 树单根不变量
- 建图与重定位期间，`zhao_lio` 发布 `map → lio_odom → imu_link`；第 1 层常驻发布 `imu_link → base_link → base_footprint` 与 `imu_link → mid70_link`。
- 全树单根为 `map`（未启 SLAM 时局部树单根为 `imu_link`），不存在任何双父节点或环路。

---

## 3. 模块改动与接口契约

### 3.1 第 1 层与第 2 层 Launch 收敛

1. **`ros_ws/src/bringup/robot_bringup/launch/mid70_hardware.launch.py`**：
   - 新增参数 `calibration_file`（默认 `~/max_robot/config/extrinsics_valid.yaml`）和 `enable_scan_projection`（默认 `'true'`）。
   - 复用 `processing.launch.py` 相同的外参校验逻辑（校验 `valid: true`、`parent_frame == 'imu_link'`、`child_frame == 'mid70_link'`、四元数归一化；同时支持环境变量 `ALLOW_CANDIDATE_EXTRINSICS=1` 仅用于静态日志测试），统一拉起 `imu_link → base_link`、`base_link → base_footprint`、`imu_link → mid70_link` 三个 `static_transform_publisher` 以及 `pointcloud_to_laserscan_direct.py`。
2. **`ros_ws/src/remote/robot_remote/launch/mobile_gateway.launch.py`**：
   - 删除内部硬编码的反向 `base_footprint_to_base_link`、`base_link_to_imu_link`、`imu_link_to_mid70_link` 及 `mid70_scan_projection` 节点。
   - 直接 `IncludeLaunchDescription(mid70_hardware.launch.py)` 透传 `driver_config`、`calibration_file`，并拉起 `mobile_gateway` 节点。
3. **`ros_ws/src/planning/robot_nav/launch/nav2.launch.py`**：
   - 新增 Launch 参数 `planner_only`（默认 `'false'` 保持旧仿真兼容；真机 `relocalization.launch.py` 显式传 `'true'`）。
   - 当 `planner_only == 'true'` 时：仅启动 `map_server`（由 `lifecycle_manager_map` 自启动）、`planner_server`（由 `lifecycle_manager_navigation` 托管 `node_names: ['planner_server']`，`safety_gate == 'true'` 时 `autostart: False`）和 `localization_gate`；不启动 `controller_server`、`smoother_server`、`behavior_server`、`bt_navigator`、`waypoint_follower`。
4. **`ros_ws/src/planning/robot_nav/launch/relocalization.launch.py` 与 `ros_ws/src/remote/robot_remote/launch/nav_session.launch.py`**：
   - `relocalization.launch.py` 新增参数 `include_base_support`（默认 `'false'`，因第 1 层 `mid70_hardware.launch.py` 已常驻提供静态 TF 与 `/scan`；单独离线排障时可显式传 `'true'`），内部向 `nav2.launch.py` 传 `planner_only:='true'`，并始终启动 `compute_path_to_goal.py` 与 `local_path_controller.py`（默认 `enable_custom_control:='true'`）。
   - `nav_session.launch.py` 精简为薄封装：直接 `IncludeLaunchDescription(relocalization.launch.py)`，透传 `map`、`backend_map_path`、`calibration_file`、`processing_config`、`backend_config`，设置 `include_base_support:='false'`、`launch_rviz:='false'`、`enable_custom_control:='true'`。

---

### 3.2 `robot_control` 目标、取消与状态闭环契约

RViz 手动测试与手机网关任务分拣共用以下纯标准 ROS 2 话题契约（无需新增自定义 `.msg`/`.action` 编译依赖）：

| 话题名 | 消息类型 | 发布方 → 订阅方 | 用途说明 |
|---|---|---|---|
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | RViz2 / `RosAdapter` → `compute_path_to_goal` | 唯一导航目标输入（`frame_id: "map"`） |
| `/planning/cancel` | `std_msgs/msg/Empty` | CLI / `RosAdapter` → `compute_path_to_goal`, `local_path_controller` | 取消当前目标，清空全局路径并平滑刹停 |
| `/planning/global_path` | `nav_msgs/msg/Path` | `compute_path_to_goal` → `local_path_controller` | NavFn 全局路径；空 `poses=[]` 表示清空/取消当前跟踪路径 |
| `/planning/goal_status` | `std_msgs/msg/String` | `compute_path_to_goal`, `local_path_controller` → `RosAdapter` / CLI | JSON 格式的目标生命周期状态回报 |

#### `/planning/goal_status` JSON 结构
```json
{
  "state": "planning | tracking | arrived | plan_failed | blocked_timeout | canceled",
  "goal_x": 1.25,
  "goal_y": -0.40,
  "reason": "optional detail"
}
```

#### 节点行为细则

1. **`compute_path_to_goal.py`**：
   - **新目标抢占（修掉丢单问题）**：维护递增序号 `_req_seq`。收到新 `/goal_pose` 时立即递增 `_req_seq`（若上一条 `ComputePathToPose` 仍在途，异步取消旧 goal handle 并忽略其后续回调），发布 `state="planning"` 后立即发起新规划请求。
   - **规划失败即清路径**：若 `map → base_footprint` TF 查询失败、`compute_path_to_pose` 服务未就绪/拒绝或返回空路径，立即发布空 `Path(poses=[])` 到 `/planning/global_path`（防止 `local_path_controller` 继续跟踪上一目标的残余路径），并发布 `state="plan_failed"` 及具体 `reason`。
   - **响应 `/planning/cancel`**：递增 `_req_seq` 作废在途请求，发布空 `Path(poses=[])` 与 `state="canceled"`。

2. **`local_path_controller.py`**：
   - **运行态与空闲静默（修掉与手机摇杆抢占问题）**：
     - 引入明确状态 `_active_goal: Point | None` 与 `_needs_stop_flush: bool`。
     - 收到非空 `/planning/global_path` 时：记录 `_active_goal = Point(poses[-1].x, poses[-1].y)`，重置局部阻塞计时器 `_blocked_since = None`，发布一次 `state="tracking"`。
     - 收到空 `/planning/global_path` 或 `/planning/cancel` 时：清空 `self.global_path` 与 `_active_goal`；若当前已处于零速则保持静默，若仍有速度则置 `_needs_stop_flush = True` 按 `max_deceleration` 减速至 `(0.0, 0.0)`，发出**最后一帧 `Twist(0, 0)`** 后清除 `_needs_stop_flush` 进入完全静默（不再以 `20 Hz` 刷零速）。
   - **到点判定**：
     - 当 `_active_goal` 非空且机器人到全局终点距离 `distance_to_goal < goal_tolerance`（默认 `0.25 m`）时，目标速度置零并减速；当线速度与角速度均收敛至 `< 1e-3` 时，发出最后一帧 `Twist(0, 0)`、发布空的 `/planning/local_path`、向 `/planning/goal_status` 发送一次 `state="arrived"`，随后清空 `self.global_path` 与 `_active_goal` 进入空闲静默。
   - **局部阻塞超时退出**：
     - 新增参数 `blocked_timeout`（默认 `8.0` 秒，写入 `control.yaml`）。
     - 在 `_active_goal` 跟踪期间，若局部 A* 无解（`not local_points`）：周期输出减速/零速指令保护底盘；首次无解记录 `_blocked_since = now`，一旦持续无解超过 `blocked_timeout`，发出最后一帧 `Twist(0, 0)`、发布 `state="blocked_timeout"`（`reason="local path blocked"`），并清空 `self.global_path` 与 `_active_goal` 进入静默；若中途局部 A* 恢复有解则重置 `_blocked_since = None`。
   - **`/scan` 断流保护**：
     - 当 `_active_goal` 非空且 `/scan` 超时（`> scan_timeout`，默认 `0.5 s`）时，持续输出减速至零速；当 `_active_goal` 为空的空闲态时保持静默（底线安全由 `localization_gate` 的 `0.5 s` `cmd_timeout` 零速输出保障）。

---

### 3.3 `RosAdapter` 对接 `robot_control` 与 `home` 点自动重定位

1. **目标下发与状态匹配（`ros_ws/src/remote/robot_remote/robot_remote/ros_adapter.py`）**：
   - 移除 `NavigateToPose` `ActionClient`，改为：
     - 发布 `/goal_pose`（`PoseStamped`）
     - 发布 `/planning/cancel`（`Empty`）
     - 订阅 `/planning/goal_status`（`String`）
   - `send_goal(x, y, yaw, on_done)`：
     - 先判断 `self.is_nav_ready()`，未就绪直接回调 `on_done(False, '定位闸门未就绪')`。
     - 记录当前活动目标 `(seq, x, y, on_done)`，组装 `PoseStamped(frame_id='map', x, y, yaw)` 发布到 `/goal_pose`。
   - `_on_goal_status(msg)`：
     - 解析 JSON；仅当存在活动目标且 `hypot(goal_x - target_x, goal_y - target_y) <= 0.05` 时匹配生效（忽略 RViz 历史目标或已取消目标的残留状态）：
       - `state == 'arrived'` → 清除活动目标，回调 `on_done(True, 'arrived')`；
       - `state in ('plan_failed', 'blocked_timeout')` → 清除活动目标，回调 `on_done(False, reason)`。
   - `cancel_goal()`：
     - 递增 `_goal_seq` 并清空活动目标回调，向 `/planning/cancel` 发布 `Empty()`。

2. **手机端 `home` 点自动辅助重定位**：
   - **触发时机**：`Dispatcher` 处理 `START_NAV(map_name)`（命令码 `3001`）加载地图 `bundle` 时，查找 `home_point_id` 对应的点位：
     - 若存在 `home` 点 `(x, y, yaw)`，调用 `self.adapter.arm_initial_pose(x, y, yaw)`；
     - 若该地图未设置 `home` 点，调用 `self.adapter.clear_initial_pose()`（完全依赖 `zhao_lio` ScanContext 全局自动重定位）。
   - **安全单次注入机制**：
     - `RosAdapter` 新增发布者 `/initialpose`（`PoseWithCovarianceStamped`，QoS 10）。
     - 在 `Dispatcher.tick()` 处于 `RELOCALIZING` 状态期间调用 `self.adapter.poll_initial_pose_seed()`：当存在待发初值、尚未定位就绪（`not is_nav_ready()`）、且检测到 `self.node.count_subscribers('/initialpose') > 0` 首次出现已满 `0.3 s`（确保 DDS 端点匹配完成）时，向 `/initialpose` 发布**一次** `(x, y, z=0.0, yaw)` 并标记已发送。
     - `zhao_lio` 的 `BackendRunner` 将该位姿存入 `pending_initial_pose_`，在首帧 LIO 里程计产生后执行 3D 点到面配准校验；若机器人实际不在 `home` 附近，配准得分不达标仍保持 `untrusted`，绝不会绕过 `localization_gate` 误放行底盘。
     - `STOP_NAV` 或 `ESTOP` 时自动调用 `clear_initial_pose()` 清理挂起状态。

---

### 3.4 命令行同源存图与板端部署固化脚本

为确保「笔记本 + 板载测试期」不依赖手机也能跑通完整建图→存图→重定位闭环，且切换手机入口时无需手工拷文件：

1. **命令行同源存图工具（`ros2 run robot_remote save_map_cli <map_name>`）**：
   - 新增 `ros_ws/src/remote/robot_remote/robot_remote/save_map_cli.py`，并在 `setup.py` 注册 `console_scripts` 入口 `save_map_cli`。
   - 支持可选参数 `--staging-dir`（默认 `~/max_robot/maps/_staging`）、`--maps-root`（默认 `~/max_robot/maps`）、`--home x y yaw`（可选写入初始 `home` 点）。
   - 内部直接调用 `/zhao_lio/backend/save_map` 服务 + `MapStore.finalize_staging_map(map_name)`，原子生成与手机端 `1004 SAVE_MAP` 完全一致的 `map.pcd`、`keyframes.txt`、`clouds.bin`、`map.pgm`、`map.yaml`、`points.json`。
2. **板端同步与构建脚本（`tools/sync_board_runtime.sh`）**：
   - 一键通过 `rsync` 同步活跃源码与 `Max_robot.apk*` 到板端 `~/max_robot/`；
   - 在板端安全停止旧会话、清理 `/dev/shm/fastrtps_*`，使用 `-j4` 编译安装纯 Python/Launch 包（`robot_bringup`、`robot_control`、`robot_remote`）并同步 `robot_nav` 的 Python 脚本与 launch 文件至 `install_mid70`，固化 `install_cross8`/`install_cross9` 环境变量加载文件 `~/max_robot/env_mid70.sh`，彻底消除手工覆盖与环境漏配。

---

## 4. 异常与边界处理

| 场景 | 系统行为与安全保障 |
|---|---|
| `NAV_READY` / `PATROL_PAUSED` 下推手机摇杆 | `local_path_controller` 处于空闲静默不发零速；摇杆 15 Hz 发 `/localization_gate/input_cmd_vel` 正常驱动；松手或断连 > `300 ms` 网关立即补发零速 |
| 巡逻中途点击「暂停 (`4003`)」或「停止 (`4005`)」 | `PatrolRunner` 调 `cancel_goal()` → 发 `/planning/cancel` → 控制器立即清路径减速归零后静默，随后可无缝用摇杆接管挪车 |
| 目标点落在障碍物内或不可达区域 | NavFn 返回空路径 → `compute_path_to_goal` 发空 `/planning/global_path` + `plan_failed` → `PatrolRunner` 立即中止并发出 `nav_failed` 事件 |
| 局部动态障碍长期堵死去路 | 局部 A* 无解期间控制器输出零速等待；超过 `8.0 s` 触发 `blocked_timeout` 清路径并通知 `PatrolRunner` 报 `nav_failed` |
| 运动中定位退化（`NORMAL` → `LOST/untrusted`） | `localization_gate` 立即切断 `/cmd_vel` 输出零速并 `PAUSE` `planner_server`；`PatrolRunner` 挂起任务，恢复可信后重新下发当前点 `/goal_pose` |
| 地图设置了 `home` 但机器人在别处开机切导航 | `/initialpose` 仅作首帧配准初值；3D 点到面配准不过关则后端维持 `untrusted`，车体保持锁死，此时笔记本 RViz 仍可发 `2D Pose Estimate` 纠正 |

---

## 5. 测试与验收计划

1. **自动化单元与契约测试（本机 `/usr/bin/python3 -m pytest`）**：
   - `robot_control` 单元测试：验证收到路径进入跟踪、到点发 `arrived` 并转入静默（后续 `step()` 不再向 `cmd_topic` 发消息）、收到 `/planning/cancel` 或空路径刹停后静默、局部阻塞超 `blocked_timeout` 自动退出。
   - `compute_path_to_goal` 单元测试：验证新目标覆盖在途请求、空路径同时发空 `Path` 与 `plan_failed`、取消命令发 `canceled`。
   - `robot_remote` 集成与 Launch 守卫测试：
     - 更新 `test_gateway_launch.py`：验证 `mid70_hardware.launch.py` 包含正确方向静态 TF（`imu_link → base_link → base_footprint`），`mobile_gateway.launch.py` 复用 `mid70_hardware.launch.py` 无反向 TF，`nav_session.launch.py` 复用 `relocalization.launch.py` 且 `nav2.launch.py` 支持 `planner_only`；
     - 新增 `RosAdapter` + `Dispatcher` 测试：验证 `START_NAV` 自动提取 `home` 并在订阅就绪后单次发布 `/initialpose`，验证基于 `/goal_pose` + `/planning/goal_status` 跑通单点导航、多点巡逻、暂停摇杆与取消闭环。
2. **真机两阶段无缝切换流程**：
   - **阶段 1（笔记本 + 板载实测）**：板端 `source ~/max_robot/env_mid70.sh`，终端 1 起 `mid70_hardware.launch.py`，终端 2 分别测试 `mapping_session.launch.py`（配合 `save_map_cli` 存图）和 `relocalization.launch.py`（配合本机 RViz2 检查 TF、`/scan`、全局/局部路径与低速近距到点、避障、急停）。
   - **阶段 2（零改动切换手机入口）**：停掉板端终端 1/2，直接启动 `ros2 launch robot_remote mobile_gateway.launch.py`，手机连接 `:8765` 验证纯遥控、建图存图、`home` 自动重定位与巡逻/返航全闭环。
