# 手机端低开销任务分拣与控制网关设计规范（2026-11-19）

## 1. 背景与目标

本项目需要在机器人板端（RDK X5，ROS 2 Humble，`mid70` 分支）实现一套面向手机端 App 的**局域网直连、极低开销**的任务逻辑与通信系统，通过统一的**整型命令码（Command Code）**完成任务分拣，覆盖以下完整业务闭环：

1. **在线建图 + 手机摇杆遥控 + 实时慢速 2D 栅格图回传**
2. **记录业务点位與返航点（Home 点） + 保存地图包（3D 重定位包 + 2D 栅格图 + 点位路线）**
3. **加载地图 3D 重定位 + 顺序/循环巡逻 + 单点导航 + 一键返航 + 软件急停**

### 明确边界与双子项目分工（Scope & Sub-Projects）
- **整体拆分为两个独立子项目**：
  1. **子项目 1（本规范）：RDK X5 板端任务分拣与控制集成系统**（`ros_ws/src/remote/robot_remote` + `robot_nav` 联动），对外提供 `:8765` WebSocket 命令码协议，并内置 `--mock` 无硬件仿真联调模式。
  2. **子项目 2（下一阶段独立规范）：Flutter 跨平台手机应用**（`mobile_app/`），运行于手机本地，直连 `:8765` 完成 2D 栅格绘制、虚拟摇杆遥控、建图录点、路线巡逻、一键返航与急停交互。
- **板端不启用 Web 前端与重型中间件**：不运行 `rosbridge_server`、不运行 FastAPI/Vue 静态服务，避免 JSON 大数组序列化导致板端 CPU 过载。
- **不接入低电量自动监控**：当前底盘 MCU 串口上行帧（`robot_bridge/src/common.hpp`）尚未上报电池电压，状态帧中电量固定上报 `battery_pct: 100`，不启用低电自动中断逻辑；但完整支持**设置返航点**与**手动/主动一键返航（`4006`）**。
- **暂不接公网云端转发**：通信采用局域网单条 WebSocket 长连接，JSON 信封结构预留后续上云透传能力。

---

## 2. 整体架构与进程拓扑

代码落点位于 `ros_ws/src/remote/robot_remote`（保留现有 `/remote/submit_task` 服务节点兼容已有测试，新增 `mobile_gateway` 可执行入口与核心模块）。

### 2.1 三层进程拓扑（杜绝硬件串口/雷达冲突）

为避免切换建图/导航时重复打开底盘串口或 Livox 雷达端口，进程拆分为**常驻基础层**与**两个互斥业务子进程组**：

```text
手机端 App
   │  局域网单条 WebSocket 长连接 (ws://<robot_ip>:8765)
   ▼
[常驻层] mobile_gateway (Python asyncio + websockets 9.1 + 单一 rclpy 节点)
   ├── 命令码分拣器 (dispatcher) + 巡逻/返航状态机 (patrol_runner)
   ├── 地图与点位仓库 (map_store: ~/max_robot/maps/<map_name>/)
   └── 子进程监管器 (proc_supervisor, start_new_session 进程组隔离)
          ├── 常驻硬件基础栈: mid70.launch.py (Livox + robot_input + robot_bridge)
          │                  + 静态 TF (base_footprint→base_link→imu_link→mid70_link)
          │                  + pointcloud_to_laserscan_direct (/input/lidar → /scan)
          ├── [互斥组 A: 建图栈] zhao_lio(mapping, map_publish_period=2.5s) + map_3d_to_2d(/map2d)
          └── [互斥组 B: 导航栈] zhao_lio(localization) + nav2.launch.py(safety_gate=true)
```

### 2.2 对既有节点的针对性适配修正

在梳理 `mid70` 现有导航链路时发现两处直接影响本系统联调的细节，纳入本次设计一并处理：

1. **`localization_gate_node.py` 的状态订阅 QoS 与保活逻辑**：
   `zhao_lio` 的 `BackendRunner` 以 `TRANSIENT_LOCAL` QoS 发布 `/zhao_lio/backend/state`，且**仅在状态变化时发布一次**（状态稳定为 `NORMAL` 后不再周期重发），而 `/zhao_lio/backend/pose` 随每帧雷达持续发布。当前 `localization_gate_node.py` 用默认 Volatile QoS 且设了 2.0s 未收到 state 即判超时丢失。需将其 `/zhao_lio/backend/state` 订阅改为 `TRANSIENT_LOCAL`，并改为结合 `/zhao_lio/backend/pose`（或关闭静态 state 过期清零）判定定位在线，避免重定位成功后 2 秒误触发暂停。
2. **导航控制器唯一性**：
   导航子进程组仅启动 `processing.launch.py` 与 `nav2.launch.py (safety_gate:=true)`，由 Nav2 的 `bt_navigator` + `controller_server` 统一处理 `NavigateToPose` Action 并输出至 `/localization_gate/input_cmd_vel`，不叠加启动 `local_path_controller.py`，避免双控制器抢占速度话题。

---

## 3. 模块划分与职责

`ros_ws/src/remote/robot_remote/robot_remote/` 下各模块职责单一、边界清晰：

| 模块文件 | 依赖 ROS | 职责说明 |
|---|---|---|
| `protocol.py` | 否 | 命令码常量、错误码常量、上行请求解析与参数边界校验、下行 `ack`/`status`/`map`/`event` 帧构造 |
| `map_store.py` | 否 | 地图目录管理、建图草稿点缓存、`points.json`（点位、Home 点、巡逻路线）原子读写、闭环 `map.pcd` 切片生成 `map.pgm + map.yaml`、2D 栅格 `zlib + Base64` 编码 |
| `patrol_runner.py` | 否 | 导航任务执行器：单点 `goto`、多点/路线 `patrol`（单次或循环）、暂停/恢复、一键返航 `return_home`、重定位掉线自动挂起与恢复 |
| `proc_supervisor.py` | 否 | 管理 `mapping` 与 `navigation` 子进程组的启动、优雅退出（`SIGINT` → 超时 `SIGTERM`/`SIGKILL` 整组回收）及异常退出通知 |
| `dispatcher.py` | 否 | 顶层状态机与命令码分拣中心：根据当前系统状态校验命令码准入、协调 `proc_supervisor` / `map_store` / `patrol_runner` / `ros_adapter` |
| `ros_adapter.py` | 是 (`rclpy`) | 唯一 ROS 2 接口节点：速度路由与 300ms 遥控看门狗、`/robot/estop` 发布、TF `map→base_footprint` 位姿查询、`/localization_gate/status` 与 `/map2d` 订阅、`/zhao_lio/backend/save_map` 客户端、Nav2 `NavigateToPose` Action 客户端 |
| `gateway_node.py` | 是 | 程序入口：初始化 `rclpy` 后台线程与 `asyncio` WebSocket 服务（默认 `0.0.0.0:8765`），驱动 10Hz 内部 `tick`、4Hz 状态推送与 3s 建图栅格推送 |

---

## 4. 顶层状态机设计

系统在任意时刻处于以下 **9 个互斥状态** 之一：

| 状态枚举 | 含义 | 允许摇杆遥控 (`2001`) | 说明 |
|---|---|---|---|
| `IDLE` | 空闲待命 | 允许（直发 `/cmd_vel`） | 常驻硬件层在线，建图栈与导航栈均未运行 |
| `MAPPING` | 在线建图中 | 允许（直发 `/cmd_vel`） | `zhao_lio(mapping)` + `map_3d_to_2d` 运行中，可记草稿点，每 3s 推送压缩栅格 |
| `SAVING_MAP` | 正在保存地图 | 拒绝（输出 0 速） | 正在调用 `save_map` 落盘 3D 包并生成 2D 栅格图，完成后自动转 `IDLE` |
| `RELOCALIZING` | 等待 3D 重定位 | 拒绝（闸门锁 0 速） | 导航栈已启动，`localization_gate` 尚未报告 `nav_ready=true` |
| `NAV_READY` | 导航就绪待命 | 允许（发闸门输入端） | 3D 重定位正常且 Nav2 已激活，无正在执行的自动任务 |
| `PATROLLING` | 巡逻/定点执行中 | 拒绝（防抢控制权） | 正在执行单点导航或路线巡逻；若中途定位丢失则内部挂起等恢复 |
| `PATROL_PAUSED` | 巡逻已暂停 | 允许（发闸门输入端） | 用户调用暂停巡逻，当前 Nav2 目标已取消，保留路线进度索引待恢复 |
| `RETURNING_HOME` | 一键返航中 | 拒绝（防抢控制权） | 正在前往当前地图的 Home 点，到达后自动转 `NAV_READY` |
| `ESTOPPED` | 软件急停锁死 | 拒绝（锁死 `/robot/estop`） | 任何状态下收到 `9001` 立即进入，必须显式收到 `9002` 才解除 |

### 状态流转图

```text
IDLE
 ├── 1001 START_MAPPING ──▶ MAPPING
 │                            ├── 1004 SAVE_MAP ──▶ SAVING_MAP ──▶ IDLE
 │                            └── 1005 CANCEL_MAPPING ───────────▶ IDLE
 │
 └── 3001 START_NAV ──────▶ RELOCALIZING
                              ├── gate.nav_ready==true ──▶ NAV_READY
                              │                              ├── 4001 GOTO / 4002 START_PATROL ──▶ PATROLLING
                              │                              │     ├── 4003 PAUSE_PATROL ────────▶ PATROL_PAUSED
                              │                              │     │     └── 4004 RESUME_PATROL ─▶ PATROLLING
                              │                              │     ├── 完成 / 4005 STOP_TASK ────▶ NAV_READY
                              │                              │     └── 4006 RETURN_HOME ─────────▶ RETURNING_HOME
                              │                              └── 4006 RETURN_HOME ───────────────▶ RETURNING_HOME
                              │                                                                      └── 到达/4005 ─▶ NAV_READY
                              └── 3002 STOP_NAV（从任意导航态退出）──────────────────────────────▶ IDLE

任意状态 ── 9001 ESTOP ──▶ ESTOPPED ── 9002 ESTOP_RELEASE ──▶ (若导航栈在跑则按 gate 状态回 RELOCALIZING/NAV_READY，否则回 IDLE)
```

---

## 5. 通信协议与命令码分拣表

### 5.1 连接与基础信封格式

- **传输层**：WebSocket（默认 `ws://0.0.0.0:8765`，纯 UTF-8 JSON 文本帧）。
- **手机上行请求帧**：
  ```json
  {
    "cmd": 1002,
    "req_id": "req-001",
    "data": { "name": "前台", "is_home": false }
  }
  ```
  注：`2001 TELEOP_VEL` 高频遥控帧允许省略 `req_id`；省略且执行成功时不回发 `ack` 以节省带宽，报错时仍回发错误帧。
- **机器人下行回执帧（`type = "ack"`）**：
  ```json
  {
    "type": "ack",
    "cmd": 1002,
    "req_id": "req-001",
    "ok": true,
    "code": "OK",
    "msg": "",
    "data": { "id": "pt_01", "name": "前台", "x": 1.25, "y": -0.40, "yaw": 1.57, "is_home": false }
  }
  ```

### 5.2 完整命令码定义

| 分类 | 命令码 | 常量名 | 允许状态 | 请求 `data` 参数 | 成功返回 `data` / 行为说明 |
|---|---|---|---|---|---|
| **基础/安全** | `100` | `GET_STATUS` | 任意 | `{}` | 返回与周期状态帧一致的完整状态字典 |
| | `9001` | `ESTOP` | 任意 | `{}` | 立即发布 `/robot/estop=true` + 零速，取消所有导航目标，切入 `ESTOPPED` |
| | `9002` | `ESTOP_RELEASE` | `ESTOPPED` | `{}` | 发布 `/robot/estop=false`，恢复至 `IDLE` 或 `RELOCALIZING`/`NAV_READY` |
| **建图与录点** | `1001` | `START_MAPPING` | `IDLE` | `{}` | 清空草稿点与 `_staging`，启动建图子进程组，进入 `MAPPING` |
| | `1002` | `RECORD_POINT` | `MAPPING`, `NAV_READY`, `PATROL_PAUSED` | `{"name": "点名(可空自动编号)", "note": "", "is_home": false}` | 读取当前 `map→base_footprint` 位姿 `(x,y,yaw)`；`MAPPING` 写入草稿，导航态直接写入当前地图 `points.json` |
| | `1003` | `DELETE_POINT` | `IDLE`, `MAPPING`, `NAV_READY`, `PATROL_PAUSED` | `{"point_id": "pt_01", "map_name": "可选(默认当前/草稿)"}` | 删除对应点位，同时从引用该点的路线和 `home_point_id` 中清理 |
| | `1004` | `SAVE_MAP` | `MAPPING` | `{"map_name": "floor1"}` | 切 `SAVING_MAP` → 调 `/zhao_lio/backend/save_map` → 从闭环 `map.pcd` 生成 `map.pgm/yaml` → 合并草稿点生成 `points.json` → 原子移入 `~/max_robot/maps/floor1/` → 停建图回 `IDLE` |
| | `1005` | `CANCEL_MAPPING` | `MAPPING` | `{}` | 停止建图子进程组，清空草稿点与 `_staging`，回 `IDLE` |
| | `1006` | `SET_HOME` | `IDLE`, `MAPPING`, `NAV_READY`, `PATROL_PAUSED` | `{"point_id": "可选", "use_current_pose": false, "map_name": "可选"}` | 将已有某点设为返航点，或直接采集当前位姿存为 `"返航点"` 并标记为 `home_point_id` |
| **遥控** | `2001` | `TELEOP_VEL` | `IDLE`, `MAPPING`, `NAV_READY`, `PATROL_PAUSED` | `{"vx": 0.2, "wz": -0.3}` | 按最大安全速度限幅（默认 `|vx|<=0.35 m/s`, `|wz|<=0.8 rad/s`）转发并刷新 300ms 看门狗 |
| **地图与路线** | `3000` | `LIST_MAPS` | 任意 | `{}` | `{"maps": [{"map_name": "floor1", "point_count": 4, "route_count": 1, "has_home": true}]}` |
| | `3001` | `START_NAV` | `IDLE` | `{"map_name": "floor1"}` | 校验地图 3D 包与 `map.yaml` 齐全后启动导航子进程组，进入 `RELOCALIZING`，并向客户端推送一次该地图静态栅格 |
| | `3002` | `STOP_NAV` | `RELOCALIZING`, `NAV_READY`, `PATROLLING`, `PATROL_PAUSED`, `RETURNING_HOME` | `{}` | 取消任务，停止导航子进程组，回 `IDLE` |
| | `3003` | `GET_MAP_DATA` | 任意 | `{"map_name": "可选(空则取当前建图/导航地图)"}` | 返回该地图的压缩 2D 栅格、元数据、`points`、`home_point_id`、`routes` |
| | `3004` | `SAVE_ROUTE` | 任意 | `{"map_name": "floor1", "route_id": "可选(更新时传)", "name": "白班巡逻", "point_ids": ["pt_01","pt_02"], "loop": true}` | 在指定地图 `points.json` 中新增或更新巡逻路线 |
| | `3005` | `DELETE_ROUTE` | 任意 | `{"map_name": "floor1", "route_id": "rt_01"}` | 删除指定巡逻路线 |
| | `3006` | `DELETE_MAP` | `IDLE` | `{"map_name": "floor1"}` | 删除本地指定地图目录（仅 `IDLE` 允许，防止删除正在使用的地图） |
| **任务执行** | `4001` | `GOTO_POINT` | `NAV_READY`, `PATROL_PAUSED` | `{"point_id": "pt_01"}` | 单点导航到指定点（若在 `PATROL_PAUSED` 下调用，完成后仍保持原巡逻暂停记录或覆盖为单点任务；此处统一定义为**启动单点任务并清除旧暂停巡逻**，语义简单无歧义） |
| | `4002` | `START_PATROL` | `NAV_READY` | `{"route_id": "可选", "point_ids": ["可选直接传点列表"], "loop": true}` | 按路线或点位列表启动顺序/循环巡逻，进入 `PATROLLING` |
| | `4003` | `PAUSE_PATROL` | `PATROLLING` | `{}` | 取消当前正在执行的 `NavigateToPose` 目标，保留当前 `current_index`，进入 `PATROL_PAUSED` |
| | `4004` | `RESUME_PATROL` | `PATROL_PAUSED` | `{}` | 从暂停时的 `current_index` 目标点重新下发 `NavigateToPose`，回到 `PATROLLING` |
| | `4005` | `STOP_TASK` | `PATROLLING`, `PATROL_PAUSED`, `RETURNING_HOME` | `{}` | 取消当前导航目标并清空任务上下文，回到 `NAV_READY` |
| | `4006` | `RETURN_HOME` | `NAV_READY`, `PATROLLING`, `PATROL_PAUSED` | `{}` | 查找当前地图 `home_point_id`（未配置则返回 `HOME_NOT_SET` 错误），立即抢占当前任务前往返航点，进入 `RETURNING_HOME` |

### 5.3 统一错误码（`code` 字段）

- `OK`：成功
- `BAD_REQUEST`：JSON 格式非法、缺少必填字段、名称非法或数值越界
- `UNKNOWN_CMD`：未定义的命令码
- `INVALID_STATE`：当前状态不允许执行该命令（`msg` 中明确返回当前状态名）
- `NOT_FOUND`：地图、点位或路线不存在
- `POSE_UNAVAILABLE`：当前无法获取有效机器人位姿（TF 尚未建立）
- `HOME_NOT_SET`：当前地图尚未设置返航点
- `LOCALIZATION_LOST`：重定位未就绪或已丢失，无法启动导航任务
- `SAVE_FAILED`：地图保存服务失败或点云为空
- `ESTOPPED`：处于急停锁死状态
- `INTERNAL_ERROR`：子进程异常或未预期错误

### 5.4 下行推送帧格式（服务端 → 手机）

1. **轻量状态帧（`type = "status"`，4 Hz 周期广播）**：
   ```json
   {
     "type": "status",
     "state": "PATROLLING",
     "map_name": "floor1",
     "pose": { "x": 3.42, "y": -1.08, "yaw": 0.52 },
     "localized": true,
     "battery_pct": 100,
     "estopped": false,
     "task": {
       "kind": "patrol",
       "route_id": "rt_01",
       "current_index": 1,
       "total": 4,
       "target_point_id": "pt_02",
       "target_name": "茶水间",
       "loop": true,
       "suspended_by_localization": false
     }
   }
   ```
2. **低开销 2D 栅格地图帧（`type = "map"`，建图期每 3s 变更推送；导航期仅进入时推 1 次或按 `3003` 拉取）**：
   - 编码规则：取 `OccupancyGrid` 的 `int8` 数组（长度 `width * height`，行优先 row-major，第 0 行对应地图左下角 `(origin_x, origin_y)`，值域 `-1` 未知 / `0` 空闲 / `100` 占用），转换为 `uint8` 字节流（`-1` 映射为 `255`）后执行 `zlib.compress(raw_bytes, level=6)` 再转 ASCII Base64。
   - 手机画图换算：像素 `(col, row)` 对应世界坐标 `x = origin_x + (col + 0.5) * resolution`，`y = origin_y + (row + 0.5) * resolution`。
   ```json
   {
     "type": "map",
     "map_name": "_live_mapping",
     "width": 320,
     "height": 280,
     "resolution": 0.05,
     "origin": { "x": -6.5, "y": -5.0, "yaw": 0.0 },
     "encoding": "zlib_u8_b64",
     "data_b64": "eJztwTEBAAAAwqD1T20ND6AA...",
     "points": [
       { "id": "pt_01", "name": "起点", "x": 0.02, "y": 0.01, "yaw": 0.0, "is_home": true }
     ],
     "home_point_id": "pt_01",
     "routes": []
   }
   ```
3. **关键事件帧（`type = "event"`，状态跳变或异常即时推送）**：
   - 事件名 `event`：`state_changed`、`point_arrived`、`patrol_completed`、`home_arrived`、`localization_lost`、`localization_recovered`、`nav_failed`、`process_crashed`、`estop_changed`。

---

## 6. 核心数据流与安全细节

### 6.1 遥控速度路由与 300ms 看门狗
- **双通道防覆盖**：
  - 当系统处于 `IDLE` 或 `MAPPING` 时，`localization_gate_node` 未运行，`ros_adapter` 将遥控 `Twist` 直接发布到 `/cmd_vel`。
  - 当系统处于 `NAV_READY` 或 `PATROL_PAUSED` 时，`localization_gate_node` 正在以 20Hz 接管 `/cmd_vel`；`ros_adapter` 自动将遥控 `Twist` 发布到 `/localization_gate/input_cmd_vel`，既避免与闸门的零速输出打架，又保留重定位丢失立刻刹停的保护。
- **看门狗与断连刹停**：
  - `ros_adapter` 记录最近一次收到 `2001 TELEOP_VEL` 的单调时钟时间；若当前处于遥控激活态且超过 **300ms** 未收到新帧，立即向对应速度话题发送一次零速 `Twist()` 并关闭遥控激活标志。
  - 当发送过遥控指令的 WebSocket 客户端断开连接时，立即触发一次零速刹停。

### 6.2 建图保存与坐标一致性（`1004 SAVE_MAP`）
1. `1001 START_MAPPING` 启动时，清理 `~/max_robot/maps/_staging`，以 `backend.mode:=mapping`、`backend.save_dir:=~/max_robot/maps/_staging`、`publish_tf:=true`、`map_publish_period:=2.5` 启动 `zhao_lio_node`，同时启动 `map_3d_to_2d` 订阅 `/zhao_lio/map` 输出 `/map2d` 供建图期间每 3 秒给手机预览。
2. 建图期间 `1002 RECORD_POINT` 查询 TF `map → base_footprint`（若静态外参已挂好）获取机器人在 `map` 坐标系下的 `(x, y, yaw)` 记入内存草稿表。
3. `1004 SAVE_MAP` 执行步骤：
   - 调用 `/zhao_lio/backend/save_map`（超时 30s），在 `_staging` 生成闭环优化后的 `keyframes.txt`、`clouds.bin`、`map.pcd`；
   - 读取 `_staging/map.pcd`，按与 `map_3d_to_2d` 一致的地面高度过滤区间（默认 `ground_z=0.0, z_min=0.10, z_max=1.50, resolution=0.05`，可通过配置文件调整）直接切片生成三值 `map.pgm` 与 `map.yaml`，保证 2D 栅格图与闭环 3D 点云完全对齐；
   - 将草稿点位与 `home_point_id` 写入 `_staging/points.json`；
   - 原子替换目标目录 `~/max_robot/maps/<map_name>/`，随后优雅停止建图子进程组，状态切回 `IDLE`。

### 6.3 定位丢失期间的巡逻/返航保护
- 在 `PATROLLING` 或 `RETURNING_HOME` 期间，若 `/localization_gate/status` 报告 `nav_ready == false`：
  - 底层 `localization_gate_node` 立即截断 `/cmd_vel` 输出零速并暂停 Nav2；
  - 上层 `patrol_runner` 标记 `suspended_by_localization = true`，取消当前在途 Goal，不推进点位索引，推送 `localization_lost` 事件；
  - 当 `/localization_gate/status` 恢复 `nav_ready == true` 后，自动向未完成的当前目标点重发 `NavigateToPose` 并推送 `localization_recovered` 事件。

---

## 7. 目录结构与文件清单

每张保存后的地图在磁盘上的目录布局：

```text
~/max_robot/maps/<map_name>/
├── keyframes.txt        # Zhao-LIO 3D 关键帧位姿与描述子索引
├── clouds.bin           # Zhao-LIO 3D 关键帧点云二进制包
├── map.pcd              # 闭环优化后的全局 3D 点云
├── map.pgm              # 供 Nav2 与手机显示的 2D 三值栅格图
├── map.yaml             # Nav2 map_server 元数据文件
└── points.json          # 点位列表、home_point_id、巡逻路线列表
```

新增/修改源码结构：

```text
ros_ws/src/
├── remote/robot_remote/
│   ├── config/gateway.yaml              # 端口、速度限幅、高度切片参数、地图根目录配置
│   ├── launch/mobile_gateway.launch.py  # 常驻硬件层 + 静态 TF + 扫描投影 + mobile_gateway 总入口
│   ├── launch/mapping_session.launch.py # 建图子进程组 launch (zhao_lio mapping + map_3d_to_2d)
│   ├── launch/nav_session.launch.py     # 导航子进程组 launch (zhao_lio localization + nav2)
│   ├── robot_remote/
│   │   ├── protocol.py
│   │   ├── map_store.py
│   │   ├── patrol_runner.py
│   │   ├── proc_supervisor.py
│   │   ├── dispatcher.py
│   │   ├── ros_adapter.py
│   │   └── gateway_node.py
│   └── test/
│       ├── test_protocol.py
│       ├── test_map_store.py
│       ├── test_patrol_runner.py
│       ├── test_dispatcher.py
│       └── test_ws_gateway.py
└── planning/robot_nav/
    ├── scripts/localization_gate_node.py # 修正 TRANSIENT_LOCAL QoS 与状态在线判定
    └── test/test_localization_gate.py    # 安全闸门状态保持单测
```

---

## 8. 测试与验收标准

1. **纯 Python 单元测试（毫秒级，无需起 ROS 硬件）**：
   - `test_protocol.py`：覆盖所有命令码参数合法/非法边界、NaN/Inf 拦截、回执序列化。
   - `test_map_store.py`：覆盖 PCD → 2D 三值 `pgm/yaml` 投影精度、`zlib_u8_b64` 编解码无损还原、草稿点合并、Home 点切换与删除联动。
   - `test_patrol_runner.py`：覆盖单点导航、多点单次/循环巡逻、暂停/继续、一键返航抢占、定位掉线挂起与恢复、Nav2 Goal 失败处理。
   - `test_dispatcher.py`：覆盖 9 个系统状态的合法转换矩阵与非法状态拒绝（`INVALID_STATE`）、急停最高优先级抢占与恢复。
2. **WebSocket 端到端集成测试（`test_ws_gateway.py`）**：
   - 使用真实 `websockets` 客户端连接本地网关端口（配合 Fake ROS Adapter / Fake Subprocess Supervisor），完整跑通：
     `连接查状态(battery=100) → 1001 开始建图 → 2001 摇杆发速与 300ms 超时归零 → 收到慢速 2D 压缩地图帧 → 1002 录两个点 + 1006 设返航点 → 1004 保存地图 → 3001 进导航 → 重定位就绪 → 4002 循环巡逻 → 4003 暂停 → 4004 继续 → 4006 一键返航 → 9001 急停 → 9002 解除` 全流程断言。
3. **ROS 节点回归测试**：
   - 保持 `robot_remote` 原有 `test_contract.py`、`test_ros_remote.py` 全部通过；
   - 新增 `test_localization_gate.py` 验证 `TRANSIENT_LOCAL` 状态在超过 2 秒不重发时仍保持 `nav_ready=true`，收到 `lost` 后立即锁死零速。
