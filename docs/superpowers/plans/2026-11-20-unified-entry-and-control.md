# 笔记本+板载测试与手机启动统一架构 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 将硬件底座、在线建图、3D 重定位与 `robot_control` 局部控制收敛为唯一三层同源运行栈，使笔记本+板载 CLI/RViz 测试与最终手机 `mobile_gateway` 启动 100% 共用底层（仅替换顶层触发入口），同时消除控制器与手机摇杆的零速抢占并支持基于地图 `home` 点的自动重定位初值注入。

**Architecture:** 第 1 层 `mid70_hardware.launch.py` 统一承载 MID-70、底盘串口、单根方向静态外参 TF（`imu_link → base_link → base_footprint`、`imu_link → mid70_link`）及 `/scan` 投影；第 2 层由 `mapping_session.launch.py` 与 `relocalization.launch.py`（含 `nav2.launch.py` `planner_only:=true` 精简规划层 + `compute_path_to_goal` + `local_path_controller`）组成互斥会话；第 3 层既可由 SSH+RViz 手动拉起，也可由 `mobile_gateway.launch.py` 自动托管，共用 `/goal_pose`、`/planning/cancel`、`/planning/goal_status` 与 `/initialpose` 契约。

**Tech Stack:** ROS 2 Humble, Python 3.10 (`/usr/bin/python3`), `launch` / `launch_ros`, `pytest`, Bash (`rsync` + overlay runtime setup).

**Spec:** `docs/superpowers/specs/2026-11-20-unified-entry-and-control-design.md`

## Global Constraints

- 本机装有 Miniconda（Python 3.14），所有 ROS 2 构建与 `pytest` 执行必须剥离 Conda 环境、固定使用 `env -i HOME="$HOME" USER="$USER" PATH="/usr/bin:/bin"` 与 `/usr/bin/python3`。
- 严禁新增自定义 `.msg`/`.srv`/`.action` 接口编译依赖，控制闭环统一采用标准消息（`PoseStamped`、`Empty`、`Path`、`String`、`PoseWithCovarianceStamped`）。
- 静态 TF 树必须保持 `imu_link → base_link → base_footprint` 与 `imu_link → mid70_link`，与 `zhao_lio` 输出的 `map → lio_odom → imu_link` 构成单根树，严禁反向发布导致 `imu_link` 双父节点。
- 未经用户明确要求不执行 `git commit` 或 `git push`。

---

### Task 1: 三层同源 Launch 收敛与 Nav2 `planner_only` 精简

**Files:**
- Modify: `ros_ws/src/bringup/robot_bringup/launch/mid70_hardware.launch.py`
- Modify: `ros_ws/src/planning/robot_nav/launch/nav2.launch.py`
- Modify: `ros_ws/src/planning/robot_nav/launch/relocalization.launch.py`
- Modify: `ros_ws/src/remote/robot_remote/launch/nav_session.launch.py`
- Modify: `ros_ws/src/remote/robot_remote/launch/mobile_gateway.launch.py`
- Test: `ros_ws/src/remote/robot_remote/test/test_gateway_launch.py`
- Test: `ros_ws/src/bringup/robot_bringup/test/test_launch_guards.py`

**Interfaces:**
- Produces:
  - `mid70_hardware.launch.py` Launch args: `driver_config`, `calibration_file`, `enable_scan_projection` (`'true'|'false'`), plus `build_hardware_support_nodes(context)` helper
  - `nav2.launch.py` Launch arg: `planner_only` (`'true'|'false'`, default `'false'`)
  - `relocalization.launch.py` Launch arg: `include_base_support` (`'true'|'false'`, default `'false'`)

- [x] **Step 1: 编写失败的 Launch 守卫与同源契约测试**
  在 `test_gateway_launch.py` 和 `test_launch_guards.py` 中断言：
  - `mid70_hardware.launch.py` 校验 `calibration_file` 并生成 `imu_link → base_link`、`base_link → base_footprint`、`imu_link → mid70_link` 与 `pointcloud_to_laserscan_direct.py`；
  - `mobile_gateway.launch.py` 直接复用 `mid70_hardware.launch.py`，不再包含反向 `'base_footprint', 'base_link'`；
  - `nav_session.launch.py` 直接委托 `relocalization.launch.py`（默认 `include_base_support:='false'`、`enable_custom_control:='true'`）；
  - `nav2.launch.py` 支持 `planner_only` 参数，开启后 `lifecycle_manager_navigation` 仅托管 `['planner_server']`。
- [x] **Step 2: 运行测试验证失败 (RED)**
- [x] **Step 3: 实现 5 个 Launch 文件的收敛修改**
- [x] **Step 4: 运行测试验证通过 (GREEN)**

---

### Task 2: `compute_path_to_goal.py` 新目标抢占、取消与 `/planning/goal_status`

**Files:**
- Modify: `ros_ws/src/planning/robot_nav/scripts/compute_path_to_goal.py`
- Create: `ros_ws/src/planning/robot_nav/test/test_compute_path_to_goal.py`

**Interfaces:**
- Consumes: `/goal_pose` (`PoseStamped`), `/planning/cancel` (`Empty`), `compute_path_to_pose` (`ComputePathToPose`)
- Produces: `/planning/global_path` (`Path`), `/planning/goal_status` (`String` JSON `{state, goal_x, goal_y, reason}`)

- [x] **Step 1: 编写失败单测覆盖请求抢占、空路径失败清零与 `/planning/cancel`**
- [x] **Step 2: 运行测试验证失败 (RED)**
- [x] **Step 3: 重构 `compute_path_to_goal.py`（抽离纯逻辑辅助/支持注入测试，增加 `_req_seq`、`/planning/cancel` 订阅与 `/planning/goal_status` 发布）**
- [x] **Step 4: 运行测试验证通过 (GREEN)**

---

### Task 3: `local_path_controller.py` 空闲静默、取消刹停、到点回报与局部阻塞超时

**Files:**
- Modify: `ros_ws/src/planning/control/robot_control/local_path_controller.py`
- Modify: `ros_ws/src/planning/control/config/control.yaml`
- Create: `ros_ws/src/planning/control/test/test_local_path_controller.py`

**Interfaces:**
- Consumes: `/planning/global_path` (`Path`), `/planning/cancel` (`Empty`), `/scan` (`LaserScan`), `/processing/odometry` (`Odometry`)
- Produces: `/localization_gate/input_cmd_vel` (`Twist`, 仅活动或刹停归零帧发布，空闲完全静默), `/planning/goal_status` (`String` JSON `tracking | arrived | blocked_timeout | canceled`)

- [x] **Step 1: 编写失败单测验证空闲静默（不抢占摇杆）、到点发 `arrived` 后静默、取消刹停后静默、局部 A* 持续无解超 `blocked_timeout` 报错退出**
- [x] **Step 2: 运行测试验证失败 (RED)**
- [x] **Step 3: 实现 `local_path_controller.py` 状态机与 `control.yaml` `blocked_timeout: 8.0` 参数**
- [x] **Step 4: 运行测试验证通过 (GREEN)**

---

### Task 4: `RosAdapter` / `Dispatcher` / `MockAdapter` 对接 `robot_control` 与 `home` 自动重定位

**Files:**
- Modify: `ros_ws/src/remote/robot_remote/robot_remote/ros_adapter.py`
- Modify: `ros_ws/src/remote/robot_remote/robot_remote/dispatcher.py`
- Modify: `ros_ws/src/remote/robot_remote/robot_remote/mock_adapter.py`
- Modify: `ros_ws/src/remote/robot_remote/test/test_dispatcher.py`
- Create: `ros_ws/src/remote/robot_remote/test/test_ros_adapter_control.py`

**Interfaces:**
- Consumes: `/planning/goal_status` (`String`), `bundle['points']` & `bundle['home_point_id']`
- Produces:
  - `RosAdapter.send_goal(x, y, yaw, on_done)` → publishes `/goal_pose`
  - `RosAdapter.cancel_goal()` → publishes `/planning/cancel`
  - `RosAdapter.arm_initial_pose(x, y, yaw)` / `clear_initial_pose()` / `poll_initial_pose_seed()` → single-shot `/initialpose` when subscriber ready (`>= 0.3s`)

- [x] **Step 1: 编写失败测试验证 `START_NAV` 提取 `home` 单次注入 `/initialpose`（无 `home` 则清空）及 `/goal_pose` + `/planning/goal_status` 状态匹配回调**
- [x] **Step 2: 运行测试验证失败 (RED)**
- [x] **Step 3: 更新 `ros_adapter.py`、`dispatcher.py`、`mock_adapter.py`**
- [x] **Step 4: 运行全套测试验证通过 (GREEN)**

---

### Task 5: 命令行同源存图 `save_map_cli`、板端部署脚本 `tools/sync_board_runtime.sh` 与文档同步

**Files:**
- Create: `ros_ws/src/remote/robot_remote/robot_remote/save_map_cli.py`
- Modify: `ros_ws/src/remote/robot_remote/setup.py`
- Create: `tools/sync_board_runtime.sh`
- Modify: `HANDOFF.md`
- Modify: `docs/navigation-flow.md`
- Create: `ros_ws/src/remote/robot_remote/test/test_save_map_cli.py`

**Interfaces:**
- Produces:
  - `ros2 run robot_remote save_map_cli <map_name> [--home X Y YAW] [--staging-dir ...] [--maps-root ...]`
  - `bash tools/sync_board_runtime.sh [user@host]`（生成板端 `~/max_robot/env_mid70.sh` 与最高优先级 `install_runtime` overlay）

- [x] **Step 1: 编写 `test_save_map_cli.py` 失败测试**
- [x] **Step 2: 运行测试验证失败 (RED)**
- [x] **Step 3: 实现 `save_map_cli.py`、注册 `setup.py`、编写 `tools/sync_board_runtime.sh` 并校验 `bash -n`、同步更新 `HANDOFF.md` 与 `docs/navigation-flow.md`**
- [x] **Step 4: 重新编译 `robot_bringup`、`robot_control`、`robot_remote` 并运行全量 `pytest` + `flutter test` 验证全部通过**
