# MID-70 导航实际流程

本文只描述当前 `mid70` 分支已经接通或验证过的链路。目录中的 `build_*`、`install_*`、`log_*` 和 `experiments/` 是构建/实验产物，不是新的源码入口。

## 1. 本机目录分工

```text
robot/
├── ros_ws/src/                  活跃源码，唯一维护入口
│   ├── input/                   MID-70 驱动、输入适配、底盘桥
│   ├── processing/              Zhao-LIO、点云、3D→2D 地图
│   ├── planning/                robot_nav、robot_control、Nav2 规划与控制
│   ├── bringup/                 真机/仿真 launch 和配置
│   ├── interfaces/              ROS 消息、服务、动作
│   ├── remote/                  远程任务接口
│   ├── application/             Web、显示等业务
│   ├── legacy/                  历史代码，不作为当前入口
│   └── 3rdparty/                第三方依赖
├── experiments/                 bag、3D 地图包、2D 地图和回放结果
├── docs/                        架构、验证和运行流程
├── tools/                       部署、地图处理、板端测试脚本
├── ros_ws/build_mid70/          本机/板端新构建缓存
├── ros_ws/install_mid70/        板端 ARM64 安装空间
├── ros_ws/build/                旧或普通构建缓存，不作为板端部署入口
└── ros_ws/install/              本机 ROS 2 安装空间，用于 RViz/回放验证
```

不要把 `zhao_lio_x5/` 顶层副本当作当前 ROS 工作空间入口；当前活跃 ROS 源码在 `ros_ws/src/processing/zhao_lio/`。

## 2. 离线生成先验地图

输入是已经录制的 bag：

```text
MID-70 bag
  → 预处理/回放
  → Zhao-LIO 前端
  → 优化点云
  → OctoMap
  → 2D OccupancyGrid
```

统一回放入口：

```bash
source /opt/ros/humble/setup.bash
source install_zhao_lio_x5/setup.bash
source ros_ws/install/setup.bash
export ROS_DOMAIN_ID=186
export ROS_LOCALHOST_ONLY=1

ros2 launch robot_nav mapconversion_replay.launch.py \
  bag:=/home/lsy/cs_project/robot/experiments/mid70_bag_20261116_195353 \
  rviz:=true rate:=1.0 resolution:=0.10 \
  max_range:=20.0 max_update_range:=8.0
```

该 launch 内部启动：

- 回放预处理和 Zhao-LIO 建图分支；
- `pointcloud_octomap_bridge`，把优化点云转为 `/octomap_binary`；
- `mapconversion`，发布 `/mapUGV`；
- 可选 RViz2。

当前已生成并部署的地图：

```text
experiments/mapconversion_bag_mid70_20261116_195353_0p10/map.yaml
experiments/mapconversion_bag_mid70_20261116_195353_0p10/map.pgm
experiments/zhao_lio_map_preprocessed_mid70_20261116_195353/
├── keyframes.txt
├── clouds.bin
├── map.pcd
├── trajectory.tum
└── optimized_trajectory.tum
```

其中：

- `map.yaml + map.pgm` 只给 Nav2 做 2D 规划代价地图；
- `keyframes.txt + clouds.bin + map.pcd` 给 Zhao-LIO 3D 后端做 ScanContext/点到面重定位；
- 2D 地图不负责真实定位。

## 3. 本机只验证规划，不驱动底盘

回放和 Nav2 规划验证使用一个组合 launch：

```bash
source /opt/ros/humble/setup.bash
source install_zhao_lio_x5/setup.bash
source ros_ws/install/setup.bash
export ROS_DOMAIN_ID=186
export ROS_LOCALHOST_ONLY=1

ros2 launch robot_nav live_nav2_replay.launch.py \
  bag:=/home/lsy/cs_project/robot/experiments/mid70_bag_20261116_195353 \
  rviz:=true rate:=1.0 resolution:=0.10
```

它内部包含：

```text
mapconversion_replay.launch.py
  → 实时 /mapUGV
  → planner_server
  → compute_path_to_goal.py
  → 本机 RViz2
```

该验证入口不启动真实底盘控制，不发布真实 `/cmd_vel`。RViz 中的目标点只用于验证全局规划路径。

## 4. 板端真实运行三层同源架构与双链路点云分工

现在底层拆为常驻硬件底座与互斥业务会话，笔记本+板载调试与最终手机网关启动 100% 共用第 1、2 层及 `robot_control` 控制栈，最后仅替换第 3 层顶层入口：

```text
第 1 层（常驻硬件底座）：robot_bringup/mid70_hardware.launch.py
  → MID-70、IMU 输入、底盘串口（关闭底层重复闭环 cmd_wz_closed_loop=false, cmd_vx_adapt=false）
  → 单根静态 TF (imu_link→base_link→base_footprint, imu_link→mid70_link)
  → 原始 /input/lidar 外参调平去地面投影 /scan (pointcloud_to_laserscan_direct.py)

第 2 层（互斥会话，include_base_support:=false，不重开硬件或静态 TF）：
  • 建图：robot_remote/mapping_session.launch.py → Zhao-LIO mapping + map_3d_to_2d
  • 导航：robot_nav/relocalization.launch.py（robot_remote/nav_session.launch.py 直接复用它）
      → Zhao-LIO 先验地图重定位与局部地图维护 + 精简 Nav2 (planner_only:=true) + localization_gate + robot_control

第 3 层（顶层入口二选一互斥）：
  • 笔记本+板载测试：SSH 终端 1 起 mid70_hardware.launch.py，终端 2 起 mapping_session 或 relocalization
  • 最终手机启动：robot_remote/mobile_gateway.launch.py（内置 Include mid70_hardware + :8765 网关自动托管第 2 层）
```

### 4.1 传感器点云双链路硬性边界

1. **所有涉及定位与地图维护的环节统一使用 `zhao_lio` 处理后点云**（IMU 运动去畸变 + ESKF 状态对齐）：
   - 前端紧耦合里程计（`/processing/odometry`）；
   - 3D 先验地图重定位（Home/`/initialpose` 局部 `2.5 m` 精配准 → 未达标同一关键帧自动回退全局 ScanContext + 多候选点到面 ICP）；
   - 6-DoF 扫描到地图跟踪与 `map → lio_odom` TF；
   - 初始定位通过且定位良好门控下的 **`map.pcd` 与 `map.pgm` 局部增量更新**（`Backend::LocalMapUpdater`）。
2. **局部实时避障保持使用原始 `/input/lidar` 点云**：
   - `pointcloud_to_laserscan_direct.py` 零拷贝读取 `/input/lidar`，直接乘外参旋转平移调平至 `base_link`，截取 `z ∈ [0.18, 1.40] m` 去除地面与高处回波后向量化生成 `/scan`（`< 5 ms`），供 `local_path_controller.py` 低延迟响应突发动态障碍。

### 4.2 3D 重定位（兼容局部布局改变）与局部地图增量更新

`zhao_lio` 后端运行于 `backend.mode = localization`，加载 `~/max_robot/maps/<map_name>/`（优先读取更新后的 `map.pcd` 构建 `prior_map_`，同时加载 `keyframes.txt`、`clouds.bin` 与 `map.yaml`/`map.pgm`）：

- **抗布局变化重定位门限（`zhao_lio_ros2/config/backend.yaml`）**：
  - 全局自动重定位要求：`inlier_ratio ≥ 0.34`、`map_overlap ≥ 0.65`、立面内点 `wall_inliers ≥ 75`（`wall_inlier_ratio ≥ 0.12`）、`rmse ≤ 0.075 m`、`sc_dist ≤ 0.42`、前两名区分度 `≥ 0.05`，连续 `2` 个关键帧确认（静止态间隔 `1.0 s`），可容忍初始点周边约 **35%–48% 家具/杂物变化**，同时拒绝异房间与纯地面伪匹配。
  - Home / `/initialpose` 人工初值配准要求：结果距初值 `≤ 2.5 m` 且 `manual_min_map_overlap ≥ 0.52`；若机器人在非 Home 位置启动或周边大改导致初值配准未过，**同一关键帧内立即自动回退全局 ScanContext 搜索**。
- **定位良好门控下的局部增量更新（`Backend::LocalMapUpdater`）**：
  - **门控条件**：`ever_trusted == true`、状态 `NORMAL`、`recent_conflicts == 0`、`degenerate_rank == 6`，且当前帧 `inlier_ratio ≥ 0.36`、`rmse ≤ 0.065 m`。
  - **防坡度漂移与防行人污染**：使用相对当前关键帧高度 `z_rel = p_map.z - kf_z ∈ [0.18, 1.40] m`；在半径 `4.5 m` 内需 **`≥ 2` 个高质量关键帧重复命中**才写入新增静态障碍（`0.10 m` 3D 体素 + `0.05 m` PGM 像素），单帧走过的行人自动过滤；射线穿透原占用区且不在命中点 `3×3` 邻域保护圈内时递减得分，连续 **`≥ 2` 个关键帧穿透**才擦除移走的旧障碍。
  - **热重载闭环**：每 `12.0 s` 通过 `.tmp` + `rename` 原子落盘 `map.pcd` 与 `map.pgm`；`compute_path_to_goal.py` 每 `4.0 s` 检测 `map.pgm` 更新并调用 `/map_server/load_map` 刷新 Nav2 全局规划图；`mobile_gateway` 同步向在线手机推送最新压缩底图。

### 4.3 `nav2.launch.py` 与零延迟安全闸门 `localization_gate`

`relocalization.launch.py` 向 `nav2.launch.py` 固定传入 `planner_only:=true`（仅启动 `map_server`、`planner_server` 与 `localization_gate`，不启动 Nav2 自带 controller/bt_navigator 以免与 `robot_control` 抢占速度）：

```text
/zhao_lio/backend/state (TRANSIENT_LOCAL, 如 "NORMAL trusted" / "INITIALIZING untrusted")
  → localization_gate_node.py
      • 未定位或失锁：拒绝透传，若此前有运动指令则单次补发零速刹停并暂停 Nav2
      • localized && nav_ready：在订阅回调内零延迟同步透传 /localization_gate/input_cmd_vel → /cmd_vel
      • 空闲无指令时不刷 20 Hz 零速，避免打断平滑控制或抢占手机摇杆；活动指令断流超 0.6 s 单次刹停
```

### 4.4 `robot_control`：平顺贴线、死区原地转向与主动绕障/超时重规划

```text
/goal_pose (RViz 2D Goal Pose 或手机单点/巡逻/返航)
  → compute_path_to_goal.py (同时订阅 /planning/replan 与监控 map.pgm 热更新)
  → Nav2 ComputePathToPose / NavFn
  → /planning/global_path
  → local_path_controller.py
  → /planning/local_path + /planning/local_costmap + /planning/reference_state
  → /localization_gate/input_cmd_vel → localization_gate → /cmd_vel → robot_bridge
```

核心控制策略（`ros_ws/src/planning/control/config/control.yaml`）：
- **无障直跟全局路径**：前方 `3.0 m` 全局路径段在膨胀局部栅格中无碰撞时直接平滑跟踪，严格贴合 `/planning/global_path`。
- **底盘死区对齐与滞回原地转向**：对齐 `robot_bridge` 静止转向死区（`0.45 rad/s`）与最低线速档（`0.144 m/s`）；航向误差 `|err| > 0.55 rad` 时进入 `vx = 0, |wz| ≥ 0.50 rad/s` 原地掉头，`< 0.20 rad` 退出并按 `min_moving_speed = 0.15 m/s` 平顺巡航；到点或空闲时保持静默。
- **遇障主动绕路 + `1.5 s` 超时紧凑通行与全局重规划**：原路径受阻时自动搜索障碍后方最远 `4.5 m` 回归点及法向左右偏移点（`±0.30..±2.20 m`），用有界单目标 A* 与整数 BFS 兜底主动绕行；若常规膨胀余量受阻满 `detour_timeout = 1.5 s`，立即发布 `/planning/replan` 请求全局重规划，并切换紧凑安全余量（`tight_obstacle_margin = 0.02 m`，限速 `0.20 m/s`）贴边通过；仅当彻底封死超过 `blocked_timeout = 14.0 s` 才终止目标并刹停。

## 5. 板端同步与实际启动命令

### 5.1 本机一键同步到 RDK X5 板端

```bash
# 自动同步活跃源码、配置、Max_robot.apk 以及 install_cross_arm64/ 预编译 ARM64 C++ 产物，并构建 install_runtime + env_mid70.sh
bash /home/lsy/cs_project/robot/tools/sync_board_runtime.sh sunrise@192.168.10.42
# 若使用手机热点/WiFi，将目标替换为板端当前局域网 IP，例如 sunrise@10.178.114.227
```

### 5.2 方式 A（手机启动总入口：建图 → 标点 → 初始化 → 巡逻）

```bash
ssh sunrise@192.168.10.42
source ~/max_robot/env_mid70.sh
ros2 launch robot_remote mobile_gateway.launch.py \
  driver_config:=~/max_robot/config/mid70.runtime.json \
  calibration_file:=~/max_robot/config/extrinsics_valid.yaml
```

手机连接同一局域网后打开 `Max_robot` App 连接 `<板端IP>:8765` 即可闭环执行建图、标点/设 Home、保存地图、重定位初始化、单点/循环巡逻、暂停摇杆接管与一键返航。

### 5.3 方式 B（笔记本 + 板载分终端调试入口，与方式 A 互斥）

```bash
# 板端终端 1：常驻硬件底座
source ~/max_robot/env_mid70.sh
ros2 launch robot_bringup mid70_hardware.launch.py \
  driver_config:=~/max_robot/config/mid70.runtime.json \
  calibration_file:=~/max_robot/config/extrinsics_valid.yaml

# 板端终端 2：启动 3D 重定位与导航（传入真实存在的地图包目录，勿误加 /lio）
source ~/max_robot/env_mid70.sh
ros2 launch robot_nav relocalization.launch.py \
  map:=~/max_robot/maps/bag_mid70_20261116_195353/map.yaml \
  backend_map_path:=~/max_robot/maps/bag_mid70_20261116_195353 \
  calibration_file:=~/max_robot/config/extrinsics_valid.yaml
```

### 5.4 本机 RViz2 旁路可视化（方式 A / B 均可随时接入）

```bash
env -i HOME="$HOME" USER="$USER" PATH="/usr/bin:/bin" DISPLAY="$DISPLAY" XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}" bash -c '
  source /opt/ros/humble/setup.bash
  source /home/lsy/cs_project/robot/ros_ws/install/setup.bash
  export ROS_DOMAIN_ID=186
  export ROS_LOCALHOST_ONLY=0
  rviz2 -d /home/lsy/cs_project/robot/ros_ws/src/planning/robot_nav/config/nav2_live_map.rviz
'
```

## 6. 状态观察与排障要点

```bash
ros2 topic echo /zhao_lio/backend/state
ros2 topic echo /localization_gate/status
```

- 看到中文重定位通过日志且 `/zhao_lio/backend/state` 为 `NORMAL trusted`、`/localization_gate/status` 中 `localized: true` 且 `nav_ready: true` 后，方可下发导航或巡逻任务。
- 若 RViz 报 `Message Filter dropping message: frame 'base_link'`，优先检查 `zhao_lio_node` 是否因 `backend_map_path` 目录路径填错而提前退出。
- 实车运动前确认车体物理急停旋钮已释放，且实体航模遥控器拨杆位于上位机串口控制档位。
