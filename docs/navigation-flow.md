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

## 4. 板端真实导航可拆成两个 launch

现在支持先启动硬件，再单独启动重定位/导航：

```text
robot_bringup/mid70_hardware.launch.py
  → MID-70、IMU 输入、底盘串口

robot_nav/relocalization.launch.py
  → 静态 TF、点云投影、Zhao-LIO 先验地图重定位、Nav2 安全闸门
```

硬件 launch 不启动 Zhao-LIO、Nav2 或定位逻辑；重定位 launch 不重复打开雷达和底盘串口。

兼容旧流程时仍可启动：

```bash
ros2 launch robot_nav real_navigation.launch.py ...
```

### 4.1 先启动硬件

```bash
ros2 launch robot_bringup mid70_hardware.launch.py \
  driver_config:=~/max_robot/config/mid70.runtime.json
```

### 4.2 再启动重定位/导航

```bash
ros2 launch robot_nav relocalization.launch.py \
  map:=~/max_robot/maps/bag_mid70_20261116_195353/map.yaml \
  backend_map_path:=~/max_robot/maps/bag_mid70_20261116_195353 \
  calibration_file:=~/max_robot/config/extrinsics_valid.yaml \
  processing_config:=~/max_robot/ros_ws/install_mid70/share/robot_bringup/config/zhao_lio.yaml \
  backend_config:=~/max_robot/ros_ws/install_mid70/share/zhao_lio_ros2/config/backend.yaml
```

重定位默认从 `INITIALIZING/LOST` 开始。若自动 ScanContext 匹配不稳定，可在 RViz 的
`2D Pose Estimate` 工具中用 `map` 坐标系给出可信初始位姿；后端订阅 `/initialpose`，
会把该位姿作为当前 odom 帧的初值并重新执行 3D 点云匹配。只有后端进入 `NORMAL` 或
`OBS_DEGRADED` 且 `/localization_gate/status` 的 `nav_ready=true` 后，才允许发布导航目标。

`real_navigation.launch.py` 是兼容总入口，内部依次包含硬件、处理和导航：

```text
real_navigation.launch.py
├── robot_bringup/mid70.launch.py
├── robot_bringup/processing.launch.py
└── robot_nav/nav2.launch.py
```

### 4.1 `mid70.launch.py`：输入和底盘

启动：

- Livox MID-70 驱动；
- `robot_input`，发布 `/input/lidar`、`/input/imu`；
- `robot_bridge`，连接底盘串口；
- `robot_remote`；
- 速度输出接到 `/cmd_vel`，但后面还会经过安全闸门。

该入口必须使用一个真实的 `broadcast_code`，不能使用 `REPLACE_WITH_MID70_CODE` 或自动发现配置。

### 4.2 `processing.launch.py`：实时 LIO 和 3D 重定位

启动 Zhao-LIO 节点，输入：

```text
/input/lidar
/input/imu
```

运行模式：

```text
backend.mode = localization
backend.map_path = <3D 先验地图目录>
```

处理结果：

```text
MID-70 + IMU
  → Zhao-LIO 前端
  → 3D 先验地图匹配
  → /zhao_lio/backend/state
  → map/lio_odom 相关 TF
```

实机入口还会发布必要的静态 TF（`base_footprint → base_link → imu_link → mid70_link`），
并把 `/input/lidar` 投影为 `/scan`，供 Nav2 局部代价地图做障碍物清除和避障；这两个节点
不参与定位，只是坐标和规划输入适配。

外参文件必须包含 `calibration.valid: true`。当前测试用候选外参只能做静态重定位验证，未确认实车安装外参前不要让底盘运动。

### 4.3 `nav2.launch.py`：2D 规划和安全闸门

`real_navigation.launch.py` 固定传入：

```text
localizer = backend3d
safety_gate = true
localization_state_topic = /zhao_lio/backend/state
launch_rviz = false
```

Nav2 使用 `map.yaml` 生成 2D 规划地图，但不使用它做定位：

```text
map.yaml/map.pgm
  → map_server
  → global/local costmap
  → planner/controller
```

安全流程：

```text
初始状态 LOST
  → localization_gate 输出零速度
  → 等待 Zhao-LIO 3D 重定位成功
  → 状态 NORMAL
  → 启动 Nav2 lifecycle
  → 允许规划结果经过 gate 输出到 /cmd_vel
```

定位丢失时：

```text
NORMAL → SUSPECT/LOST
  → 暂停 Nav2
  → localization_gate 继续输出零速度
```

### 4.4 `robot_control`：局部路径和开环速度控制

默认 `enable_custom_control:=true` 时，总入口还会启动两个节点：

```text
/goal_pose
  → compute_path_to_goal.py
  → Nav2 ComputePathToPose / NavFn
  → /planning/global_path
  → local_path_controller.py
  → /planning/local_path
  → /planning/reference_state
  → /localization_gate/input_cmd_vel
  → localization_gate
  → /cmd_vel
```

两级规划职责固定如下：

- **全局路径**：Nav2 `planner_server` 读取 `map.yaml` 对应的 PGM，使用 `NavfnPlanner` 搜索从当前 `map → base_footprint` 位姿到 `/goal_pose` 的路径，并发布 `/planning/global_path`。
- **局部路径**：`robot_control` 把 MID-70 点云投影的 `/scan` 变换到 `base_footprint`，建立约 `5 cm` 分辨率的滚动局部栅格，膨胀机器人半径和安全余量后用局部 A* 绕开障碍。
- **轨迹处理**：局部 A* 路径只取前方约 `3 m`，用三阶 Catmull-Rom 平滑；控制器丢弃路径尾部，不直接跟踪全局路径的远端点。
- **速度参考**：根据前视点横向误差计算曲率，再按目标距离、角速度上限和线/角加速度限制生成 `v、w、a`，发布到 `/planning/reference_state`。
- **底盘执行**：`robot_bridge` 是唯一的 `cmd_vel → u` 映射边界，保留查表、加速度/jerk 平滑；本入口关闭底盘里的里程计线速度自适应和角速度 PI，避免和上层控制重复闭环。

本方案的 `/cmd_vel` 是开环速度参考：实际轮速由底盘现有速度映射执行，不把底盘反馈再接回本层速度控制器。`/processing/odometry` 仅用于当前速度显示和 Zhao-LIO/TF 链路，不替代 Zhao-LIO 后端定位。

控制节点发布以下调试话题：

```text
/planning/local_path       # base_footprint 坐标系下的局部路径
/planning/local_costmap    # 局部障碍栅格
/planning/reference_state  # [v, w, a, curvature, v_current, w_current]
```

在 `enable_custom_control:=true` 时，不要同时向 Nav2 `NavigateToPose` 发送任务；目标点只通过 RViz 的 `2D Goal Pose` 发布到 `/goal_pose`，由全局规划桥接节点生成路径。否则 Nav2 自带 controller 也可能向安全闸门输入速度，和 `robot_control` 产生竞争。

## 5. 板端当前实际启动命令

目标板 `sunrise@192.168.10.42`：

```bash
source /opt/ros/humble/setup.bash
source ~/max_robot/ros_ws/install_mid70/setup.bash
export ROS_DOMAIN_ID=186
export ROS_LOCALHOST_ONLY=0

ALLOW_CANDIDATE_EXTRINSICS=1 \
DRIVER_CONFIG=~/max_robot/config/mid70.runtime.json \
~/max_robot/test_relocat.sh
```

脚本最后只执行一个：

```bash
ros2 launch robot_nav real_navigation.launch.py \
  map:=/home/sunrise/max_robot/maps/bag_mid70_20261116_195353/map.yaml \
  backend_map_path:=/home/sunrise/max_robot/maps/bag_mid70_20261116_195353 \
  calibration_file:=/home/sunrise/max_robot/config/extrinsics_valid.yaml \
  driver_config:=/home/sunrise/max_robot/config/mid70.runtime.json \
  launch_rviz:=false
```

若只检查全局规划，不启动自定义局部控制，可显式使用：

```bash
ros2 launch robot_nav real_navigation.launch.py \
  enable_custom_control:=false \
  launch_rviz:=false \
  map:=/home/sunrise/max_robot/maps/bag_mid70_20261116_195353/map.yaml \
  backend_map_path:=/home/sunrise/max_robot/maps/bag_mid70_20261116_195353 \
  calibration_file:=/home/sunrise/max_robot/config/extrinsics_valid.yaml \
  driver_config:=/home/sunrise/max_robot/config/mid70.runtime.json
```

板端无头运行，本地电脑只做可视化：

```bash
source /opt/ros/humble/setup.bash
source /home/lsy/cs_project/robot/ros_ws/install/setup.bash
export ROS_DOMAIN_ID=186
export ROS_LOCALHOST_ONLY=0

rviz2 -d /home/lsy/cs_project/robot/ros_ws/install/robot_nav/share/robot_nav/config/nav2_live_map.rviz
```

## 6. 观察顺序

先看重定位状态，不发 goal：

```bash
ros2 topic echo /zhao_lio/backend/state
ros2 topic echo /localization_gate/status
```

确认以下状态持续正常后，才考虑近距离目标点：

```text
state: NORMAL
localized: true
nav_ready: true
```

本次静态重定位测试期间：

- 保持急停；
- 不点击 RViz `2D Goal Pose`；
- 不手动发布 `/goal_pose`；
- 不用候选外参做真实运动验收。
