# MID-70 分层架构

## 边界

```text
数据流：硬件 → input → processing → planning → 执行适配 → 底盘
调用流：remote / application → 任务接口 → planning
反馈流：input / processing / planning 状态 → application / remote
共享层：interfaces
编排层：bringup
```

这次先整理包的归属和稳定接口，不在同一轮重写已有算法或业务。`input/robot_bridge` 兼有串口输入和原有底盘输出职责；未来拆执行适配时仍以它作为硬件边界，不让 remote 直接写串口。

| 层 | 当前内容 | 后续职责 |
|---|---|---|
| input | robot_bridge、robot_input、驱动 | 采集、统一时基、数据检查，不负责定位或规划 |
| processing | zhao_lio、person_locator | zhao_lio 为当前唯一定位后端；感知模块独立保留 |
| planning | robot_nav、robot_control、robot_topo_planner | PGM 全局规划、点云局部规划、速度参考和任务执行；robot_nav 旧混合实现暂保留 |
| remote | robot_remote | 外部任务接入、回执、状态；后续接 HTTP/MQTT 等传输 |
| application | web、led_display | 网页、语音、巡逻/人员交互 |
| interfaces | robot_interfaces | 跨层消息、服务、动作契约 |
| bringup | robot_bringup、photo_nav_description | launch、配置、描述和仿真 |
| legacy | task、utils | 历史试验，COLCON_IGNORE 隔离 |
| 3rdparty | 原第三方库 | 不改 Git 子模块位置，不与驱动适配代码混合 |

## 接口

机器可读的预留契约位于 `ros_ws/src/bringup/robot_bringup/config/contracts.yaml`。

| 接口 | 类型 | 本轮状态 |
|---|---|---|
| `/input/imu` | sensor_msgs/Imu | 已实现，保留 IMU 坐标系与测量值 |
| `/input/lidar` | sensor_msgs/PointCloud2 | 已实现，包含逐点时间 |
| `/input/status` | diagnostic_msgs/DiagnosticArray | 已实现，不把近似同步标成硬件同步 |
| `/input/reset_time` | std_srvs/Trigger | 已实现；使用前停止下游，之后重置估计器 |
| `/processing/odometry` | nav_msgs/Odometry | `real_navigation.launch.py` 中由 Zhao-LIO 前端输出，作为 Nav2 里程计输入 |
| `/processing/status` | diagnostic_msgs/DiagnosticArray | 预留 |
| `/planning/navigate_to_pose` | nav2_msgs/NavigateToPose | 预留，不自动映射到已有 Nav2 |
| `/planning/path` | nav_msgs/Path | 预留 |
| `/planning/status` | diagnostic_msgs/DiagnosticArray | 预留 |
| `/remote/submit_task` | robot_interfaces/SubmitTask | 已有拒绝型骨架，未连接任务后端 |
| `/remote/status` | diagnostic_msgs/DiagnosticArray | 已实现，明确未配置 |

## Remote 契约

请求：`request_id`、`task_type`（goto / patrol / cancel）、`target`、`parameters_json`。
响应：`accepted`、`task_id`、`reason`。

当前所有请求都返回 `accepted=false`，合法请求返回 `not_configured`。不发布 `/cmd_vel`，不调用旧任务 API，不访问外部网络。`cancel` 也不是已接通的急停，不能用它替代现有急停。

后续接真实任务后端时必须补齐：鉴权、请求幂等、任务持久状态、超时/取消、定位健康门禁、速度限制。只有后端真正接受任务才允许 `accepted=true`。ROS 服务不是公网接口，后续传输层应终止在经过鉴权的适配器，不直接暴露 DDS。

```bash
ros2 service call /remote/submit_task robot_interfaces/srv/SubmitTask \
  "{request_id: demo-1, task_type: goto, target: room-a, parameters_json: '{}'}"
```

## 目录迁移

旧 `ros_ws/src/<包>` → 新 `ros_ws/src/<层>/<包>`；本轮保留所有原有修改和未跟踪文件，不做提交、重置或清理。

| 旧包 | 新层 |
|---|---|
| robot_bridge | input |
| person_locator | processing |
| robot_nav、robot_topo_planner | planning |
| web、led_display | application |
| robot_interfaces | interfaces |
| photo_nav_description | bringup |
| task、utils | legacy |
| sllidar_ros2 | input/drivers |

`HANDOFF.md` 顶部维护当前运行事实，后半部分保留历史路径和实验记录，不批量重写实验日志。活跃源码、Web service、脚本和包内使用说明已更新路径。旧 `build/install/log` 留在原处；新构建使用 `build_mid70/install_mid70/log_mid70`，避免 CMake 缓存指向搬迁前源码。

迁移到机器人时：

1. 先确认现场安全，停止旧自主任务和自启服务，备份远端源码与配置。
2. 审核 `rsync.sh` 的目标及 `--delete` 行为；明确设置 `CONFIRM_LAYOUT_MIGRATION=1` 才能运行。
3. 重新构建到 `install_mid70`，不要继续 source 旧安装空间。
4. 如仍使用旧 Web 业务，重新安装 `ros_ws/src/application/web/max_nav_robot.service`；不能直接恢复旧配置的自动导航来测试 MID-70。
5. MID-70 联调从专用 `robot_bringup` 入口开始，不重复启动底盘串口节点。

仓库根目录暂保留 `HANDOFF.md`、部署脚本和实验目录；本轮不移动私人环境、图片或修改第三方库内部。
