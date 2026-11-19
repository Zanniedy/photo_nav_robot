# 本机 zhao_lio 处理层

## 当前决定

主算法使用 `/home/lsy/cs_project/liop/zhao_lio` 的当前源码，而不是新选 FAST-LIO 或另外重写 LIO。

```text
MID-70 CustomMsg → robot_input → /input/lidar (PointCloud2) ┐
底盘 IMU → robot_bridge → robot_input → /input/imu         ├→ zhao_lio
                                                        └→ /processing/odometry
                                                             ↓ 后续适配
                                                        planning / remote
```

源码复制到 `ros_ws/src/processing/zhao_lio/`，包含 `zhao_lio_core`、`zhao_lio_backend`、`zhao_lio_ros2`。来源工作区保持不变，来源提交和复制时哈希在 `SOURCE.md` / `SOURCE.sha256`；核心估计器和后端没有修改。

**样机未上电，本轮不运行实物调试、不采集机器人数据、不启动算法节点试车。** 只准备源码、参数、输入契约和编译测试。

## 已对齐的接口

- 雷达：`/input/lidar`，x/y/z 为 float32，timestamp 为 float64 绝对秒；匹配算法现有 `scan_from_pointcloud2()`。每点 32 字节，timestamp 位于偏移 24，保留双精度字段对齐。
- IMU：`/input/imu`，角速度 rad/s、含重力加速度 m/s²。配置 `acc_norm=gravity_norm=9.81`，缩放为 1，不错误地再乘一次 9.81。
- 输出：原 `/zhao_lio/odom` 映射到 `/processing/odometry`；姿态代表 IMU，`child_frame_id=imu_link`，不是未经转换的底盘中心。
- 输出世界系为 `lio_odom`；`/processing/path` 和 `/processing/cloud_world` 保留检查入口。
- 新增 `publish_tf` 封装参数；项目入口强制 false，不争抢旧导航 TF。没有接入地图后端、导航、控制或远程执行。
- 后端 `backend.mode=''`，地图保存目录为空，轨迹文件输出关闭；复制代码不自动写入原算法地图目录。

## 外参门禁

`robot_bringup/config/extrinsics.example.yaml` 仍是 `valid: false`，不代表零外参成立。

处理入口只接受 `mid70_link → imu_link` 的变换，约定：

```text
p_imu = R_imu_lidar * p_lidar + t_imu_lidar
```

入口检查 valid、frame、方向约定、有限数值和单位四元数，再转换成算法的行优先 `extrinsic_R` 和 `extrinsic_T`。实际标定尚未进行，不要为了让程序启动就把 valid 改成 true。

## 仅编译

在干净的系统 Python/ROS 环境中：

```bash
source /opt/ros/humble/setup.bash
cd ros_ws
colcon --log-base log_mid70 build --build-base build_mid70 --install-base install_mid70 \
  --packages-up-to robot_bringup zhao_lio_ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3
```

算法通过标准 PointCloud2 接入，不要求 driver2 CustomMsg。构建时出现 `livox_ros_driver2 not found: only PointCloud2 input is available` 是这条输入路线的预期提示，不需要为了消除此提示安装错误代际的硬件驱动。

未来具备数据与有效标定后才使用的入口：

```bash
ros2 launch robot_bringup processing.launch.py enabled:=true \
  calibration_file:=/absolute/path/to/calibrated_extrinsics.yaml
```

默认 `enabled=false`，不会创建算法节点。此入口不启动任何硬件，输入需由独立采集或离线回放提供；当前不执行这条启用命令。

## 尚未验收

- 底盘 IMU 的实际延迟、丢样、采样频率和噪声参数。
- MID-70 到主机时钟的残余偏差和长期漂移。
- LiDAR–IMU 外参、IMU 到车体的安装关系。
- 旧实验记录里原速 ROS 路径精度退化的问题。来源封装仍使用默认 SensorDataQoS 和回调内计算；仅接入标准话题没有解决接收队列/调度风险。
- X5 全负载实时性、定位健康判定、地图重定位、导航和任务执行。

因此该分支是结构和接口可编译的样板，不是已完成同步、标定或导航验收的实车版本。
