# MID-70 + 底盘 IMU 输入样板

## 范围

IMU 就是底盘 MCU 上报的 IMU，不另接模块。输入节点不改变加速度/角速度、不使用固件欧拉角替代原始 IMU、不发布外参 TF、不启动定位或导航。下游算法已明确为本机 zhao_lio，独立入口见 `zhao-lio-integration.md`，默认关闭。

样机尚未上电：下方硬件接线、采集和启动命令仅为未来使用说明，本轮不执行实物调试。

该样板是软件近似时间对齐，不是硬件同步，也没有完成时间偏差或外参标定。不能仅凭数据流通或诊断无错误让机器人自主运行。

## 时间语义

### IMU

现有协议上报 `Acc[3]`（m/s²，含重力）和 `Gyro[3]`（°/s），没有采样时钟或帧序号。`robot_bridge` 维持原单位转换与默认五帧平均逻辑（协议名义 1kHz → 名义 200Hz，实际频率仍需测量）。

本轮将主机时间采集前移到串口数据回调，时间随字节块入队；不再在 RX 工作线程出队之后才打戳。仍按现有批内间隔估算和平均窗口中心补偿生成 `/robot/imu`。这降低了工作队列等待带来的时间偏差，但没有消除串口/USB/驱动缓存、批边界、采样抖动和主机时钟调整误差。

输入层默认 `imu_time_mode=preserve`：

```text
输出采样时间 = /robot/imu.header.stamp + imu_time_offset_sec
```

不使用中转回调的当前时刻覆盖 IMU 采样时间。单个聚合消息只携带一个估计采样时刻，不声称能还原每个 MCU 样本的真实时间。

### MID-70

实物模式接收 `livox_interfaces/msg/CustomMsg`，使用 `timebase` 和每点 `offset_time`。默认 `host_anchor` 在第一帧建立固定偏移：

```text
anchor = 第一帧主机接收时刻 - 第一帧最大逐点偏移 - 第一帧 timebase
输出首点时间 = 本帧 timebase + anchor + lidar_time_offset_sec
输出逐点时间 = 输出首点时间 + offset_time
```

锚点只建立一次，因此后续接收抖动不会每帧改写传感器内部时间间隔。代价是首帧接收延迟被吸收到锚点中，设备与主机的时钟频率偏差仍会积累；本轮不估计频率漂移，也不自动重锚。未来若驱动已经输出经验证的主机时基，可配置 `lidar_time_mode=preserve`。

这里的接收时刻是输入节点回调入口，仍含驱动组帧、DDS 和执行器排队延迟，不能宣称为网口首包接收时刻。2026-11-14 X5 冒烟发现原 Python CustomPoint 对象反序列化与逐点转换阻塞 IMU 和雷达回调，导致过期拒绝。官方 `livox_interfaces/msg/CustomMsg` 路线现改为原始 CDR 订阅、NumPy 批量转换与标准 PointCloud2 CDR 发布，检查封装、长度、点数、有限数、逐点时间和 frame；其他消息类型仍走原解码路径。输入支持标准大/小端 CDR，输出固定小端；不接受未知封装格式，输出已用 ROS 标准反序列化和跨进程订阅测试核对。时间门限和外参门禁不变。此优化不代表已验收同步、标定或整栈实时性，实测记录见 `experiments/mid70_nav_x5_20261114_1355/README.md`。

### 输出点云字段

| 字段 | 类型 | 语义 |
|---|---|---|
| x/y/z | float32 | 雷达坐标系米，不应用未标定外参 |
| intensity | float32 | Livox reflectivity |
| offset_time | uint32 | 相对本帧首点的纳秒偏移 |
| timestamp | float64 | 主机时基的逐点绝对秒 |
| tag/line | uint8 | 原始标记和线号 |

`header.stamp` 为首点时间，`frame_id=mid70_link`。绝对秒 float64 有浮点精度限制；精确重建时优先使用整型 header + offset_time。接其他 LIO 前必须确认其 PointCloud2 字段、单位、首尾时刻约定，不能仅修改 topic 名。

样板还接受严格约定的 PointCloud2：必须含 x/y/z 和 UINT32 `offset_time`（纳秒）；不会猜测任意驱动的 `time/t/timestamp` 单位。

### 检查与重置

- 拒绝缺失、重复、倒退、过旧或过度超前的时间戳；拒绝非有限数、错误 frame、过长扫描和超限点数。
- 使用主机时钟与 monotonic 间隔差监测明显跳变；检测到跳变后锁定该流，必须显式重置。它不是长期频率漂移校正。
- `/input/status` 含接收/发布/拒绝计数、原始/接收/输出时间、映射偏移、epoch。计数是本节点观测，不等于已测得驱动或 MCU 丢包。
- 数据正常也保持 WARN，说明近似同步；无数据、断流和最近一次拒绝显示 ERROR。不发伪造数据保活。
- 雷达重启或时间域改变后停止下游，调用 `/input/reset_time`，同时重置估计器，再重新采集。不要把不同 epoch 接成连续轨迹。
- 实机默认 `use_sim_time=false`，统一运行在同一台机器人主机；rosbag 回放要区分原始时间域与归一化时间域，不要把已经对齐的 `/input/*` 再喂回输入层。

## 运行

先按根 README 编译并运行无硬件示例；该构建不依赖雷达 SDK。

真实驱动构建见 `ros_ws/src/input/drivers/README.md`。将 `mid70.example.json` 复制到设备本地配置目录，填写唯一 MID-70 广播码。样例占位符会被启动检查拒绝。

已有底盘桥接运行时，不要再次打开串口：

```bash
source /opt/ros/humble/setup.bash
source ros_ws/install_mid70/setup.bash
ros2 launch robot_bringup mid70.launch.py start_lidar:=true \
  driver_config:=/absolute/path/to/mid70.json
```

该入口默认 `start_lidar=false`、`start_bridge=false`。也可以先启动自己的驱动，将单台 Livox CustomMsg 发布到 `/sensors/raw/lidar`；底盘发布 `/robot/imu`。仅使用外部驱动时仍需要构建对应的 `livox_interfaces` 消息包。

如果确认没有其他串口占用，需要由样板启动底盘桥接：

```bash
ros2 launch robot_bringup mid70.launch.py start_lidar:=true \
  driver_config:=/absolute/path/to/mid70.json \
  start_bridge:=true confirm_chassis_io:=true
```

**底盘桥接不是纯读节点：它会打开串口并周期发送控制帧。** 上述模式将速度订阅改到 `/mid70/disabled_cmd_vel`，样板不向它发布命令；这不等于硬件急停，也不阻止其他人为发布者。只能在确认现场安全后运行。原 `/robot/estop` 保留，不通过样板自动解除。

建议录制原始输入、规范化输出和状态，比较同一段数据：

```bash
ros2 bag record -o /absolute/path/to/new_bag \
  /robot/imu /sensors/raw/lidar /input/imu /input/lidar /input/status
```

也可以使用仓库中的一键录制脚本。脚本会启动 MID-70 驱动、`robot_input` 和 rosbag；如果已有 `robot_bridge` 进程则不会重复打开底盘串口。默认录制十分钟，同时保存原始上游话题和规范化输入话题，输出到 `~/mid70_bags/`。脚本会优先自动寻找机器人已有的 `mid70.device.json`，也可以通过 `MID70_DRIVER_CONFIG` 指定配置文件：

```bash
source /opt/ros/humble/setup.bash
source ros_ws/install_mid70/setup.bash
bash ros_ws/src/input/robot_input/scripts/record.sh
```

指定输出目录或录制时长：

```bash
bash ros_ws/src/input/robot_input/scripts/record.sh \
  --output /absolute/path/to/mid70_imu_01 --duration 600
```

默认模式会强制检查四个核心话题：原始 MID-70 `/sensors/raw/lidar`、原始 MCU IMU `/robot/imu`，以及规范化后的 `/input/lidar`、`/input/imu`，避免录制结果缺少 MID-70。只需要供 `zhao_lio` 回放的规范化输入时，可用 `--topic-set normalized`；只需要原始 MID-70 和 MCU 上行数据时，可用 `--topic-set raw`。脚本会等待所选核心话题出现，超时则退出并清理 rosbag 元数据。

先通过静止与低速运动数据检查时间链路，再用足够运动激励的数据标定 MID-70→IMU 外参。`extrinsics.example.yaml` 明确 `valid: false`，零位姿只是字段样板；程序不会加载它并发布假 TF。

## 测试

```bash
source /opt/ros/humble/setup.bash
source ros_ws/install_mid70/setup.bash
ROS_LOG_DIR=/tmp/robot-mid70-tests python3 -m pytest -q ros_ws/src/input/robot_input/test \
  ros_ws/src/remote/robot_remote/test ros_ws/src/bringup/robot_bringup/test
ROS_DOMAIN_ID=176 ROS_LOG_DIR=/tmp/robot-mid70-tests ROBOT_RUN_ROS_TESTS=1 \
  python3 -m pytest -q ros_ws/src/input/robot_input/test/test_ros_node.py \
  ros_ws/src/remote/robot_remote/test/test_ros_remote.py
```

ROS 测试只使用合成输入和独立 domain，不打开真实硬件。若同时运行示例，应先结束示例，避免测试共享绝对状态话题。硬件采样率、真实延迟、外参、地图定位和整机实时性仍需实物验收。
