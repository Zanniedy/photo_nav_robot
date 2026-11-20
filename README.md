# Robot · MID-70 分层样板

当前 `mid70` 分支以 **MID-70 + 底盘原有 IMU** 为输入，处理算法使用 **Zhao-LIO**：先统一输入时基和外参，再用 3D 先验地图重定位，最后由 Nav2 使用 2D 栅格地图规划。板端真机入口已经整理为单一的 `real_navigation.launch.py`，但候选外参阶段仍只做静态重定位日志测试，不作为真实运动验收。

## 目录

```text
robot/
├── docs/                         架构、接口和实验说明
├── experiments/                  历史实验与结果，不是在线程序
├── HANDOFF.md                    当前交接、启动命令、安全边界和历史记录
└── ros_ws/
    ├── src/
    │   ├── input/                硬件接入与时间适配
    │   │   ├── drivers/          Livox 驱动源码副本、旧 C1 驱动入口
    │   │   ├── robot_bridge/     底盘串口、原有控制逻辑与 IMU
    │   │   └── robot_input/      标准输入话题、时间检查、样例数据
    │   ├── processing/           zhao_lio（唯一定位后端）、person_locator
    │   ├── planning/             robot_nav、robot_control、robot_topo_planner
    │   ├── remote/               robot_remote：未来任务调用边界
    │   ├── application/          Web、语音和 LED 等业务交互
    │   ├── interfaces/           robot_interfaces：共享消息和服务
    │   ├── bringup/              robot_bringup 样板入口、描述与仿真
    │   ├── legacy/               旧 task/utils，默认不参与 colcon 构建
    │   └── 3rdparty/             既有第三方库，保留 Git 子模块路径
    ├── build_mid70/              新构建缓存，勿复用旧 build/
    └── install_mid70/            新安装空间，勿混用旧 install/
```

当前真实导航的完整入口、地图生成入口、板端启动顺序和安全闸门说明见
[MID-70 导航实际流程](docs/navigation-flow.md)。板端真实导航只启动
`robot_nav real_navigation.launch.py`，其内部包含硬件、Zhao-LIO 和 Nav2 子入口。

包名不变，`ros2 run/launch <包名>` 的包发现方式不变。旧包内部暂不大拆：例如 `robot_nav` 仍包含旧 2D LIO 和定位实现，不表示已经迁移为新的三维处理后端。

## 无硬件运行样板

ROS 2 Humble 环境中，在仓库根目录执行：

```bash
source /opt/ros/humble/setup.bash
cd ros_ws
colcon --log-base log_mid70 build --build-base build_mid70 --install-base install_mid70 \
  --packages-up-to robot_bringup \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install_mid70/setup.bash
ROS_DOMAIN_ID=176 ros2 launch robot_bringup example.launch.py
```

另一个终端使用相同安装环境与 `ROS_DOMAIN_ID=176`，查看 `/input/imu`、`/input/lidar`、`/input/status`。示例只生成合成数据，不打开串口、不连接雷达、不启动导航、不发 TF 或运动指令。不要让示例与真机输入节点运行在同一 ROS domain。

## 已实现与未实现

- 已实现：分层目录、官方旧代 Livox ROS2 驱动快照、串口接收入口时间戳、输入检查与规范化、诊断、样板启动。
- 已接入：本机 Zhao-LIO 三个源码包、3D 先验地图重定位、PGM/Nav2 全局规划、`robot_control` 局部栅格/A*/三阶平滑/开环速度控制和 `real_navigation.launch.py` 总入口；处理入口仍在未标定时拒绝启动。
- 已实现：`/remote/submit_task` 接口形状；当前始终拒绝任务，明确返回 `not_configured`，不会假装已执行。
- 未完成：硬件精确同步、实车时延/外参独立标定、真实运动验收、云端连接与鉴权。
- Web、旧任务和历史 2D 定位入口仍保留，但不作为当前 MID-70 真机导航入口；真机统一使用 `robot_nav real_navigation.launch.py`。

详细说明：

- [分层职责、接口与目录迁移](docs/architecture.md)
- [MID-70 输入、时间戳与硬件运行](docs/mid70-input.md)
- [本机 zhao_lio 处理层接入](docs/zhao-lio-integration.md)
- [本轮离线验证与限制](docs/mid70-validation.md)
- [驱动来源及 SDK 构建](ros_ws/src/input/drivers/README.md)

部署前必须停止旧服务、备份并重新编译；`rsync.sh` 已加入目录迁移确认，避免无意覆盖正在运行的旧布局。新入口不会自动连接机器人或修改 systemd 服务。
