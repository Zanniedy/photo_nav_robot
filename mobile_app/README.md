# Max_robot 手机控制端 (Flutter)

面向 RDK X5 (`mid70` 分支) 机器人的低开销手机端任务与遥控应用，应用名与启动图标均为 **`Max_robot`**。

## 功能概览

- **局域网单连接通信**：直连 `ws://<RDK_X5_IP>:8765`，零 Web 服务器 / 零 `rosbridge` 开销。
- **在线建图 + 摇杆遥控**：15Hz 虚拟摇杆发送 `2001 TELEOP_VEL`（松手即刻归零 + 板端 300ms 看门狗），每 3 秒接收 `zlib_u8_b64` 压缩 2D 栅格地图并绘制。
- **点位记录与返航点（Home）**：建图期或导航待命期随时采集当前位姿录点（`1002`）、设为返航点（`1006`）、保存地图包（`1004`）。
- **导航、巡逻与一键返航**：加载地图 3D 重定位（`3001`）、路线编辑（`3004`）、循环/单次巡逻（`4002`）、暂停/继续（`4003`/`4004`）、一键返航（`4006`）、置顶软件急停（`9001`/`9002`）。

## 构建与运行

1. **无硬件联调（先在电脑或板端启动仿真网关）**：
   ```bash
   source /opt/ros/humble/setup.bash
   source ros_ws/install_mid70/setup.bash
   ros2 run robot_remote mobile_gateway --mock
   ```
2. **RDK X5 实车启动**：
   ```bash
   source /opt/ros/humble/setup.bash
   source ~/max_robot/ros_ws/install_mid70/setup.bash
   ros2 launch robot_remote mobile_gateway.launch.py
   ```
3. **编译打包 Android APK（需安装 Flutter 3.x SDK）**：
   ```bash
   cd mobile_app
   flutter pub get
   flutter test
   flutter build apk --release
   ```
   生成的安装包位于 `mobile_app/build/app/outputs/flutter-apk/app-release.apk`，安装后桌面图标为 **Max_robot**。
