# 硬件驱动边界

`livox_ros2_driver/` 是官方旧代 Livox SDK 的 ROS2 驱动源码快照，用于 MID-70，不是只包含消息的 driver2 占位包。

- 来源：`https://github.com/Livox-SDK/livox_ros2_driver.git`
- 提交：`1565b976ab1905f911cd2a757fc32433422b701c`
- 从本机已有 Git 对象读取该提交，不带入本机修改过的设备编号、`.git`、构建产物或图片。
- 保留上游许可证和原有源码声明；许可证见 `livox_ros2_driver/LICENSE.txt` 及源文件。
- SDK 使用 vendor 包锁定的 `v2.3.1`；可通过 `livox_sdk_ROOT_DIR` 指向已安装的 SDK，未找到时上游构建会联网获取。
- 时间适配位于 `robot_input`，不混入第三方驱动；当前只支持单台雷达输入。
- 驱动内的历史示例配置不作为本项目启动入口；使用 `robot_bringup/config/mid70.example.json` 的本机副本配置真实设备。

构建真实驱动：

```bash
source /opt/ros/humble/setup.bash
cd ros_ws
colcon --log-base log_mid70 build --build-base build_mid70 --install-base install_mid70 \
  --packages-up-to livox_ros2_driver robot_bridge robot_bringup \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -Dlivox_sdk_ROOT_DIR=/absolute/path/to/livox_sdk_install
```

SDK 路径是本机环境参数，不应写死进源码。示例模式不需要编译驱动或 SDK。
