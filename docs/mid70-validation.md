# MID-70 样板离线验证（2026-11-11）

## 验证范围

仅本机源码、编译、单元测试及前期合成消息测试。样机未上电，未连接机器人 SSH、未打开底盘串口、未连接 MID-70、未下发运动命令、未启动 zhao_lio 算法节点进行实物调试。

## 构建

- 本机 ROS 2 Humble / x86_64：输入、接口、bringup、remote、底盘桥接和 Livox 驱动构建成功。
- 本机 zhao_lio 的 core / backend / ros2 三包构建成功；PointCloud2 路线无需 driver2 CustomMsg。
- 迁移后的 robot_nav、robot_topo_planner、robot_vio、person_locator、photo_nav_description、led_display 构建成功。
- 使用独立 build_mid70 / install_mid70 / log_mid70，未覆盖旧安装。
- 首次旧 VIO 构建受 Conda 与系统 curl 库链接冲突影响；在干净系统环境重建成功，未修改算法依赖源码。仍有已有 OpenCV/TBB 及旧代码编译警告。

## 最终离线测试

| 项目 | 用例 | 结果 |
|---|---:|---|
| 新输入、remote 契约、目录、启动门禁和外参配置 Python 测试 | 50 | 通过 |
| zhao_lio_core | 32 | 通过 |
| zhao_lio_backend | 9 | 通过 |
| 新 zhao_lio 输入格式/单位契约 | 2 | 通过 |
| robot_bridge | 16 | 通过 |
| robot_topo_planner | 10 | 通过 |
| robot_nav | 25 | 通过，性能用例见下 |
| robot_vio | 23 | 通过 |

合计 167 个离线用例；不重复计算 CTest 包装条目。原 `ScanMatch.CachedTreeIsFaster` 在默认 OpenMP 线程环境下首次失败，按已有实机启动约束 `OMP_NUM_THREADS=1 OMP_WAIT_POLICY=PASSIVE` 重跑通过；未改测试阈值或算法，不把这个墙钟性能断言视为跨环境稳定保证。

两项显式 ROS 网络集成测试在最终离线批次中跳过；前期曾在 localhost、独立 ROS domain 用合成数据验证输入话题和 remote 拒绝型服务，完整无硬件 launch 也收到 IMU/点云/诊断数据。此结果不代表最终格式调整后的完整实物链路或 zhao_lio 实时效果。

Web 全量回归尝试未完成，已结束，不宣称 Web 全量测试通过。迁移路径完成静态检查，原业务运行效果仍需以后验证。

## 来源完整性

复制后的 zhao_lio core/backend 文件与来源工作树哈希一致。相对复制时快照，仅 ROS2 封装 config.h、zhao_lio_node.cpp、CMakeLists.txt、package.xml 有接入修改，另增加输入契约测试。原算法工作区未修改。

## 仍未完成

实际传感器时延测量、采样抖动/丢帧统计、时钟漂移校正、外参标定、原速精度问题定位、X5 实时性、导航接管与 remote 真正执行任务均未验收。当前交付是可编译的架构与接口样板。
