# 本机 zhao_lio 算法快照

- 来源工作区：`/home/lsy/cs_project/liop/zhao_lio`。
- 基础提交：`4b9927f143de195b3aea8a64312eb0e983154bd1`。
- 复制当前工作树的三个源码包，而非整仓库；包括原有未提交的 `eskf30.h` 四行注释修改。
- 未改动来源仓库，未复制其数据集、编译目录、Git 元数据或实验输出。
- 保留源仓库 `LICENSE`（GPLv3）及各包和第三方源码原声明；不要将它当作本项目其他包许可证的自动替换。
- `SOURCE.sha256` 记录复制时原文件的哈希；接入修改后对应文件哈希会不同，用于核对原始快照，不是最终安装校验表。

本项目仅修改 ROS2 封装：增加 `publish_tf` 参数，默认保持原算法行为，MID-70 样板明确设为 false；在 CMake/package.xml 中接入新增的 PointCloud2/IMU 契约测试。核心、后端与估计参数实现不改。项目配置和带标定检查的入口位于 `robot_bringup`。

输入使用标准 PointCloud2 分支：x/y/z float32，timestamp float64 绝对秒，与 `robot_input` 输出一致。不复制 driver2 消息占位包，不把底盘 IMU 改为 Livox 内置 IMU 的 g 单位；`acc_norm=9.81`，缩放为 1。

当前仍保留来源 ROS2 封装的 `SensorDataQoS()` 与回调内计算安排；此前实验记录中的接收完整性风险没有因复制而被解决。需要后续真实数据或原速回放验收，不能宣称此版本适合直接导航。
