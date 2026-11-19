# robot_topo_planner

当前 `robot` 项目的 Nav2 全局规划插件。参考 `ray-sentry-ying-` 的骨架拓扑思路，
但不依赖该目录、不移植哨兵的折叠状态或 LMPC；继续使用当前机器人的地图、定位、Nav2 局部避障和控制器。

## 数据流与计算范围

```text
/map → 安全距离膨胀 → 自由空间骨架 → 分叉/端点及间距节点 → 缓存拓扑图
目标 → 起终点有限范围连接 → 拓扑图 A* → nav_msgs/Path → 现有 Nav2 控制器
                                  ↑
                      实时 global_costmap 碰撞复核
```

- 只有地图内容、尺寸、分辨率或原点变化才重建；相同地图重复发布不重建。
- 骨架边保留完整栅格折线，压缩搜索节点时不把弯曲走廊直接连成穿墙直线。
- 起终点直接可见时直接返回路径；否则仅在各自连接半径和节点预算内搜索栅格连接段，主路径在拓扑图上搜索。
- 每次规划重新验证动态代价图上的边与连接段，不复制或遍历整幅代价图来重建拓扑。
- 对角线经过栅格角点时同时检查两侧，防止从障碍物对角缝穿过。
- 保留 Nav2 的 `GridBased` planner ID，兼容当前行为树和网页接口；该名字不表示仍使用 Navfn。

## 默认参数

参数位于 `robot_nav/config/nav2_params.yaml` 的 `planner_server.ros__parameters.GridBased`：

| 参数 | 默认值 | 含义 |
| --- | ---: | --- |
| `plugin` | `robot_topo_planner/TopoPlanner` | Nav2 插件名 |
| `map_topic` | `/map` | transient-local 静态占据地图 |
| `clearance_radius` | 0.28 m | 静态避障半径，不小于 costmap 配置的机器人半径 |
| `node_spacing` | 0.5 m | 骨架链上节点的目标间距，分叉处可能更密 |
| `connector_radius` | 3.0 m | 每个端点的最大连接搜索半径 |
| `max_connector_expansions` | 20000 | 每个端点的栅格扩展预算 |
| `max_connections` | 8 | 每个端点最多连接的拓扑节点数 |

地图加载日志报告栅格数、拓扑节点/边数和建图时间；debug 日志报告每次图搜索与连接段扩展数、规划耗时。

## 安全边界与限制

- 当前适配二维、原点无旋转的地图及现有圆形机器人 footprint；地图 frame 必须与 global costmap 一致。
- 静态地图未知区、占据值 >= 50 的区域不可走；实时 costmap 的未知、致命和内切膨胀区域不可走。
  静态膨胀另计半格对角线余量；需要保留当前 global costmap 的 obstacle/inflation layers。
- 目标必须在有效自由空间内，不再使用旧 Navfn 的 0.5 m 目标容差，也不允许穿过未知区域。
- 动态障碍堵塞一条骨架边时，在现有拓扑图上寻找替代路线；第一版没有动态骨架局部重建或离开骨架的绕障修复。
  即使几何上可以从小障碍旁绕过，也可能暂时无路，交给现有 Nav2 等待/重试，绝不忽略碰撞返回旧路线。
- 有界连接搜索可能漏掉较远的骨架入口；失败时明确报无路径，不静默退回全图栅格搜索。
  对宽大房间可以增大连接半径/预算，但这会增加搜索开销。
- 地图更新仍需要整图膨胀和骨架提取；本方案减少的是重复规划时的搜索量，不是取消全部栅格计算。
- 尚未验证实机导航闭环、ARM 实时性和移动人群场景；静态离线通过不等同于部署验证。

## 构建与验证

在仓库根目录执行，仅编译与测试，不启动导航或控制底盘：

```bash
source /opt/ros/humble/setup.bash
cd ros_ws
colcon build --packages-select robot_topo_planner robot_nav robot_vio \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
ctest --test-dir build/robot_topo_planner --output-on-failure
build/robot_vio/test_vio_estimator
```

`topo_map_benchmark` 在 `BUILD_TESTING=ON` 时生成，读取普通 trinary 地图图像，固定采用
`negate=0`、`occupied_thresh=0.65`、`free_thresh=0.25`，与当前仓库示例地图一致：

```bash
ros_ws/build/robot_topo_planner/topo_map_benchmark \
  ros_ws/src/planning/robot_nav/maps/map_20261012_112835.pgm 0.05 -13 -9.48 100
```

该程序使用固定种子 7，从膨胀后的自由空间采样起终点，与相同碰撞规则的无额外代价加权栅格 A* 比较可达性和扩展量，
逐段检查输出路径。它不是 Navfn 性能基准，也没有模拟动态障碍和完整 ROS 调度。

2026-11-07 本机单次测试：145418 格、97908 个安全自由栅格，生成 392 节点、362 条边。
100 组查询中参考 A* 可达 69 组，topo 同样可达 69 组，没有漏掉参考可达查询。
平均扩展数：参考 A* 16243.4；topo 图节点 57.0，加两端连接搜索 3577.1。
本次建图约 21 ms，查询平均约 1.87 ms，参考 A* 约 4.09 ms；这些是本机离线单轮值，不是实机性能保证。

如需回退，在源码配置中恢复 `plugin: nav2_navfn_planner/NavfnPlanner`、`tolerance: 0.5`、
`use_astar: false`、`allow_unknown: true`，移除 topo 专用参数，重新构建 `robot_nav` 并在安全停机后重启导航。
