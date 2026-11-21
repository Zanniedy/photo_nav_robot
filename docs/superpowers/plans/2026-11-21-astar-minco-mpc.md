# 自研 A* + 局部 ESDF + MINCO 三次（s=2）时空优化 + LTV-MPC 与底盘映射校准实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 用自研 C++17 + Eigen3 规划与控制栈（A\* + 精确 2D ESDF + MINCO $s=2$ 三次时空优化 + 误差态 LTV-MPC）彻底替代 Nav2 规划器与旧几何控制器，并校准 `robot_bridge` 的底盘速度/加速度/行进转向死区映射。

**Architecture:** 新建独立 ROS 2 C++ 功能包 `ros_ws/src/planning/robot_planner_mpc`，内部清晰拆分为 5 个零第三方依赖模块（`GridEsdfMap`、`AStarPlanner`、`MincoS2Optimizer` + header-only `Lbfgs`、`DifferentialMpcController`、`PlannerMpcNode`），对外 100% 沿用现有 `/goal_pose`、`/planning/cancel`、`/planning/goal_status`、`/localization_gate/input_cmd_vel` 契约无缝接入手机网关。同时升级 `robot_bridge` 死区基底前馈并新增实车标定脚本 `tools/calibrate_chassis_mapping.py`。

**Tech Stack:** C++17, Eigen3 (3.4), ROS 2 Humble (`rclcpp`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `std_msgs`, `tf2_ros`), GTest, Python 3.10 (实车标定脚本与网关回归测试), Docker ARM64 交叉编译或板端原生 `colcon build`。

**Spec:** `docs/superpowers/specs/2026-11-21-astar-minco-mpc-design.md`

## Global Constraints

- C++17 + Eigen3 零额外第三方依赖（L-BFGS、带状 PLU、盒约束 QP 均内聚在 `robot_planner_mpc` 包内，严禁引入外部未预装求解器）。
- 终端运行日志统一输出中文；保持 `/zhao_lio/backend/state` 与 `/planning/goal_status` JSON 机器字段契约不变。
- 静态 2D 地图仅作为软先验代价，严禁在无实时激光感知的情况下仅凭静态图判目标不可达。
- 仅前向行驶；正后方（`>115°`）掉头需在 `<75°` 时提前切入同步 `(v, ω)` 弧线追踪，杜绝原地摆动。
- 本机执行 ROS 2 / `colcon` / `pytest` / `ctest` 一律使用 `env -i HOME="$HOME" USER="$USER" PATH="/usr/bin:/bin"` 剥离 Miniconda 环境。
- 未经明确要求不执行 `git commit` 或 `git push`。

---

## 文件结构总览

```text
ros_ws/src/input/robot_bridge/
  src/cmd_control.hpp                          # [改] feedforward_wz 新增行进转向死区基底 u_moving_floor
  src/robot_bridge_node.cpp                    # [改] 新增 cmd_wz_u_moving_floor 参数，放宽默认 S 曲线保护限幅
  test/test_cmd_control.cpp                    # [改] 新增行进转向死区基底映射单测

ros_ws/src/planning/robot_planner_mpc/         # [新建] 自研 C++17+Eigen3 规划与 MPC 功能包
  package.xml
  CMakeLists.txt
  config/planner_mpc.yaml
  include/robot_planner_mpc/
    grid_esdf_map.hpp                          # 软静态 2D 栅格 + FH O(N) 局部精确 ESDF
    astar_planner.hpp                          # 8 邻域软硬分层 A* + 视线剪枝 + 等距重采样
    lbfgs.hpp                                  # 轻量 header-only L-BFGS (强 Wolfe / 退避线搜索)
    minco_s2.hpp                               # MINCO s=2 三次带状 PLU + 伴随梯度 + 时空优化器
    mpc_controller.hpp                         # 误差态 LTV-MPC + Eigen3 致密盒约束 PBB-QP
  src/
    grid_esdf_map.cpp
    astar_planner.cpp
    minco_s2.cpp
    mpc_controller.cpp
    planner_mpc_node.cpp                       # ROS 2 节点主循环（20Hz）与对外契约桥接
  test/
    test_esdf.cpp
    test_astar.cpp
    test_minco_s2.cpp
    test_mpc.cpp

ros_ws/src/planning/robot_nav/
  scripts/localization_gate_node.py            # [改] 支持 lifecycle_service="" 直通安全闸门模式（零 Nav2）
  launch/relocalization.launch.py              # [改] 默认切至极简三节点 (zhao_lio + gate + planner_mpc_node)
  test/test_localization_gate.py               # [改] 增加无 Nav2 lifecycle_service 直通模式单测

tools/
  calibrate_chassis_mapping.py                 # [新建] 实车速度/加速度/行进转向死区映射标定脚本
  sync_board_runtime.sh                        # [改] 同步并构建 robot_planner_mpc 与 robot_bridge 覆盖层
```

---

### Task 1: 校准 `robot_bridge` 行进转向死区基底与加速度保护限幅

**Files:**
- Modify: `ros_ws/src/input/robot_bridge/src/cmd_control.hpp:90-105`
- Modify: `ros_ws/src/input/robot_bridge/src/robot_bridge_node.cpp:73-118,267-272`
- Test: `ros_ws/src/input/robot_bridge/test/test_cmd_control.cpp`

**Interfaces:**
- Produces: `double feedforward_wz(double w, const SpeedTable& t, double v_min_static, double v_min_moving, double u_max, double moving, double u_moving_floor = 0.0)`
- Produces: ROS 参数 `cmd_wz_u_moving_floor`（默认 `0.145`），`cmd_vx_acc=0.80`, `cmd_vx_dec=1.00`, `cmd_vx_jerk=4.0`, `cmd_wz_acc=2.5`, `cmd_wz_dec=3.2`, `cmd_wz_jerk=12.0`。

- [ ] **Step 1: 在 `test_cmd_control.cpp` 中增加失败测试验证 `u_moving_floor` 映射**

在 `ros_ws/src/input/robot_bridge/test/test_cmd_control.cpp` 末尾追加：
```cpp
TEST(FeedforwardWz, MovingFloorClearsMcuDeadzoneContinuously) {
    const SpeedTable t = wz_table();  // u_first=0.17 @ v_first=0.45
    // 低于行进归零门限 0.04 必须归零
    EXPECT_DOUBLE_EQ(feedforward_wz(0.02, t, 0.12, 0.04, 0.6, 1.0, 0.145), 0.0);
    // 刚过门限 0.05 rad/s 时即抬过 MCU 死区基底 0.145，并在 0.45 rad/s 无缝衔接 0.170
    const double u_small = feedforward_wz(0.10, t, 0.12, 0.04, 0.6, 1.0, 0.145);
    const double u_mid   = feedforward_wz(0.30, t, 0.12, 0.04, 0.6, 1.0, 0.145);
    const double u_join  = feedforward_wz(0.45, t, 0.12, 0.04, 0.6, 1.0, 0.145);
    EXPECT_GT(u_small, 0.145);
    EXPECT_LT(u_small, u_mid);
    EXPECT_NEAR(u_join, 0.17, 1e-9);
    // 负方向严格对称
    EXPECT_NEAR(feedforward_wz(-0.30, t, 0.12, 0.04, 0.6, 1.0, 0.145), -u_mid, 1e-9);
    // 静止 (moving=0) 仍走起步表首 u=0.17
    EXPECT_NEAR(feedforward_wz(0.20, t, 0.12, 0.04, 0.6, 0.0, 0.145), 0.17, 1e-9);
}
```

- [ ] **Step 2: 编译运行 `robot_bridge` 单测确认新增用例编译失败**

Run:
```bash
env -i HOME="$HOME" USER="$USER" PATH="/usr/bin:/bin" bash -c '
  source /opt/ros/humble/setup.bash
  cd /home/lsy/cs_project/robot/ros_ws
  colcon build --packages-select robot_bridge --cmake-args -DBUILD_TESTING=ON
  ctest --test-dir build/robot_bridge --output-on-failure
'
```
Expected: 编译报错（`feedforward_wz` 当前只接受 6 个参数）。

- [ ] **Step 3: 更新 `cmd_control.hpp` 与 `robot_bridge_node.cpp`**

在 `cmd_control.hpp` 修改 `feedforward_wz`：
```cpp
inline double feedforward_wz(double w, const SpeedTable& t, double v_min_static, double v_min_moving,
                             double u_max, double moving, double u_moving_floor = 0.0) {
    moving = std::clamp(moving, 0.0, 1.0);
    const double a = std::abs(w);
    const double v_min = (1.0 - moving) * v_min_static + moving * v_min_moving;
    if (a < v_min) return 0.0;
    const double u_tab = t.u_of(a);
    const double u_first = t.u_of(t.v_first());
    const double u_floor = std::clamp(u_moving_floor, 0.0, u_first);
    const double u_lin = a < t.v_first()
        ? (u_floor + (a / t.v_first()) * (u_first - u_floor))
        : u_tab;
    const double u = std::min((1.0 - moving) * u_tab + moving * u_lin, u_max);
    return w > 0.0 ? u : -u;
}
```
在 `robot_bridge_node.cpp` 声明参数 `wz_u_moving_floor_ = declare_parameter<double>("cmd_wz_u_moving_floor", 0.145)`，`wz_min_moving_` 默认调为 `0.04`，`vx_acc_=0.80, vx_dec_=1.00, vx_jerk_=4.0, wz_acc_=2.5, wz_dec_=3.2, wz_jerk_=12.0`，并在 `control_step` 传入 `wz_u_moving_floor_`（同步支持 `on_params` 运行时修改）。

- [ ] **Step 4: 重新编译并运行 `ctest` 验证全绿**

Expected: `robot_bridge` 全部 GTest 用例通过。

---

### Task 2: 创建 `robot_planner_mpc` 包骨架与 `GridEsdfMap`（软静态栅格 + FH 精确 2D ESDF）

**Files:**
- Create: `ros_ws/src/planning/robot_planner_mpc/package.xml`
- Create: `ros_ws/src/planning/robot_planner_mpc/CMakeLists.txt`
- Create: `ros_ws/src/planning/robot_planner_mpc/include/robot_planner_mpc/grid_esdf_map.hpp`
- Create: `ros_ws/src/planning/robot_planner_mpc/src/grid_esdf_map.cpp`
- Test: `ros_ws/src/planning/robot_planner_mpc/test/test_esdf.cpp`

**Interfaces:**
- Produces:
  - `class GridEsdfMap`:
    - `bool loadStaticMapYaml(const std::string& yaml_path, std::string* err = nullptr)`
    - `bool reloadIfModified(std::string* err = nullptr)`
    - `void updateLocalScanPoints(const Eigen::Vector2d& center_world, const std::vector<Eigen::Vector2d>& obstacles_world, double half_size_m = 4.0, double resolution_m = 0.05)`
    - `bool isStaticOccupied(double wx, double wy) const`
    - `bool isInLocalEsdf(double wx, double wy) const`
    - `double queryDistance(double wx, double wy) const`
    - `void queryDistanceAndGrad(double wx, double wy, double& dist, Eigen::Vector2d& grad) const`
    - `bool hasStaticMap() const`, `double staticResolution() const`

- [ ] **Step 1: 搭建 `package.xml`、`CMakeLists.txt` 与失败单测 `test_esdf.cpp`**

`test_esdf.cpp` 验证：
1. 单个位于 `(1.0, 2.0)` 的障碍点：在 `(1.0 + 1.0, 2.0)` 处 `dist ≈ 1.0`、`grad ≈ (+1, 0)`；在对角点 `(2.0, 3.0)` 处 `dist ≈ sqrt(2)`、`grad ≈ (0.707, 0.707)`（误差 `< 0.03 m`，源自 5cm 栅格离散）；
2. 局部窗口外返回安全大距离 `>= 4.0 m` 与零梯度；
3. 从临时 `map.yaml + P5 map.pgm` 加载静态栅格并验证 `isStaticOccupied`；
4. 160×160 ESDF 更新耗时 `< 5 ms`。

- [ ] **Step 2: 实现 Felzenszwalb-Huttenlocher 2D 精确欧氏距离变换与双线性插值梯度**

在 `grid_esdf_map.cpp` 实现严格 $O(W \cdot H)$ 的 1D 抛物线下包络 `edt1d()`，先沿 Y 轴后沿 X 轴生成精确平方距离场再开方乘以分辨率；解析 YAML（读取 `image`/`resolution`/`origin`/`occupied_thresh`/`negate`）和 P5 PGM。

- [ ] **Step 3: 编译并运行 `test_esdf` 验证通过**

Run:
```bash
env -i HOME="$HOME" USER="$USER" PATH="/usr/bin:/bin" bash -c '
  source /opt/ros/humble/setup.bash
  cd /home/lsy/cs_project/robot/ros_ws
  colcon build --packages-select robot_planner_mpc --cmake-args -DBUILD_TESTING=ON
  ctest --test-dir build/robot_planner_mpc -R test_esdf --output-on-failure
'
```
Expected: `test_esdf` PASS。

---

### Task 3: 实现 `AStarPlanner`（软静态先验 + 实时 ESDF 硬避障 + 视线剪枝与滚动重采样）

**Files:**
- Create: `ros_ws/src/planning/robot_planner_mpc/include/robot_planner_mpc/astar_planner.hpp`
- Create: `ros_ws/src/planning/robot_planner_mpc/src/astar_planner.cpp`
- Test: `ros_ws/src/planning/robot_planner_mpc/test/test_astar.cpp`

**Interfaces:**
- Consumes: `GridEsdfMap`
- Produces:
  - `struct AStarConfig { double search_resolution = 0.10; double robot_radius = 0.26; double hard_margin = 0.08; double tight_margin = 0.02; double safe_distance = 0.55; double static_obstacle_penalty = 15.0; double local_horizon_m = 6.5; double segment_length_m = 0.65; int max_segments = 12; double window_padding_m = 4.0; }`
  - `struct AStarResult { bool success = false; bool used_tight_margin = false; std::vector<Eigen::Vector2d> raw_path; std::vector<Eigen::Vector2d> waypoints; bool reaches_final_goal = false; }`
  - `AStarResult plan(const GridEsdfMap& map, const Eigen::Vector2d& start, const Eigen::Vector2d& goal, bool allow_tight_margin = false) const`

- [ ] **Step 1: 编写 `test_astar.cpp`**

覆盖 4 个核心场景：
1. 无障碍直达：生成等距重采样航点，首尾精确命中 `start`/`goal`；
2. **静态图误封（无实时激光障碍）**：静态图在中间画了一堵厚墙，但局部 ESDF 无障碍 → A\* 必须**成功**给出穿过靠近目标的路径（绝不报失败！）；
3. **实时激光 ESDF 真障碍**：局部 ESDF 在 `(1.5, 0.0)` 放置障碍墙，右侧留通路 → A\* 必须主动绕行且所有航点满足 `d(p) >= robot_radius + hard_margin`；
4. **长距离滚动截断**：起点到终点 `18 m` → `waypoints` 截断在 `~6.5 m` 内、`M <= max_segments` 且 `reaches_final_goal == false`。

- [ ] **Step 2: 实现 `astar_planner.cpp`**

实现基于 `std::priority_queue` 的 8 邻域 A\*、软静态代价 + ESDF 风险惩罚、起点若略落入硬边距内的脱困允许、视线剪枝（只检验实时 ESDF）与均匀重采样。

- [ ] **Step 3: 编译运行 `test_astar` 验证全部通过**

---

### Task 4: 实现 header-only `Lbfgs` 与 `MincoS2Optimizer`（三次 $s=2$ 带状 PLU + 伴随梯度 + 时空优化）

**Files:**
- Create: `ros_ws/src/planning/robot_planner_mpc/include/robot_planner_mpc/lbfgs.hpp`
- Create: `ros_ws/src/planning/robot_planner_mpc/include/robot_planner_mpc/minco_s2.hpp`
- Create: `ros_ws/src/planning/robot_planner_mpc/src/minco_s2.cpp`
- Test: `ros_ws/src/planning/robot_planner_mpc/test/test_minco_s2.cpp`

**Interfaces:**
- Consumes: `GridEsdfMap`
- Produces:
  - `struct TrajectorySample { double t; Eigen::Vector2d pos, vel, acc, jerk; double v, yaw, a_tan, omega, alpha; }`
  - `class CubicTrajectory { ... TrajectorySample evaluate(double t) const; double totalDuration() const; bool empty() const; }`
  - `struct MincoS2Config { double v_max = 0.28; double a_max = 0.45; double w_max = 0.75; double safe_dist = 0.42; double rho_time = 1.0; double w_obs = 80.0; double w_vel = 40.0; double w_acc = 40.0; double w_omega = 25.0; int samples_per_seg = 8; int max_iterations = 60; double min_seg_time = 0.25; }`
  - `class MincoS2Optimizer`:
    - `bool evaluateObjectiveAndGrad(const Eigen::VectorXd& x, double& cost, Eigen::VectorXd& grad) const`（公开以便有限差分单测直接校验解析伴随梯度！）
    - `bool optimize(const GridEsdfMap& map, const std::vector<Eigen::Vector2d>& waypoints, const Eigen::Vector2d& start_vel, const Eigen::Vector2d& end_vel, CubicTrajectory& out_traj) const`

- [ ] **Step 1: 编写 `test_minco_s2.cpp`**

覆盖 4 个数学硬指标：
1. **$C^2$ 连续性检验**：对任意 $(q, T)$，带状 PLU 解出的三次多项式在所有内部节点处位置、速度、加速度左右极限差 `< 1e-9`；
2. **伴随梯度有限差分精度检验**：对同时包含能量 + 时间 + ESDF 避障 + 速度/加速度/角速度惩罚的复合目标，解析梯度与中心有限差分相对误差 `< 1e-4`；
3. **避障与动力学约束收敛**：起点 `(0,0)` → 终点 `(4,0)`，在 `(2.0, 0.05)` 放置实时 ESDF 障碍 → 优化后轨迹平滑绕过且全程 `d(p) >= 0.34 m`、峰值 `v <= v_max * 1.15`、峰值 `a <= a_max * 1.25`；
4. **性能**：8 段轨迹优化耗时 `< 10 ms`。

- [ ] **Step 2: 实现 `lbfgs.hpp`（两循环递归 + 强 Wolfe / Armijo 回溯线搜索）与 `minco_s2.cpp`（带状矩阵 PLU + 伴随反向传播 + 微分平坦性导出）**

注意：
- 带状矩阵 $A(T)$ 维度 $4M \times 4M$、下带宽 4 上带宽 4，采用标准部分主元带状 LU（或紧凑稀疏 LU），严格 $O(M)$ 求解与转置求解；
- 微分同胚 $T(\tau)$ 与导数 $dT/d\tau$ 使用 GCOPTER 平滑公式避免 `exp` 溢出；
- 障碍/动力学惩罚采用三次平滑铰链 $\max(g, 0)^3$ 保证目标函数 $C^2$ 光滑，L-BFGS 收敛极快。

- [ ] **Step 3: 编译运行 `test_minco_s2` 验证梯度与优化全绿**

---

### Task 5: 实现 `DifferentialMpcController`（误差态 LTV-MPC + 致密盒约束 PBB-QP + 加速度前馈）

**Files:**
- Create: `ros_ws/src/planning/robot_planner_mpc/include/robot_planner_mpc/mpc_controller.hpp`
- Create: `ros_ws/src/planning/robot_planner_mpc/src/mpc_controller.cpp`
- Test: `ros_ws/src/planning/robot_planner_mpc/test/test_mpc.cpp`

**Interfaces:**
- Consumes: `CubicTrajectory`, `TrajectorySample`
- Produces:
  - `struct MpcConfig { int horizon = 15; double dt = 0.05; double q_x = 12.0; double q_y = 22.0; double q_yaw = 10.0; double r_v = 1.5; double r_w = 1.0; double rd_v = 4.0; double rd_w = 3.0; double v_min = 0.0; double v_max = 0.28; double w_max = 0.75; double a_max = 0.45; double alpha_max = 1.8; double tau_v = 0.10; double tau_w = 0.08; int max_qp_iters = 80; }`
  - `struct MpcOutput { double v_cmd = 0.0; double w_cmd = 0.0; double v_ref = 0.0; double a_ref = 0.0; double w_ref = 0.0; Eigen::Vector3d err = Eigen::Vector3d::Zero(); double solve_ms = 0.0; }`
  - `class DifferentialMpcController { void reset(); MpcOutput solve(const CubicTrajectory& traj, double t_now, double x, double y, double yaw, double prev_v, double prev_w); }`

- [ ] **Step 1: 编写 `test_mpc.cpp`**

覆盖 3 个闭环仿真验证：
1. **带 `0.12 s` 一阶执行器滞后的 S 形 MINCO 曲线闭环追踪**：机器人从横向偏 `0.25 m`、航向偏 `25°` 起步，经 20Hz MPC 闭环追踪到达终点，末态误差 `< 0.10 m`，航向无高频符号震荡（不摆动），全程 $0 \le v \le v_{\max}$、$|\omega| \le \omega_{\max}$；
2. **加速度前馈生效性**：加速段 `a_ref > 0` 时 `tau_v > 0` 使 `v_cmd` 比 `tau_v = 0` 提前响应；
3. **求解耗时**：30 维致密盒约束 QP 单步 `< 1.0 ms`。

- [ ] **Step 2: 实现 `mpc_controller.cpp`**

构建误差态预测矩阵 $\Phi, \Gamma$，拼装正定 Hessian $H$ 与梯度 $g$，用投影 Barzilai-Borwein（带安全步长裁剪 + warm-start 移位）求解盒约束 QP，对首步输出施加加速度率限制与一阶滞后前馈补偿。

- [ ] **Step 3: 编译运行 `test_mpc` 验证全部通过**

---

### Task 6: 实现 `PlannerMpcNode`、直通 `localization_gate`、更新 `relocalization.launch.py` 与标定脚本

**Files:**
- Create: `ros_ws/src/planning/robot_planner_mpc/config/planner_mpc.yaml`
- Create: `ros_ws/src/planning/robot_planner_mpc/src/planner_mpc_node.cpp`
- Modify: `ros_ws/src/planning/robot_nav/scripts/localization_gate_node.py`
- Modify: `ros_ws/src/planning/robot_nav/test/test_localization_gate.py`
- Modify: `ros_ws/src/planning/robot_nav/launch/relocalization.launch.py`
- Modify: `ros_ws/src/remote/robot_remote/test/test_gateway_launch.py`（如 launch 断言需适配）
- Create: `tools/calibrate_chassis_mapping.py`
- Modify: `tools/sync_board_runtime.sh`

**Interfaces:**
- Consumes: `GridEsdfMap`, `AStarPlanner`, `MincoS2Optimizer`, `DifferentialMpcController`
- Produces: ROS 2 可执行节点 `robot_planner_mpc/planner_mpc_node`，订阅 `/goal_pose`、`/planning/cancel`、`/scan`、`/processing/odometry`、TF `map -> base_footprint`，发布 `/localization_gate/input_cmd_vel`、`/planning/global_path`、`/planning/local_path`、`/planning/local_costmap`、`/planning/goal_status`、`/planning/mpc_debug`。

- [ ] **Step 1: 为 `localization_gate_node.py` 新增直通模式测试并实现**

在 `test_localization_gate.py` 增加测试：当参数 `lifecycle_service` 设为空字符串 `""` 时，收到 `"NORMAL trusted"` 立即置 `nav_ready=True` 并透传速度，收到 `"LOST untrusted"` 立即刹停并置 `nav_ready=False`，不依赖 Nav2 生命周期服务。

- [ ] **Step 2: 编写 `planner_mpc_node.cpp` 与 `config/planner_mpc.yaml`**

包含：
- 参数读取与中文日志；
- `map.yaml` 热加载定时器（4s）；
- `/scan` → TF 变换至 `map` → `GridEsdfMap::updateLocalScanPoints`；
- 20Hz 主循环：空闲静默、到点（`< goal_tolerance=0.22 m`）平缓刹停发一次 `arrived` 后静默、正后方 `>115°` 柔和转入 `<75°` 后无缝启动 MINCO + MPC、遇障/偏离/滚动窗口推进自动触发 A\* + MINCO 无缝重规划、真正完全封死满 `14 s` 才发 `blocked_timeout`；
- 兼容 `ros_adapter.py` 的 `/planning/goal_status` JSON 格式与 RViz `/planning/global_path`、`/planning/local_path`、`/planning/local_costmap`。

- [ ] **Step 3: 更新 `relocalization.launch.py`**

移除 `nav2.launch.py`、`compute_path_to_goal.py`、`local_path_controller.py`，改为极简三节点：
1. `processing.launch.py` (`zhao_lio_node` localization)
2. `localization_gate_node.py` (`state_topic: /zhao_lio/backend/state`, `lifecycle_service: ''`)
3. `robot_planner_mpc/planner_mpc_node` (`map_yaml_path: map`)

- [ ] **Step 4: 编写 `tools/calibrate_chassis_mapping.py` 实车速度/加速度映射标定工具**

支持 `--dry-run`（自检拟合逻辑）以及 `--mode vx` / `--mode wz-static` / `--mode wz-moving` 实车采集 `/processing/odometry`、`/robot/yaw_speed`、`/robot/cmd_debug`，自动计算并输出 `(u, v)` / `(u, ω)` 表、`cmd_wz_u_moving_floor` 以及一阶时间常数 $\tau_v, \tau_\omega$ 与有效加速度。

- [ ] **Step 5: 更新 `tools/sync_board_runtime.sh`（同步并编译 `robot_planner_mpc` 与 `robot_bridge`）**

将 `ros_ws/src/planning/robot_planner_mpc/` 和 `ros_ws/src/input/robot_bridge/` 加入同步和 `colcon build --packages-select robot_bridge robot_planner_mpc robot_bringup robot_control robot_remote` 覆盖层（实测均为轻量纯 C++/Python 包，RDK X5 板端 2 核编译约 25–40 秒，免 Docker 交叉编译依赖差异）。

- [ ] **Step 6: 运行本机全量 C++ + Python 回归测试**

Run:
```bash
env -i HOME="$HOME" USER="$USER" PATH="/usr/bin:/bin" bash -c '
  source /opt/ros/humble/setup.bash
  cd /home/lsy/cs_project/robot/ros_ws
  colcon build --packages-select robot_bridge robot_planner_mpc --cmake-args -DBUILD_TESTING=ON
  ctest --test-dir build/robot_bridge --output-on-failure
  ctest --test-dir build/robot_planner_mpc --output-on-failure
'
env -i HOME="$HOME" USER="$USER" PATH="/usr/bin:/bin" bash -c '
  source /opt/ros/humble/setup.bash
  source /home/lsy/cs_project/robot/ros_ws/install_mid70/setup.bash
  export PYTHONPATH="/home/lsy/cs_project/robot/ros_ws/src/remote/robot_remote:/home/lsy/cs_project/robot/ros_ws/src/planning/control:$PYTHONPATH"
  /usr/bin/python3 -m pytest \
    /home/lsy/cs_project/robot/ros_ws/src/bringup/robot_bringup/test \
    /home/lsy/cs_project/robot/ros_ws/src/planning/robot_nav/test/test_localization_gate.py \
    /home/lsy/cs_project/robot/ros_ws/src/planning/robot_nav/test/test_pointcloud_to_laserscan.py \
    /home/lsy/cs_project/robot/ros_ws/src/remote/robot_remote/test -q
'
/usr/bin/python3 /home/lsy/cs_project/robot/tools/calibrate_chassis_mapping.py --dry-run
```
Expected: 所有 C++ GTest、Python 单测与标定脚本自检全部通过。

---

### Task 7: 同步部署至 RDK X5 板端并重启手机网关验收

**Files:**
- Deploy via: `tools/sync_board_runtime.sh sunrise@192.168.1.130`

- [ ] **Step 1: 执行同步并板端编译 `robot_bridge` + `robot_planner_mpc` + `robot_remote`**
- [ ] **Step 2: 干净重启 `mobile_gateway.launch.py` 并核验日志无报错、`/scan` 正常、单实例 `/dev/ttyUSB0`**
- [ ] **Step 3: 报告实测验收指引与标定命令，供用户手机端实车验证**
