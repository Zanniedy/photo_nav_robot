# 自研 A* + 局部 ESDF + MINCO 三次（s=2）时空优化 + LTV-MPC 追踪与底盘映射校准设计规格

- **日期**：2026-11-21
- **适用分支**：`mid70`
- **目标平台**：RDK X5（ARM64 Cortex-A55 8 核，ROS 2 Humble，C++17 + Eigen3）
- **替代范围**：在导航会话 `relocalization.launch.py` 中彻底替换 Nav2 `planner_server`、`map_server`、`lifecycle_manager`、`compute_path_to_goal.py` 与旧几何控制器 `local_path_controller.py`，同时校准 `robot_bridge` 的行进速度/加速度与转向死区映射。

---

## 1. 架构目标与系统边界

1. **彻底摆脱 Nav2 规划器依赖**：
   - 新建独立 C++17 + Eigen3 功能包 `ros_ws/src/planning/robot_planner_mpc`，单进程完成「软静态栅格 + 实时局部 2D ESDF → A\* 前端搜索 → MINCO $s=2$ 三次时空轨迹优化 → 误差态 LTV-MPC 追踪控制」。
   - 不因静态 2D 地图过时障碍或过度膨胀在远处误判目标不可达；静态图仅作软先验代价，靠近目标后由实时 `/scan` 局部 ESDF 判断真实可达性与绕行。
2. **100% 兼容上游与下游话题契约**：
   - 订阅：`/goal_pose`（`PoseStamped`）、`/planning/cancel`（`Empty`）、`/scan`（`LaserScan`，原始调平去地面激光 `<5 ms`）、`/processing/odometry`（`Odometry`）、TF `map → base_footprint`；热监听 `map.yaml` / `map.pgm` `mtime` 自动重载。
   - 发布：`/localization_gate/input_cmd_vel`（`Twist`）、`/planning/global_path`（`nav_msgs/Path`，带 SE(2) 朝向）、`/planning/local_path`（`nav_msgs/Path`，MINCO 采样状态序列带 SE(2) 朝向）、`/planning/local_costmap`（`OccupancyGrid`，实时局部障碍可视化）、`/planning/goal_status`（`std_msgs/String` JSON，字段与 `robot_remote/ros_adapter.py` 完全一致：`tracking` / `arrived` / `canceled` / `plan_failed` / `blocked_timeout`）、`/planning/mpc_debug`（`Float64MultiArray`，含 `[v_ref, a_ref, w_ref, v_cmd, w_cmd, v_meas, w_meas, ex, ey, eyaw, solve_ms]`）。
   - 无活动目标、到达终点或被取消并刹停归零后保持静默，不抢占手机遥控摇杆。
3. **底层底盘执行映射一致性**：
   - 校准 `robot_bridge`（`cmd_control.hpp` + `robot_bridge_node.cpp` + `mid70_hardware.launch.py`）的线/角加速度限幅与行进转向死区基底，使 MPC 下发的 `(v, ω)` 在底盘物理线性区内真实响应。
   - 提供可重复运行的实车阶跃/斜坡映射标定工具 `tools/calibrate_chassis_mapping.py`。

---

## 2. 数据流与模块划分

```text
map.pgm / map.yaml (mtime 热重载，软代价)  +  /scan (10Hz 实时硬障碍)
                    │
                    ▼
           [1] GridEsdfMap (grid_esdf_map.hpp/.cpp)
               - 全局 2D 软代价栅格 (world <-> grid)
               - 局部 8m×8m@0.05m 精确 2D ESDF (FH O(N), <1.5ms)
               - 双线性插值查询 d(x,y) 与梯度 ∇d(x,y)
                    │
                    ▼
           [2] AStarPlanner (astar_planner.hpp/.cpp)
               - 8 邻域欧氏启发 + 静态软代价 + 局部 ESDF 硬/近障惩罚
               - 视线剪枝 + 等距重采样 (段长 0.6~0.8m, 滚动窗口 <= 6.5m)
                    │
                    ▼
           [3] MincoS2Optimizer (minco_s2.hpp/.cpp + lbfgs.hpp)
               - MINCO s=2 (每段三次多项式, C² 位置/速度/加速度连续)
               - 带状 PLU O(M) 求解 + 伴随梯度反向传播 + header-only L-BFGS
               - 联合优化内部控制点 q_1..q_{M-1} 与时间分配 T_1..T_M
               - 微分平坦性导出连续参考态: p(t), v(t), a(t), θ(t), ω(t), α(t)
                    │
                    ▼
           [4] DifferentialMpcController (mpc_controller.hpp/.cpp)
               - 误差态 LTV-MPC (N=15, dt=0.05s, 前瞻 0.75s)
               - Eigen3 致密盒约束 QP (投影 Barzilai-Borwein / ADMM, <0.6ms)
               - 融合 MINCO 加速度前馈 v_ff = v_r + τ_v a_r, ω_ff = ω_r + τ_ω α_r
                    │
                    ▼
           [5] PlannerMpcNode (planner_mpc_node.cpp)
               - 20Hz 控制主循环 + 条件触发重规划 + 115°/75° 正后方掉头防摆动保护
               - 输出 /localization_gate/input_cmd_vel -> localization_gate -> /cmd_vel -> robot_bridge
```

---

## 3. 详细算法与数学规格

### 3.1 `GridEsdfMap`（软静态先验 + 精确 2D 局部 ESDF）
- **静态图读取**：解析 `map.yaml`（`image`, `resolution`, `origin`, `occupied_thresh`, `negate`）与二进制 `P5` PGM；周期性检查 `map.pgm` `mtime`（每 `4.0 s`）热重载。静态占用像素仅标记 `static_occ = 1`（在 A\* 中叠加软惩罚 `static_obstacle_penalty = 15.0`，绝不直接阻断全局连通性）。
- **局部动态 ESDF**：
  - 每次收到 `/scan` 后，将有效激光点经 TF 变换至 `map` 系，建立以当前车体位置为中心、尺寸 `8.0 m × 8.0 m`、分辨率 `0.05 m`（`160 × 160`）的局部网格。
  - 光栅化实时障碍格后执行 **Felzenszwalb-Huttenlocher 2D 精确欧氏距离变换**（先按列后按行执行 1D 抛物线下包络，严格 $O(W\cdot H)$ 复杂度，ARM64 单帧 `< 1.2 ms`）。
  - 对局部网格外区域返回大安全距离（例如 `5.0 m`，零梯度），确保未感知区域不凭空产生虚假排斥力。
  - 提供 `queryDistanceAndGrad(x, y, &dist, &grad)`：双线性插值求精确距离 $d(p)$ 与中心/双线性解析梯度 $\nabla d(p)$。

### 3.2 `AStarPlanner`（前端 8 邻域路径搜索）
- 在起点与目标的外接矩形（四周扩边 `4.0 m`、最大窗口限 `30 m × 30 m` 以控时）上按 `0.10 m`（或与地图一致的 `0.05 m` 降采样 2 倍）执行 8 邻域 A\*。
- 栅格通行规则：
  - 若某格位于局部实时 ESDF 内且 $d(p) < r_{\text{robot}} + d_{\text{hard}}$（默认 `0.26 + 0.08 = 0.34 m`；受阻超 `1.5 s` 时切换紧凑边距 `0.26 + 0.02 = 0.28 m`），判定为**真实硬障碍不可通行**；
  - 若局部 ESDF 安全（$d(p) \in [d_{\text{hard}}, d_{\text{safe}}]$），叠加平滑近障代价；
  - 若某格不在局部激光感知障碍内但静态图标记占用，仅加软代价 `static_obstacle_penalty = 15.0`，优先走静态空闲走廊，但当静态图错误封死时仍可穿过靠近目标。
- 路径后处理：
  - 截断至滚动优化视界（默认前方 `6.5 m` 内的有效无实时碰撞锚点，确保长路径 MINCO 段数 $M \le 12$，求解 `< 5 ms`）；
  - 视线剪枝（只检验局部实时 ESDF 无碰撞）+ 等距重采样（段长 `0.65 m`，最少 2 段、最多 16 段），输出初始内部航点 $q_1 \dots q_{M-1}$ 与初始时间 $T_i = \max(\|q_i - q_{i-1}\| / (0.85 v_{\max}), 0.4\,\text{s})$。

### 3.3 `MincoS2Optimizer`（MINCO $s=2$ 三次时空联合优化）
参考 ZJU FAST-Lab `GCOPTER`（Wang et al., *IEEE T-RO 2022*）的 $s=2$（最小加速度）三次多项式轨迹表示：
- **轨迹参数化**：共 $M$ 段，第 $i$ 段 $t \in [0, T_i]$ 为二维三次多项式：
  $$p_i(t) = c_{i,0} + c_{i,1} t + c_{i,2} t^2 + c_{i,3} t^3 \in \mathbb{R}^2$$
- **边界与连续性方程**：
  - 起点固定位置 $p_0(0) = p_{\text{start}}$、速度 $\dot{p}_0(0) = v_{\text{start}}$；
  - 终点固定位置 $p_{M-1}(T_{M-1}) = p_{\text{goal}}$、速度 $\dot{p}_{M-1}(T_{M-1}) = v_{\text{goal}}$（终点停止时为 $0$，滚动局部锚点时沿切向给巡航速度）；
  - 每个内部节点 $i = 1 \dots M-1$ 满足 4 个条件：$p_{i-1}(T_{i-1}) = q_i$、$p_i(0) = q_i$、$\dot{p}_{i-1}(T_{i-1}) = \dot{p}_i(0)$、$\ddot{p}_{i-1}(T_{i-1}) = \ddot{p}_i(0)$。
  - 共 $4M$ 个线性方程构成窄带状系统 $A(T) C = B(q)$（带宽 $\le 4$），采用自研带状 PLU 分解实现 $O(M)$ 系数求解与 $O(M)$ 伴随方程 $A(T)^T G = \frac{\partial J}{\partial C}$ 反向传播，精确给出解析梯度 $\frac{\partial J}{\partial q}$ 与 $\frac{\partial J}{\partial T}$。
- **时间微分同胚**：采用平滑双射保证 $T_i > T_{\min}$：
  $$T(\tau) = T_{\min} + \begin{cases} \frac{1}{2}\tau^2 + \tau + 1 & \tau \ge 0 \\ \frac{1}{\frac{1}{2}\tau^2 - \tau + 1} & \tau < 0 \end{cases}$$
- **复合代价函数**（每段均匀采样 $K = 8$ 个积分点，梯形权重）：
  1. 最小加速度能量：$J_E = \sum_{i=0}^{M-1} \int_0^{T_i} \|\ddot{p}_i(t)\|^2 dt = \sum_i \left(4\|c_{i,2}\|^2 T_i + 12 c_{i,2}\cdot c_{i,3} T_i^2 + 12\|c_{i,3}\|^2 T_i^3\right)$
  2. 时间代价：$J_T = \rho_T \sum_{i=0}^{M-1} T_i$
  3. 障碍排斥（基于局部实时 ESDF）：$J_{\text{obs}} = w_{\text{obs}} \sum \frac{T_i}{K} \max(d_{\text{safe}} - d(p), 0)^3$，梯度按 $-\nabla d(p)$ 严格反传
  4. 速度上限：$J_v = w_v \sum \frac{T_i}{K} \max(\|\dot{p}\|^2 - v_{\max}^2, 0)^3$
  5. 加速度上限：$J_a = w_a \sum \frac{T_i}{K} \max(\|\ddot{p}\|^2 - a_{\max}^2, 0)^3$
  6. 差速角速度上限：$J_\omega = w_\omega \sum \frac{T_i}{K} \max(\omega^2 - \omega_{\max}^2, 0)^3$，其中 $\omega = \frac{\dot{x}\ddot{y} - \dot{y}\ddot{x}}{\|\dot{p}\|^2 + \epsilon^2}$
- **优化器**：内置 header-only L-BFGS（强 Wolfe / Lewis-Overton 线搜索，记忆深度 $m=8$，最大迭代 60 次），确保零外部依赖、ARM64 下单次优化 `< 8 ms`。
- **参考轨迹求值**：任意时刻 $t \in [0, T_{\text{tot}}]$ 解析返回：
  $$p(t),\; \dot{p}(t),\; \ddot{p}(t),\; v_r = \|\dot{p}\|,\; \theta_r = \text{atan2}(\dot{y}, \dot{x}),\; a_r = \frac{\dot{p}\cdot\ddot{p}}{\max(v_r, \epsilon)},\; \omega_r = \frac{\dot{x}\ddot{y} - \dot{y}\ddot{x}}{v_r^2 + \epsilon^2}$$
  同时由差分/三阶导 $6 c_{i,3}$ 导出参考角加速度 $\alpha_r(t)$。

### 3.4 `DifferentialMpcController`（误差态 LTV-MPC）
- **状态与误差定义**：
  在参考点 $(x_r, y_r, \theta_r)$ 的局部坐标系中定义误差状态 $e = [e_x, e_y, e_\theta]^T$：
  $$\begin{bmatrix} e_x \\ e_y \\ e_\theta \end{bmatrix} = \begin{bmatrix} \cos\theta_r & \sin\theta_r & 0 \\ -\sin\theta_r & \cos\theta_r & 0 \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} x - x_r \\ y - y_r \\ \text{wrap}(\theta - \theta_r) \end{bmatrix}$$
- **离散线性时变误差动力学**（$\Delta t = 0.05\,\text{s}, N = 15$）：
  $$A_k = \begin{bmatrix} 1 & \omega_{r,k}\Delta t & 0 \\ -\omega_{r,k}\Delta t & 1 & v_{r,k}\Delta t \\ 0 & 0 & 1 \end{bmatrix}, \quad B_k = \begin{bmatrix} \Delta t & 0 \\ 0 & 0 \\ 0 & \Delta t \end{bmatrix}, \quad \Delta u_k = \begin{bmatrix} v_k - v_{r,k} \\ \omega_k - \omega_{r,k} \end{bmatrix}$$
- **致密 QP 构建与求解**：
  - 消元得 $E = \Phi e_0 + \Gamma \Delta U$（$\Delta U \in \mathbb{R}^{2N}$，维数 $30$）；
  - 代价函数：
    $$\min_{\Delta U}\; \frac{1}{2} E^T \bar{Q} E + \frac{1}{2} \Delta U^T \bar{R} \Delta U + \frac{1}{2} (D\Delta U + d_0)^T \bar{R}_d (D\Delta U + d_0)$$
    其中 $\bar{Q} = \text{blkdiag}(Q, \dots, Q, Q_f)$，$Q = \text{diag}(12.0, 22.0, 10.0)$，$Q_f = 2 Q$，$R = \text{diag}(1.5, 1.0)$，$R_d = \text{diag}(4.0, 3.0)$（显式惩罚控制增量抖动）；
  - 硬盒约束：
    $$0 \le v_{r,k} + \Delta v_k \le v_{\max}, \qquad -\omega_{\max} \le \omega_{r,k} + \Delta \omega_k \le \omega_{\max}$$
    并对首步施加加速度率约束 $|v_0 - v_{\text{prev}}| \le a_{\max}\Delta t$、$|\omega_0 - \omega_{\text{prev}}| \le \alpha_{\max}\Delta t$；
  - 使用 Eigen3 投影 Barzilai-Borwein（PBB）梯度法（支持上一帧移位解 warm-start，最大 80 步，梯度投影残差 `< 1e-4` 提前终止，典型耗时 `< 0.4 ms`）。
- **加速度前馈补偿**：
  对首步最优控制量 $(v_0^*, \omega_0^*)$ 叠加一阶机电滞后补偿：
  $$v_{\text{cmd}} = \text{clamp}(v_0^* + \tau_v a_r(t_0),\; 0,\; v_{\max}), \qquad \omega_{\text{cmd}} = \text{clamp}(\omega_0^* + \tau_\omega \alpha_r(t_0),\; -\omega_{\max},\; \omega_{\max})$$
  默认 $\tau_v = 0.10\,\text{s}, \tau_\omega = 0.08\,\text{s}$。

---

## 4. 实车底盘速度与加速度映射校准（`robot_bridge`）

### 4.1 现网参数与实车映射计算表

| 通道 | 物理量 | 现网 `robot_bridge` 参数 | 暴露问题 | 校准后参数 |
|---|---|---|---|---|
| 线速度前馈 | $v \to u_{vx}$ | `u=[0.28, 0.60, 1.00]`, `v=[0.144, 0.40, 0.72]` | $v \in [0.144, 0.28] \leftrightarrow u \in [0.28, 0.45]$ 线性良好；低于 $0.144$ 抬至 $0.28$ | 保留实测表，支持由标定脚本更新 |
| 线加速度保护 | $\dot{v}, \ddot{v}$ | `acc=0.40, dec=0.60, jerk=1.5` | 爬坡耗时 `0.27 s` + MCU `0.15 s` = `0.42 s` 滞后，抢占 MINCO/MPC 节奏 | `acc=0.80, dec=1.00, jerk=4.0`（放行 MINCO `0.45 m/s²`） |
| 角速度行进前馈 | $\omega \to u_{wz}$ | `moving=1` 时过原点线性 $u = 0.378|\omega|$ | $|\omega| \le 0.37 \Rightarrow u \le 0.139$ 实测不转，导致边走边转失灵 | 新增 `cmd_wz_u_moving_floor=0.145`，线性映射 $[0.04, 0.45] \to [0.147, 0.170]$ |
| 角加速度保护 | $\dot{\omega}, \ddot{\omega}$ | `acc=1.2, dec=1.8, jerk=5.0` | 爬坡耗时 `0.24 s` 叠加滞后引起转向过冲 | `acc=2.5, dec=3.2, jerk=12.0`（放行 MPC `1.8 rad/s²`） |

### 4.2 实车标定工具 `tools/calibrate_chassis_mapping.py`
- 独立 ROS 2 Python 节点/脚本，支持在场地安全空旷区执行阶跃与斜坡测试（`--mode vx` / `--mode wz-static` / `--mode wz-moving` / `--dry-run`），同步采样 `/cmd_vel`、`/robot/cmd_debug`、`/processing/odometry`、`/robot/yaw_speed`：
  1. 拟合稳态 `(u_vx, v_meas)` 与 `(u_wz, wz_meas)` 查表点；
  2. 估算行进中转向起转死区 `cmd_wz_u_moving_floor`；
  3. 用阶跃上升沿估算一阶响应时间常数 $\tau_v, \tau_\omega$ 与最大有效加速度 $a_{\max}, \alpha_{\max}$，直接打印可粘贴的 YAML 配置段。

---

## 5. 重规划、异常恢复与安全策略

1. **滚动重规划触发条件**：
   - 收到新 `/goal_pose`；
   - 当前 MINCO 轨迹前方 `3.5 m` 内在最新局部 ESDF 中出现 $d(p) < r_{\text{robot}} + 0.06\,\text{m}$；
   - 位置追踪误差 $\|p - p_r(t_{\text{now}})\| > 0.45\,\text{m}$；
   - 距离当前局部 MINCO 锚点剩余 `< 1.8 m` 且离最终目标仍 `> 0.30 m`（长距离滚动拼接）；
   - 重规划起始状态 $(p_0, v_0)$ 取当前时刻前方 `0.05 s` 的连续状态，保证轨迹切换无速度/加速度跳变。
2. **正后方起步防摆动**：
   - 仅当首段初始方向与车体朝向夹角 $> 115^\circ$（`2.0 rad`）时先柔和原地转（`0.46 rad/s`）；
   - 一旦夹角缩小至 $< 75^\circ$（`1.31 rad`）即立刻切入 MINCO + MPC 同步 `(v, ω)` 弧线追踪，数学上杜绝过冲到反侧引起原地摆动。
3. **真实不可达判定**：
   - 仅当实时 `/scan` ESDF 确认当前位置周围常规边距与紧凑边距（`0.02 m`）均无法找到可行 A\* 路径且持续满 `blocked_timeout = 14.0 s` 时，才发布 `blocked_timeout` 并平缓刹停，不因远端静态图误堵提前放弃。
4. **Launch 集成**：
   - 更新 `ros_ws/src/planning/robot_nav/launch/relocalization.launch.py`：默认切至 `robot_planner_mpc`（不再启动 `map_server`、`planner_server`、`lifecycle_manager`、`compute_path_to_goal.py`、`local_path_controller.py`），保留 `zhao_lio_node` + `localization_gate_node.py` + `planner_mpc_node` 极简三节点导航会话，显著降低 RDK X5 CPU 与内存占用。
   - 更新 `tools/rdk_cross_build.sh` 与 `tools/sync_board_runtime.sh` 以编译并部署 `robot_planner_mpc` 与更新后的 `robot_bridge`。

---

## 6. 验证计划

1. **本机 C++ GTest 全模块单测**：
   - `test_esdf`：点/墙障碍精确欧氏距离（误差 `< 1e-4`）与梯度方向验证；
   - `test_astar`：静态图假堵仍能规划靠近路径、实时 ESDF 真堵自动侧向绕行；
   - `test_minco_s2`：有限差分校验伴随梯度 $\frac{\partial J}{\partial q}, \frac{\partial J}{\partial T}$（相对误差 `< 1e-5`）、验证 $C^2$ 连续性、避障余量及速度/加速度/角速度上限；
   - `test_mpc`：含 `0.12 s` 一阶执行器滞后的差速闭环仿真，验证曲线追踪收敛、无原地摆动、约束不越界、单步求解 `< 1 ms`；
   - `robot_bridge/test_cmd_control`：校验 `cmd_wz_u_moving_floor` 行进转向死区基底映射单调连续与零值归零。
2. **本机与板端构建与实车验收**：
   - 本机 x86 `colcon build` + `ctest` 全绿 + Python 网关/launch 护栏回归全绿；
   - ARM64 交叉编译或板端编译 `robot_planner_mpc` 与 `robot_bridge`，通过 `sync_board_runtime.sh` 部署；
   - 实车先验证 `tools/calibrate_chassis_mapping.py` 速度/加速度映射，再通过手机网关跑 `floor_1` 单点导航、多点巡逻与动态放纸箱绕障。
