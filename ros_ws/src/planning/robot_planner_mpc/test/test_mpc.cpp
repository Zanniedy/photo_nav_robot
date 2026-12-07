#include "robot_planner_mpc/mpc_controller.hpp"

#include <gtest/gtest.h>

#include <cmath>

using robot_planner_mpc::CubicTrajectory;
using robot_planner_mpc::DifferentialMpcController;
using robot_planner_mpc::GridEsdfMap;
using robot_planner_mpc::MincoS2Config;
using robot_planner_mpc::MincoS2Optimizer;
using robot_planner_mpc::MpcConfig;

TEST(DifferentialMpc, TracksMincoSCurveWithActuatorLagWithoutOscillation) {
  GridEsdfMap empty_map;
  MincoS2Config mcfg;
  mcfg.v_max = 0.26;
  mcfg.a_max = 0.40;
  mcfg.w_max = 0.70;
  MincoS2Optimizer opt(mcfg);

  // 生成一条标准 S 形曲线 MINCO 轨迹
  const std::vector<Eigen::Vector2d> wps = {
      {0.0, 0.0}, {0.8, 0.25}, {1.6, 0.65}, {2.4, 0.75}, {3.2, 0.40}, {4.0, 0.0}};
  CubicTrajectory traj;
  ASSERT_TRUE(opt.optimize(empty_map, wps, Eigen::Vector2d(0.15, 0.0), Eigen::Vector2d(0.0, 0.0), traj));

  MpcConfig cfg;
  cfg.v_max = 0.28;
  cfg.w_max = 0.75;
  cfg.tau_v = 0.10;
  cfg.tau_w = 0.08;
  DifferentialMpcController mpc(cfg);

  // 机器人带初值横向偏移 0.22m、航向偏差 +22° 起步，模拟 0.12s 一阶底盘机电滞后
  double x = 0.0, y = 0.22, yaw = 0.38;
  double v_act = 0.0, w_act = 0.0;
  double prev_v = 0.0, prev_w = 0.0;
  const double dt = 0.05;
  const double plant_tau = 0.12;
  double max_solve_ms = 0.0;
  int sign_flips = 0;
  double last_nz_w = 0.0;

  const int total_steps = static_cast<int>(std::ceil((traj.totalDuration() + 1.5) / dt));
  for (int step = 0; step < total_steps; ++step) {
    const double t_now = step * dt;
    const auto out = mpc.solve(traj, t_now, x, y, yaw, prev_v, prev_w);
    max_solve_ms = std::max(max_solve_ms, out.solve_ms);

    // 严格验证硬约束
    EXPECT_GE(out.v_cmd, cfg.v_min - 1e-6);
    EXPECT_LE(out.v_cmd, cfg.v_max + 1e-6);
    EXPECT_LE(std::abs(out.w_cmd), cfg.w_max + 1e-6);

    if (std::abs(out.w_cmd) > 0.12) {
      if (last_nz_w != 0.0 && (out.w_cmd * last_nz_w) < 0.0) {
        ++sign_flips;
      }
      last_nz_w = out.w_cmd;
    }

    prev_v = out.v_cmd;
    prev_w = out.w_cmd;

    // 模拟真实底盘一阶滞后 + 差速运动学积分
    v_act += (out.v_cmd - v_act) * (dt / plant_tau);
    w_act += (out.w_cmd - w_act) * (dt / plant_tau);
    x += v_act * std::cos(yaw) * dt;
    y += v_act * std::sin(yaw) * dt;
    yaw = DifferentialMpcController::wrapAngle(yaw + w_act * dt);
  }

  const Eigen::Vector2d goal = traj.evaluate(traj.totalDuration()).pos;
  const double final_err = (Eigen::Vector2d(x, y) - goal).norm();
  EXPECT_LT(final_err, 0.12);
  EXPECT_LT(sign_flips, 6);     // S 弯仅需少量自然换向，绝无高频摆动
  EXPECT_LT(max_solve_ms, 5.0);
}

TEST(DifferentialMpc, RealRobotMeasuredLagTracksWithoutYawWeaving) {
  // 按 2026-11-21 真机实测滞后 (tau_v=0.55s, tau_w=0.32s) 仿真验证高阻尼配置无航向画龙
  GridEsdfMap empty_map;
  MincoS2Config mcfg;
  mcfg.v_max = 0.28;
  mcfg.a_max = 0.50;
  mcfg.w_max = 0.55;
  MincoS2Optimizer opt(mcfg);

  const std::vector<Eigen::Vector2d> wps = {
      {0.0, 0.0}, {1.0, 0.15}, {2.0, 0.45}, {3.0, 0.50}, {4.0, 0.20}, {5.0, 0.0}};
  CubicTrajectory traj;
  ASSERT_TRUE(opt.optimize(empty_map, wps, Eigen::Vector2d(0.10, 0.0), Eigen::Vector2d(0.0, 0.0), traj));

  MpcConfig cfg;
  cfg.horizon = 20;
  cfg.dt = 0.05;
  cfg.q_x = 6.0;
  cfg.q_y = 6.0;
  cfg.q_yaw = 3.5;
  cfg.r_v = 1.5;
  cfg.r_w = 3.0;
  cfg.rd_v = 5.0;
  cfg.rd_w = 14.0;
  cfg.v_max = 0.28;
  cfg.w_max = 0.55;
  cfg.a_max = 0.50;
  cfg.a_dec = 0.65;
  cfg.alpha_max = 0.90;
  cfg.tau_v = 0.15;
  cfg.tau_w = 0.05;
  DifferentialMpcController mpc(cfg);

  double x = 0.0, y = 0.18, yaw = 0.28;  // 初始偏 18cm、航向偏 +16°
  double v_act = 0.0, w_act = 0.0;
  double prev_v = 0.0, prev_w = 0.0;
  double t_cursor = 0.0;
  const double dt = 0.05;
  const double plant_tau_v = 0.55;
  const double plant_tau_w = 0.32;
  int sign_flips = 0;
  double last_nz_w = 0.0;
  double max_dw = 0.0;

  const int total_steps = static_cast<int>(std::ceil((traj.totalDuration() + 3.0) / dt));
  for (int step = 0; step < total_steps; ++step) {
    // 模拟节点侧空间投影推进
    const double T = traj.totalDuration();
    double best_t = t_cursor;
    double best_d2 = 1e9;
    for (double t = t_cursor; t <= std::min(T, t_cursor + 1.8) + 1e-6; t += 0.05) {
      const double tc = std::min(t, T);
      const double d2 = (traj.evaluate(tc).pos - Eigen::Vector2d(x, y)).squaredNorm();
      if (d2 < best_d2) {
        best_d2 = d2;
        best_t = tc;
      }
    }
    t_cursor = std::max(t_cursor, best_t);
    const double t_eval = std::min(T, t_cursor + 0.15);

    const auto out = mpc.solve(traj, t_eval, x, y, yaw, prev_v, prev_w);
    max_dw = std::max(max_dw, std::abs(out.w_cmd - prev_w));

    if (std::abs(out.w_cmd) > 0.10) {
      if (last_nz_w != 0.0 && (out.w_cmd * last_nz_w) < 0.0) {
        ++sign_flips;
      }
      last_nz_w = out.w_cmd;
    }

    prev_v = out.v_cmd;
    prev_w = out.w_cmd;
    v_act += (out.v_cmd - v_act) * (dt / plant_tau_v);
    w_act += (out.w_cmd - w_act) * (dt / plant_tau_w);
    x += v_act * std::cos(yaw) * dt;
    y += v_act * std::sin(yaw) * dt;
    yaw = DifferentialMpcController::wrapAngle(yaw + w_act * dt);
  }

  const Eigen::Vector2d goal = traj.evaluate(traj.totalDuration()).pos;
  EXPECT_LT((Eigen::Vector2d(x, y) - goal).norm(), 0.15);
  EXPECT_LE(sign_flips, 4);                // 整条 5m S 弯仅正常左右换向，彻底无蛇形摆动
  EXPECT_LE(max_dw, cfg.alpha_max * dt + 0.095);  // 严格受角加速度变化率约束
}

TEST(DifferentialMpc, AccelerationFeedforwardBoostsLinearCommand) {
  // 构造一段匀加速直线轨迹: x(t) = 0.2 t^2 => v(t)=0.4t, a(t)=0.4
  Eigen::MatrixX2d coeffs(4, 2);
  coeffs << 0.0, 0.0,
            0.0, 0.0,
            0.2, 0.0,
            0.0, 0.0;
  Eigen::VectorXd T(1);
  T << 1.0;
  CubicTrajectory traj;
  traj.set(coeffs, T);

  MpcConfig cfg0;
  cfg0.tau_v = 0.0;
  DifferentialMpcController mpc0(cfg0);
  const auto o0 = mpc0.solve(traj, 0.25, 0.0125, 0.0, 0.0, 0.10, 0.0);

  MpcConfig cfg1;
  cfg1.tau_v = 0.12;
  DifferentialMpcController mpc1(cfg1);
  const auto o1 = mpc1.solve(traj, 0.25, 0.0125, 0.0, 0.0, 0.10, 0.0);

  EXPECT_GT(o1.v_cmd, o0.v_cmd + 0.03);
  EXPECT_NEAR(o1.a_ref, 0.4, 1e-4);
}

TEST(DifferentialMpc, OffsetFreeDisturbanceCancelsSteadyVelocityLag) {
  // 匀速直线参考轨迹: x(t) = 0.20 * t => v_ref = 0.20 m/s
  Eigen::MatrixX2d coeffs(4, 2);
  coeffs << 0.0, 0.0,
            0.20, 0.0,
            0.0, 0.0,
            0.0, 0.0;
  Eigen::VectorXd T(1);
  T << 4.0;
  CubicTrajectory traj;
  traj.set(coeffs, T);

  MpcConfig cfg;
  cfg.v_max = 0.35;
  cfg.w_max = 0.60;
  cfg.tau_v = 0.0;
  cfg.tau_w = 0.0;

  // 基准无扰动：位于参考点上，输出接近 0.20 m/s
  DifferentialMpcController mpc0(cfg);
  const auto o_nom = mpc0.solve(traj, 0.5, 0.10, 0.0, 0.0, 0.20, 0.0, 0.0, 0.0);

  // 电池掉电/地毯阻力导致实车慢了 0.06 m/s (dist_v = -0.06) 且有向右偏转扰动 (dist_w = +0.08)
  DifferentialMpcController mpc1(cfg);
  const auto o_dist = mpc1.solve(traj, 0.5, 0.10, 0.0, 0.0, 0.20, 0.0, -0.06, +0.08);

  // Offset-Free MPC 应自动抬升 v_cmd 抵消负向速度缺口，并给出负向 w_cmd 抵消正向偏转扰动
  EXPECT_GT(o_dist.v_cmd, o_nom.v_cmd + 0.02);
  EXPECT_LT(o_dist.w_cmd, o_nom.w_cmd - 0.02);
}
