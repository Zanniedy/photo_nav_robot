#include "robot_planner_mpc/minco_s2.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>

using robot_planner_mpc::CubicTrajectory;
using robot_planner_mpc::GridEsdfMap;
using robot_planner_mpc::MincoS2Config;
using robot_planner_mpc::MincoS2Optimizer;

TEST(MincoS2, SolvesC2ContinuousCubicSpline) {
  const Eigen::Vector2d p0(0.0, 0.0), v0(0.2, 0.0);
  const Eigen::Vector2d pM(3.0, 1.0), vM(0.0, 0.0);
  Eigen::MatrixX2d inner(2, 2);
  inner << 1.0, 0.2, 2.0, 0.8;
  Eigen::VectorXd T(3);
  T << 2.0, 2.5, 2.2;

  Eigen::MatrixX2d coeffs;
  ASSERT_TRUE(MincoS2Optimizer::solveMincoS2Coefficients(p0, v0, pM, vM, inner, T, coeffs));

  CubicTrajectory traj;
  traj.set(coeffs, T);

  // 检查首尾边界条件
  const auto s0 = traj.evaluate(0.0);
  const auto sEnd = traj.evaluate(traj.totalDuration());
  EXPECT_NEAR((s0.pos - p0).norm(), 0.0, 1e-9);
  EXPECT_NEAR((s0.vel - v0).norm(), 0.0, 1e-9);
  EXPECT_NEAR((sEnd.pos - pM).norm(), 0.0, 1e-9);
  EXPECT_NEAR((sEnd.vel - vM).norm(), 0.0, 1e-9);

  // 检查内部节点 C²（位置、速度、加速度）严格连续
  for (int i = 0; i < 2; ++i) {
    const double t_knot = (i == 0) ? T(0) : (T(0) + T(1));
    const double ti = T(i);
    const int rL = 4 * i;
    const int rR = 4 * (i + 1);
    const Eigen::Vector2d pL = coeffs.row(rL).transpose() + coeffs.row(rL + 1).transpose() * ti +
                               coeffs.row(rL + 2).transpose() * (ti * ti) +
                               coeffs.row(rL + 3).transpose() * (ti * ti * ti);
    const Eigen::Vector2d pR = coeffs.row(rR).transpose();
    const Eigen::Vector2d vL = coeffs.row(rL + 1).transpose() +
                               2.0 * coeffs.row(rL + 2).transpose() * ti +
                               3.0 * coeffs.row(rL + 3).transpose() * (ti * ti);
    const Eigen::Vector2d vR = coeffs.row(rR + 1).transpose();
    const Eigen::Vector2d aL = 2.0 * coeffs.row(rL + 2).transpose() +
                               6.0 * coeffs.row(rL + 3).transpose() * ti;
    const Eigen::Vector2d aR = 2.0 * coeffs.row(rR + 2).transpose();

    EXPECT_NEAR((pL - inner.row(i).transpose()).norm(), 0.0, 1e-9) << "knot " << t_knot;
    EXPECT_NEAR((pR - inner.row(i).transpose()).norm(), 0.0, 1e-9);
    EXPECT_NEAR((vL - vR).norm(), 0.0, 1e-9);
    EXPECT_NEAR((aL - aR).norm(), 0.0, 1e-9);
  }
}

TEST(MincoS2, AdjointGradientMatchesCentralFiniteDifference) {
  GridEsdfMap map;
  // 放置障碍激活 ESDF 障碍代价与梯度
  map.updateLocalScanPoints(Eigen::Vector2d(1.5, 0.0), {Eigen::Vector2d(1.525, 0.225)}, 4.0, 0.05);

  MincoS2Config cfg;
  cfg.v_max = 0.25;
  cfg.a_max = 0.30;
  cfg.w_max = 0.40;
  cfg.safe_dist = 0.80;
  MincoS2Optimizer opt(cfg);

  const Eigen::Vector2d p0(0.0, 0.0), v0(0.20, 0.05);
  const Eigen::Vector2d pM(3.0, 0.6), vM(0.0, 0.0);
  const int M = 3;
  Eigen::VectorXd x(2 * (M - 1) + M);
  // 刻意选速度较快的初值使 v/a/omega/obs 四个约束全部激活
  x << 1.0, 0.15, 2.0, 0.35, -0.3, -0.2, -0.1;

  Eigen::VectorXd analytic_grad;
  const double f0 = opt.evaluateObjectiveAndGrad(map, p0, v0, pM, vM, M, x, analytic_grad);
  ASSERT_TRUE(std::isfinite(f0));

  constexpr double eps = 1e-6;
  Eigen::VectorXd dummy;
  for (int k = 0; k < x.size(); ++k) {
    Eigen::VectorXd xp = x, xm = x;
    xp(k) += eps;
    xm(k) -= eps;
    const double fp = opt.evaluateObjectiveAndGrad(map, p0, v0, pM, vM, M, xp, dummy);
    const double fm = opt.evaluateObjectiveAndGrad(map, p0, v0, pM, vM, M, xm, dummy);
    const double fd = (fp - fm) / (2.0 * eps);
    const double scale = std::max(1.0, std::abs(fd));
    EXPECT_NEAR(analytic_grad(k), fd, 2e-4 * scale) << "index=" << k;
  }
}

TEST(MincoS2, OptimizesObstacleAvoidanceAndRespectsDynamics) {
  GridEsdfMap map;
  std::vector<Eigen::Vector2d> obs;
  for (double y = -0.15; y <= 0.15; y += 0.05) {
    obs.emplace_back(2.0, y);
  }
  map.updateLocalScanPoints(Eigen::Vector2d(2.0, 0.0), obs, 4.0, 0.05);

  MincoS2Config cfg;
  cfg.v_max = 0.28;
  cfg.a_max = 0.45;
  cfg.w_max = 0.75;
  cfg.safe_dist = 0.48;
  MincoS2Optimizer opt(cfg);

  // 初始航点轻微偏向上方（模拟前端 A* 给的初始拓扑），验证 MINCO 推离障碍并控速控加速度
  const std::vector<Eigen::Vector2d> wps = {
      {0.0, 0.0}, {0.8, 0.10}, {1.6, 0.30}, {2.4, 0.30}, {3.2, 0.10}, {4.0, 0.0}};
  CubicTrajectory traj;
  const auto t0 = std::chrono::steady_clock::now();
  ASSERT_TRUE(opt.optimize(map, wps, Eigen::Vector2d(0.18, 0.0), Eigen::Vector2d(0.0, 0.0), traj));
  const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0)
                        .count();

  double min_dist = 1e9;
  double max_v = 0.0;
  double max_a = 0.0;
  for (double t = 0.0; t <= traj.totalDuration(); t += 0.05) {
    const auto s = traj.evaluate(t);
    min_dist = std::min(min_dist, map.queryDistance(s.pos.x(), s.pos.y()));
    max_v = std::max(max_v, s.v);
    max_a = std::max(max_a, s.acc.norm());
  }

  EXPECT_LT(ms, 30.0);
  EXPECT_GE(min_dist, 0.36);
  EXPECT_LE(max_v, cfg.v_max * 1.15);
  EXPECT_LE(max_a, cfg.a_max * 1.25);
}

TEST(MincoS2, MultiDiskFootprintAdjointGradientMatchesFiniteDifference) {
  GridEsdfMap map;
  map.updateLocalScanPoints(
      Eigen::Vector2d(1.5, 0.0),
      {Eigen::Vector2d(1.425, 0.375), Eigen::Vector2d(1.925, -0.325)},
      4.0, 0.05);

  MincoS2Config cfg;
  cfg.v_max = 0.25;
  cfg.a_max = 0.30;
  cfg.w_max = 0.40;
  cfg.use_custom_footprint = true;
  cfg.footprint = robot_planner_mpc::RobotFootprint::fromBox(0.10, -0.30, 0.30);
  cfg.safe_margin = 0.25;
  cfg.heading_eps = 0.05;
  MincoS2Optimizer opt(cfg);

  const Eigen::Vector2d p0(0.0, 0.0), v0(0.20, 0.05);
  const Eigen::Vector2d pM(3.0, 0.4), vM(0.0, 0.0);
  const int M = 3;
  Eigen::VectorXd x(2 * (M - 1) + M);
  x << 1.0, 0.12, 2.0, 0.22, -0.25, -0.15, -0.10;

  Eigen::VectorXd analytic_grad;
  const double f0 = opt.evaluateObjectiveAndGrad(map, p0, v0, pM, vM, M, x, analytic_grad);
  ASSERT_TRUE(std::isfinite(f0));

  constexpr double eps = 1e-6;
  Eigen::VectorXd dummy;
  for (int k = 0; k < x.size(); ++k) {
    Eigen::VectorXd xp = x, xm = x;
    xp(k) += eps;
    xm(k) -= eps;
    const double fp = opt.evaluateObjectiveAndGrad(map, p0, v0, pM, vM, M, xp, dummy);
    const double fm = opt.evaluateObjectiveAndGrad(map, p0, v0, pM, vM, M, xm, dummy);
    const double fd = (fp - fm) / (2.0 * eps);
    const double scale = std::max(1.0, std::abs(fd));
    EXPECT_NEAR(analytic_grad(k), fd, 2e-4 * scale) << "index=" << k;
  }
}

TEST(MincoS2, MultiDiskFootprintOptimizesWideAsymmetricClearance) {
  GridEsdfMap map;
  std::vector<Eigen::Vector2d> obs;
  for (double y = -0.15; y <= 0.15; y += 0.05) {
    obs.emplace_back(2.0, y);
  }
  map.updateLocalScanPoints(Eigen::Vector2d(2.0, 0.0), obs, 4.0, 0.05);

  const auto fp = robot_planner_mpc::RobotFootprint::fromBox(0.10, -0.30, 0.30);
  MincoS2Config cfg;
  cfg.v_max = 0.28;
  cfg.a_max = 0.50;
  cfg.w_max = 0.55;
  cfg.use_custom_footprint = true;
  cfg.footprint = fp;
  cfg.safe_margin = 0.18;
  MincoS2Optimizer opt(cfg);

  const std::vector<Eigen::Vector2d> wps = {
      {0.0, 0.0}, {0.8, 0.15}, {1.6, 0.45}, {2.4, 0.45}, {3.2, 0.15}, {4.0, 0.0}};
  CubicTrajectory traj;
  const auto t0 = std::chrono::steady_clock::now();
  ASSERT_TRUE(opt.optimize(map, wps, Eigen::Vector2d(0.18, 0.0), Eigen::Vector2d(0.0, 0.0), traj));
  const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0)
                        .count();

  double min_surface_clr = 1e9;
  for (double t = 0.0; t <= traj.totalDuration(); t += 0.05) {
    const auto s = traj.evaluate(t);
    const double clr = fp.minSurfaceClearance(
        s.pos, std::cos(s.yaw), std::sin(s.yaw),
        [&](double x, double y) { return map.queryDistance(x, y); });
    min_surface_clr = std::min(min_surface_clr, clr);
  }

  EXPECT_LT(ms, 40.0);
  // 全部 6 个圆盘（含 60cm 宽与 -30cm 车尾）最小表面净空必须保持 >= 10cm 裕度
  EXPECT_GE(min_surface_clr, 0.10);
}
