#include "robot_planner_mpc/astar_planner.hpp"
#include "robot_planner_mpc/minco_s2.hpp"
#include "robot_planner_mpc/track_skeleton.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <filesystem>
#include <fstream>

using robot_planner_mpc::AStarConfig;
using robot_planner_mpc::AStarPlanner;
using robot_planner_mpc::CubicTrajectory;
using robot_planner_mpc::GridEsdfMap;
using robot_planner_mpc::MincoS2Config;
using robot_planner_mpc::MincoS2Optimizer;
using robot_planner_mpc::RobotFootprint;
using robot_planner_mpc::TrackEdge;
using robot_planner_mpc::TrackNode;
using robot_planner_mpc::TrackSkeleton;

TEST(TrackSkeleton, LoadsJsonAndFindsShortestGraphGuide) {
  const auto tmp = std::filesystem::temp_directory_path() / "test_tracks_skeleton.json";
  {
    std::ofstream ofs(tmp);
    ofs << R"({
      "version": 1,
      "enabled": true,
      "corridor_half_width": 0.72,
      "nodes": [
        {"id": "a", "x": 0.0, "y": 0.0},
        {"id": "b", "x": 3.0, "y": 0.0},
        {"id": "c", "x": 3.0, "y": 3.0},
        {"id": "d", "x": 0.0, "y": 3.0}
      ],
      "edges": [
        {"u": "a", "v": "b"},
        {"u": "b", "v": "c"},
        {"u": "c", "v": "d"}
      ]
    })";
  }

  TrackSkeleton sk;
  std::string err;
  ASSERT_TRUE(sk.loadFromJsonFile(tmp.string(), &err)) << err;
  EXPECT_TRUE(sk.enabled());
  EXPECT_NEAR(sk.corridorHalfWidth(), 0.72, 1e-6);
  EXPECT_EQ(sk.nodes().size(), 4u);
  EXPECT_EQ(sk.edges().size(), 3u);

  // L 形/U 形轨道：起点在 a 附近，终点在 d 附近，必须沿 a->b->c->d 绕过，绝不直接跨过 (0,0)->(0,3)
  std::vector<Eigen::Vector2d> guide;
  ASSERT_TRUE(sk.planGuidePolyline(Eigen::Vector2d(0.1, 0.1), Eigen::Vector2d(0.1, 2.9), guide, 0.25));
  ASSERT_GE(guide.size(), 10u);

  bool passed_near_b = false;
  bool passed_near_c = false;
  for (const auto& p : guide) {
    if ((p - Eigen::Vector2d(3.0, 0.0)).norm() < 0.35) passed_near_b = true;
    if ((p - Eigen::Vector2d(3.0, 3.0)).norm() < 0.35) passed_near_c = true;
  }
  EXPECT_TRUE(passed_near_b);
  EXPECT_TRUE(passed_near_c);
  std::filesystem::remove(tmp);
}

TEST(TrackSkeleton, AStarStaysOnTrackAndDetoursInsideCorridorThenResnaps) {
  TrackSkeleton sk;
  sk.setGraph(
      {{"n0", {0.0, 0.0}}, {"n1", {2.5, 0.0}}, {"n2", {5.0, 0.0}}},
      {{0, 1}, {1, 2}},
      true,
      0.85);

  std::vector<Eigen::Vector2d> guide;
  ASSERT_TRUE(sk.planGuidePolyline(Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(5.0, 0.0), guide, 0.20));

  // 在轨道正中 (2.5, 0.0) 放一个临时小障碍（如行人/纸箱）
  GridEsdfMap map;
  std::vector<Eigen::Vector2d> obs = {{2.5, 0.0}, {2.5, 0.05}, {2.5, -0.05}};
  map.updateLocalScanPoints(Eigen::Vector2d(2.5, 0.0), obs, 4.0, 0.05);

  AStarConfig cfg;
  cfg.search_resolution = 0.10;
  cfg.use_custom_footprint = true;
  cfg.footprint = RobotFootprint::fromBox(0.10, -0.30, 0.30);
  cfg.hard_margin = 0.10;
  cfg.track_corridor_half_width = 0.85;
  cfg.track_attraction_weight = 18.0;
  AStarPlanner astar(cfg);

  const auto res = astar.plan(map, Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(5.0, 0.0), false, 0.0, &guide);
  ASSERT_TRUE(res.success);

  double max_y_near_obs = 0.0;
  double max_y_far_end = 0.0;
  for (const auto& p : res.raw_path) {
    // 绝不超出轨道走廊半宽
    EXPECT_LE(std::abs(p.y()), cfg.track_corridor_half_width + 0.15);
    if (std::abs(p.x() - 2.5) < 0.35) {
      max_y_near_obs = std::max(max_y_near_obs, std::abs(p.y()));
    }
    if (p.x() > 4.0) {
      max_y_far_end = std::max(max_y_far_end, std::abs(p.y()));
    }
  }
  // 在障碍处顺利侧移绕开（>0.38m），绕过后迅速回轨中心（<0.15m）
  EXPECT_GT(max_y_near_obs, 0.38);
  EXPECT_LT(max_y_far_end, 0.15);
}

TEST(TrackSkeleton, AStarBlocksWhenFullTrackCorridorIsClosed) {
  TrackSkeleton sk;
  sk.setGraph({{"n0", {0.0, 0.0}}, {"n1", {4.0, 0.0}}}, {{0, 1}}, true, 0.70);

  std::vector<Eigen::Vector2d> guide;
  ASSERT_TRUE(sk.planGuidePolyline(Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(4.0, 0.0), guide, 0.20));

  // 用一整排横向障碍封死整个 ±0.9m 轨道走廊（虽然 y=+2.0m 外面完全空旷，但轨道模式绝不能乱绕出去！）
  GridEsdfMap map;
  std::vector<Eigen::Vector2d> obs;
  for (double y = -1.0; y <= 1.0; y += 0.08) {
    obs.emplace_back(2.0, y);
  }
  map.updateLocalScanPoints(Eigen::Vector2d(2.0, 0.0), obs, 4.0, 0.05);

  AStarConfig cfg;
  cfg.search_resolution = 0.10;
  cfg.use_custom_footprint = true;
  cfg.footprint = RobotFootprint::fromBox(0.10, -0.30, 0.30);
  cfg.hard_margin = 0.10;
  cfg.track_corridor_half_width = 0.70;
  AStarPlanner astar(cfg);

  const auto track_res = astar.plan(map, Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(4.0, 0.0), true, 0.0, &guide);
  EXPECT_FALSE(track_res.success);

  // 同地图切回自由模式（track_guide=nullptr）则应能绕到 y=±1.5m 外面通过
  const auto free_res = astar.plan(map, Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(4.0, 0.0), false, 0.0, nullptr);
  EXPECT_TRUE(free_res.success);
}

TEST(TrackSkeleton, MincoTrackPullGradientMatchesFiniteDifference) {
  GridEsdfMap empty_map;
  MincoS2Config cfg;
  cfg.w_obs = 0.0;
  cfg.w_track = 45.0;
  MincoS2Optimizer opt(cfg);

  const std::vector<Eigen::Vector2d> guide = {{0.0, 0.0}, {1.5, 0.0}, {3.0, 0.0}};
  const Eigen::Vector2d p0(0.0, 0.0), v0(0.15, 0.0), pM(3.0, 0.0), vM(0.0, 0.0);
  const int M = 3;
  const int n_inner = M - 1;
  Eigen::VectorXd x(2 * n_inner + M);
  x << 1.0, 0.35, 2.0, -0.28, 0.5, 0.4, 0.6;

  Eigen::VectorXd grad;
  const double f0 = opt.evaluateObjectiveAndGrad(empty_map, p0, v0, pM, vM, M, x, grad, &guide);
  ASSERT_TRUE(std::isfinite(f0));

  constexpr double eps = 1e-6;
  for (int i = 0; i < x.size(); ++i) {
    Eigen::VectorXd xp = x, xm = x;
    xp(i) += eps;
    xm(i) -= eps;
    Eigen::VectorXd dummy;
    const double fp = opt.evaluateObjectiveAndGrad(empty_map, p0, v0, pM, vM, M, xp, dummy, &guide);
    const double fm = opt.evaluateObjectiveAndGrad(empty_map, p0, v0, pM, vM, M, xm, dummy, &guide);
    const double num_g = (fp - fm) / (2.0 * eps);
    EXPECT_NEAR(grad(i), num_g, 1e-3 * (1.0 + std::abs(num_g))) << "index " << i;
  }
}
