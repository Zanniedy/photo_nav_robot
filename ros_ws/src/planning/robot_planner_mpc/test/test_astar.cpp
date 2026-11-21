#include "robot_planner_mpc/astar_planner.hpp"

#include <gtest/gtest.h>

#include <cmath>

using robot_planner_mpc::AStarConfig;
using robot_planner_mpc::AStarPlanner;
using robot_planner_mpc::GridEsdfMap;

TEST(AStarPlanner, StraightPathInFreeSpace) {
  GridEsdfMap map;
  AStarPlanner planner;
  const auto res = planner.plan(map, Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(3.0, 0.0));
  ASSERT_TRUE(res.success);
  EXPECT_TRUE(res.reaches_final_goal);
  EXPECT_GE(res.waypoints.size(), 3u);
  EXPECT_NEAR((res.waypoints.front() - Eigen::Vector2d(0.0, 0.0)).norm(), 0.0, 1e-6);
  EXPECT_NEAR((res.waypoints.back() - Eigen::Vector2d(3.0, 0.0)).norm(), 0.0, 1e-6);
}

TEST(AStarPlanner, DoesNotBlindlyFailOnStaleStaticMapWallWithoutLiveScan) {
  GridEsdfMap map;
  // 在静态图 x=2.0 处画一堵完全贯穿整个搜索窗 (y∈[-6, +6]) 的厚墙，但局部实时 ESDF 无障碍
  const int w = 60, h = 120;
  std::vector<uint8_t> occ(w * h, 0);
  for (int y = 0; y < h; ++y) {
    for (int x = 18; x <= 22; ++x) {
      occ[y * w + x] = 1;
    }
  }
  map.setStaticGridForTest(w, h, 0.10, 0.0, -6.0, occ);

  AStarPlanner planner;
  const auto res = planner.plan(map, Eigen::Vector2d(0.5, 0.0), Eigen::Vector2d(4.0, 0.0));
  ASSERT_TRUE(res.success);
  EXPECT_TRUE(res.reaches_final_goal);
  EXPECT_NEAR((res.waypoints.back() - Eigen::Vector2d(4.0, 0.0)).norm(), 0.0, 1e-6);
}

TEST(AStarPlanner, ActivelyDetoursAroundLiveEsdfObstacle) {
  GridEsdfMap map;
  // 在 (1.8, y in [-0.6, +0.6]) 放一排真实激光障碍点，上下两侧空旷
  std::vector<Eigen::Vector2d> obs;
  for (double y = -0.6; y <= 0.6; y += 0.05) {
    obs.emplace_back(1.8, y);
  }
  map.updateLocalScanPoints(Eigen::Vector2d(1.5, 0.0), obs, 4.0, 0.05);

  AStarPlanner planner;
  const auto res = planner.plan(map, Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(3.6, 0.0));
  ASSERT_TRUE(res.success);
  EXPECT_TRUE(res.reaches_final_goal);

  double max_abs_y = 0.0;
  for (const auto& wp : res.waypoints) {
    max_abs_y = std::max(max_abs_y, std::abs(wp.y()));
    EXPECT_GE(map.queryDistance(wp.x(), wp.y()),
              planner.config().robot_radius + planner.config().hard_margin - 0.06);
  }
  EXPECT_GT(max_abs_y, 0.8);
}

TEST(AStarPlanner, TruncatesLongPathToRollingHorizon) {
  GridEsdfMap map;
  AStarConfig cfg;
  cfg.local_horizon_m = 6.0;
  cfg.max_segments = 10;
  AStarPlanner planner(cfg);

  const auto res = planner.plan(map, Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(16.0, 0.0));
  ASSERT_TRUE(res.success);
  EXPECT_FALSE(res.reaches_final_goal);
  EXPECT_LE(static_cast<int>(res.waypoints.size()) - 1, cfg.max_segments);
  EXPECT_NEAR(res.waypoints.back().x(), 6.0, 0.25);
}
