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

TEST(AStarPlanner, AsymmetricWideFootprintRespects80cmCorridorAndRejects70cm) {
  AStarConfig cfg;
  cfg.use_custom_footprint = true;
  cfg.footprint = robot_planner_mpc::RobotFootprint::fromBox(0.10, -0.30, 0.30);
  cfg.hard_margin = 0.10;   // 60cm 宽 + 20cm 裕度 = 80cm
  cfg.tight_margin = 0.05;  // 紧通道 = 70cm
  cfg.safe_margin = 0.25;
  ASSERT_EQ(cfg.footprint.disks().size(), 2u);
  AStarPlanner planner(cfg);

  auto makeDoorwayMap = [](double half_gap) {
    GridEsdfMap map;
    std::vector<Eigen::Vector2d> obs;
    // 沿 x∈[0.8, 2.2] 的通道两壁 + x=1.5 处封堵外侧的墙体（真实门洞场景）
    for (double x = 0.8; x <= 2.2; x += 0.05) {
      obs.emplace_back(x, half_gap);
      obs.emplace_back(x, -half_gap);
    }
    for (double y = half_gap; y <= 3.8; y += 0.05) {
      obs.emplace_back(1.5, y);
      obs.emplace_back(1.5, -y);
    }
    map.updateLocalScanPoints(Eigen::Vector2d(1.5, 0.0), obs, 4.0, 0.05);
    return map;
  };

  // 1) 0.96m 门洞 (y = ±0.48m)：满足 60cm + 20cm 裕度及栅格离散化，普通模式顺利居中通过
  {
    const auto map = makeDoorwayMap(0.48);
    const auto res = planner.plan(map, Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(3.0, 0.0), false, 0.0);
    ASSERT_TRUE(res.success);
    EXPECT_FALSE(res.used_tight_margin);
    for (const auto& p : res.raw_path) {
      if (p.x() >= 0.9 && p.x() <= 2.1) {
        EXPECT_LE(std::abs(p.y()), 0.12);
      }
    }
  }

  // 2) 0.70m 窄门洞 (y = ±0.35m，仅留 5cm/边 < 10cm 硬裕度，且墙体贯穿整个搜索窗)：普通模式必须拒绝
  {
    AStarConfig closed_cfg = cfg;
    closed_cfg.window_padding_m = 2.5;
    AStarPlanner closed_planner(closed_cfg);
    const auto map = makeDoorwayMap(0.35);
    const auto res = closed_planner.plan(
        map, Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(3.0, 0.0), false, 0.0);
    EXPECT_FALSE(res.success);
  }
}

TEST(AStarPlanner, GlobalStaticEsdfKeepsWideRobotAwayFromStaticWall) {
  GridEsdfMap map;
  // 静态地图 y=0.0 处有一段横墙 x∈[1.5, 3.5]，无实时激光，测试全局 A* 自动留足半宽+10cm 裕度
  const int w = 60, h = 60;
  std::vector<uint8_t> occ(w * h, 0);
  for (int x = 15; x <= 35; ++x) {
    occ[30 * w + x] = 1;  // y = -3.0 + 30*0.1 = 0.0..0.1
  }
  map.setStaticGridForTest(w, h, 0.10, 0.0, -3.0, occ);

  AStarConfig cfg;
  cfg.use_custom_footprint = true;
  cfg.footprint = robot_planner_mpc::RobotFootprint::fromBox(0.10, -0.30, 0.30);
  cfg.hard_margin = 0.10;
  cfg.safe_margin = 0.25;
  AStarPlanner planner(cfg);

  const auto res = planner.plan(map, Eigen::Vector2d(0.5, 0.05), Eigen::Vector2d(4.5, 0.05), false, 0.0);
  ASSERT_TRUE(res.success);
  double max_abs_y = 0.0;
  for (const auto& p : res.raw_path) {
    if (p.x() >= 1.8 && p.x() <= 3.2) {
      max_abs_y = std::max(max_abs_y, std::abs(p.y() - 0.05));
    }
  }
  // 实车半宽 0.30 + 0.10 裕度 = 0.40m，全局路径必须绕离静态墙至少 0.38m 以上（不再 5cm 贴墙走）
  EXPECT_GE(max_abs_y, 0.38);
  ASSERT_EQ(res.raw_yaws.size(), res.raw_path.size());
  // 检查 SE(2) 全局规划相邻航向角变化平滑（单步转角 <= 90°，不出现突兀反向折角）
  for (size_t i = 1; i < res.raw_yaws.size(); ++i) {
    const double dy = std::atan2(std::sin(res.raw_yaws[i] - res.raw_yaws[i - 1]),
                                 std::cos(res.raw_yaws[i] - res.raw_yaws[i - 1]));
    EXPECT_LE(std::abs(dy), M_PI * 0.5 + 0.15);
  }
}

TEST(AStarPlanner, NeverCutsThroughStaticWallInLidarBlindSpot) {
  GridEsdfMap map;
  // 复现走廊场景：y = ±0.8m 为贯穿整个搜索窗的走廊两侧静态墙 (宽 1.6m)，正面 x=1.5 处被实时激光临时堵死，
  // 而墙外 y > 0.8m 在雷达盲区内（局部 ESDF 无点）。A* 绝不能翻穿静态实墙去墙外绕圈！
  const int w = 140, h = 100;
  std::vector<uint8_t> occ(w * h, 0);
  for (int x = 0; x < w; ++x) {
    occ[58 * w + x] = 1;  // y = -5.0 + 58*0.1 = +0.8m 墙
    occ[42 * w + x] = 1;  // y = -5.0 + 42*0.1 = -0.8m 墙
  }
  map.setStaticGridForTest(w, h, 0.10, -5.0, -5.0, occ);

  // 实时激光挡住走廊正面 x=1.5, y∈[-0.75, +0.75]
  std::vector<Eigen::Vector2d> live_obs;
  for (double y = -0.75; y <= 0.75; y += 0.05) {
    live_obs.emplace_back(1.5, y);
  }
  map.updateLocalScanPointsWithMemory(
      Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, 0.0), live_obs, {}, 10.0, 8.0, 4.0, 0.05);

  AStarConfig cfg;
  cfg.use_custom_footprint = true;
  cfg.footprint = robot_planner_mpc::RobotFootprint::fromBox(0.10, -0.30, 0.30);
  cfg.hard_margin = 0.10;
  cfg.search_resolution = 0.10;
  AStarPlanner planner(cfg);

  const auto res = planner.plan(map, Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(3.0, 0.0), false, 0.0);
  EXPECT_FALSE(res.success);

  // 即使机器人起车时紧贴左侧静态墙 (y=+0.60m, 离墙仅 0.20m)，也绝不允许借脱困跨过静态实墙到 y>+0.8m！
  const auto res_tight = planner.plan(
      map, Eigen::Vector2d(0.0, 0.60), Eigen::Vector2d(3.0, 0.0), false, 0.0);
  EXPECT_FALSE(res_tight.success);
}

TEST(AStarPlanner, Diagonal1p2mCorridorPassesSmoothlyWithoutWallCutting) {
  GridEsdfMap map;
  // 复现真实 60° 斜向 1.25m 宽走廊（长度 5m）：两面墙沿角度 60° 平行分布，半宽 0.625m
  const int w = 120, h = 120;
  std::vector<uint8_t> occ(w * h, 0);
  const double ox = -6.0, oy = -6.0, res = 0.10;
  const double rad = 60.0 * M_PI / 180.0;
  const Eigen::Vector2d dir(std::cos(rad), std::sin(rad));
  const Eigen::Vector2d nrm(-dir.y(), dir.x());
  for (int iy = 0; iy < h; ++iy) {
    for (int ix = 0; ix < w; ++ix) {
      const Eigen::Vector2d p(ox + (ix + 0.5) * res, oy + (iy + 0.5) * res);
      const double lat = std::abs(p.dot(nrm));
      if (lat >= 0.62 && lat <= 0.78) {
        occ[iy * w + ix] = 1;
      }
    }
  }
  map.setStaticGridForTest(w, h, res, ox, oy, occ);
  // 加入实时局部 ESDF（墙在视场内实测可见，走廊内无障碍）
  std::vector<Eigen::Vector2d> live_obs;
  for (double s = -2.0; s <= 3.0; s += 0.10) {
    live_obs.push_back(s * dir + 0.65 * nrm);
    live_obs.push_back(s * dir - 0.65 * nrm);
  }
  map.updateLocalScanPointsWithMemory(
      Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, 0.0), live_obs, {}, 10.0, 8.0, 4.0, 0.05);

  AStarConfig cfg;
  cfg.use_custom_footprint = true;
  cfg.footprint = robot_planner_mpc::RobotFootprint::fromBox(0.10, -0.30, 0.30);
  cfg.hard_margin = 0.10;
  cfg.search_resolution = 0.10;
  AStarPlanner planner(cfg);

  const Eigen::Vector2d start = -1.5 * dir;
  const Eigen::Vector2d goal = 2.5 * dir;
  const auto res_plan = planner.plan(map, start, goal, false, rad);
  ASSERT_TRUE(res_plan.success);
  for (const auto& p : res_plan.raw_path) {
    // 整条路径必须稳稳走在 1.25m 斜走廊内部，绝不翻穿任何一面墙！
    EXPECT_LT(std::abs(p.dot(nrm)), 0.30);
  }
}
