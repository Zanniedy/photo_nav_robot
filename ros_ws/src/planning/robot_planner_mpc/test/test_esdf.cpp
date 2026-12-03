#include "robot_planner_mpc/grid_esdf_map.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>

using robot_planner_mpc::GridEsdfMap;

TEST(GridEsdfMap, ExactEuclideanDistanceAndGradient) {
  GridEsdfMap map;
  // 在 (1.025, 2.025)（精确落于某 0.05m 栅格中心）放置单个障碍点
  const std::vector<Eigen::Vector2d> obs = {Eigen::Vector2d(1.025, 2.025)};
  map.updateLocalScanPoints(Eigen::Vector2d(1.0, 2.0), obs, 4.0, 0.05);

  double d = 0.0;
  Eigen::Vector2d g = Eigen::Vector2d::Zero();
  map.queryDistanceAndGrad(2.025, 2.025, d, g);
  EXPECT_NEAR(d, 1.0, 0.03);
  EXPECT_NEAR(g.x(), 1.0, 0.05);
  EXPECT_NEAR(g.y(), 0.0, 0.05);

  map.queryDistanceAndGrad(2.025, 3.025, d, g);
  EXPECT_NEAR(d, std::sqrt(2.0), 0.03);
  EXPECT_NEAR(g.x(), std::sqrt(0.5), 0.06);
  EXPECT_NEAR(g.y(), std::sqrt(0.5), 0.06);

  // 局部 ESDF 外区域返回大安全值且梯度归零
  map.queryDistanceAndGrad(20.0, 20.0, d, g);
  EXPECT_GE(d, 4.5);
  EXPECT_DOUBLE_EQ(g.norm(), 0.0);
}

TEST(GridEsdfMap, LoadsStaticYamlAndPgm) {
  namespace fs = std::filesystem;
  const fs::path dir = fs::temp_directory_path() / "test_esdf_static_map";
  fs::create_directories(dir);

  // 4x4 P5 PGM，在图像顶行 col=2 (对应世界 row=3, col=2) 放一个黑色障碍像素 (0)
  std::ofstream pgm(dir / "map.pgm", std::ios::binary);
  pgm << "P5\n4 4\n255\n";
  std::vector<uint8_t> px(16, 254);
  px[0 * 4 + 2] = 0;  // 图像行 0 -> 世界行 3
  pgm.write(reinterpret_cast<const char*>(px.data()), 16);
  pgm.close();

  std::ofstream yaml(dir / "map.yaml");
  yaml << "image: map.pgm\nresolution: 0.1\norigin: [1.0, 2.0, 0.0]\noccupied_thresh: 0.65\nnegate: 0\n";
  yaml.close();

  GridEsdfMap map;
  std::string err;
  ASSERT_TRUE(map.loadStaticMapYaml((dir / "map.yaml").string(), &err)) << err;
  EXPECT_TRUE(map.isStaticOccupied(1.25, 2.35));   // col=2, row=3
  EXPECT_FALSE(map.isStaticOccupied(1.05, 2.05));  // col=0, row=0

  fs::remove_all(dir);
}

TEST(GridEsdfMap, Update160x160IsFast) {
  GridEsdfMap map;
  std::vector<Eigen::Vector2d> scan;
  for (int i = 0; i < 360; ++i) {
    const double a = static_cast<double>(i) * M_PI / 180.0;
    scan.emplace_back(2.5 * std::cos(a), 2.5 * std::sin(a));
  }
  const auto t0 = std::chrono::steady_clock::now();
  map.updateLocalScanPoints(Eigen::Vector2d(0.0, 0.0), scan, 4.0, 0.05);
  const double ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0)
                        .count();
  EXPECT_LT(ms, 10.0);
  EXPECT_NEAR(map.queryDistance(0.0, 0.0), 2.5, 0.08);
}

TEST(GridEsdfMap, RemembersSidePillarOutOfFovAndClearsViaRaycast) {
  GridEsdfMap map;
  const Eigen::Vector2d robot(0.0, 0.0);
  const Eigen::Vector2d pillar(0.625, 0.525);  // 位于右前侧的柱子

  // t = 10.0s：Mid-70 前向视场看到柱子
  map.updateLocalScanPointsWithMemory(
      robot, robot, {pillar}, {Eigen::Vector2d(0.50, 0.42)}, 10.0, 8.0, 4.0, 0.05);
  EXPECT_LT(map.queryDistance(pillar.x(), pillar.y()), 0.05);
  EXPECT_EQ(map.rememberedObstacleCount(), 1u);

  // t = 13.0s：机器人微转后柱子进入 Mid-70 侧方盲区（本帧障碍不含柱子，前向射线未穿过柱子）
  map.updateLocalScanPointsWithMemory(
      Eigen::Vector2d(0.3, 0.0),
      Eigen::Vector2d(0.3, 0.0),
      {Eigen::Vector2d(2.5, 0.0)},
      {Eigen::Vector2d(2.35, 0.0)},
      13.0, 8.0, 4.0, 0.05);
  // 侧方柱子必须仍被记忆，ESDF 距离仍接近 0，防止蹭柱子
  EXPECT_LT(map.queryDistance(pillar.x(), pillar.y()), 0.05);

  // t = 14.0s：假设动态人离开，一条真实有限射线从 (0, 0) 直接穿过柱子原位置到 (1.8, 1.5)
  map.updateLocalScanPointsWithMemory(
      robot,
      robot,
      {Eigen::Vector2d(1.8, 1.5)},
      {Eigen::Vector2d(1.65, 1.38)},
      14.0, 8.0, 4.0, 0.05);
  // 视场内实测空闲射线应立即清除该格记忆
  EXPECT_GT(map.queryDistance(pillar.x(), pillar.y()), 0.8);

  // 再次放入侧方柱子并验证超过 memory_sec (8.0s) 后自动过期
  map.updateLocalScanPointsWithMemory(robot, robot, {pillar}, {}, 20.0, 8.0, 4.0, 0.05);
  EXPECT_LT(map.queryDistance(pillar.x(), pillar.y()), 0.05);
  map.updateLocalScanPointsWithMemory(robot, robot, {}, {}, 28.5, 8.0, 4.0, 0.05);
  EXPECT_EQ(map.rememberedObstacleCount(), 0u);
  EXPECT_GE(map.queryDistance(pillar.x(), pillar.y()), 4.5);
}

TEST(GridEsdfMap, StaticMapComputesExactEsdfAndGradient) {
  GridEsdfMap map;
  // 40x40 静态图 (res=0.10m, origin=(0,0))，在 col=10, row=10 (中心 (1.05, 1.05)) 放单个障碍
  const int w = 40, h = 40;
  std::vector<uint8_t> occ(w * h, 0);
  occ[10 * w + 10] = 1;
  map.setStaticGridForTest(w, h, 0.10, 0.0, 0.0, occ);

  ASSERT_TRUE(map.hasStaticEsdf());
  double d = 0.0;
  Eigen::Vector2d g = Eigen::Vector2d::Zero();
  map.queryStaticDistanceAndGrad(2.05, 1.05, d, g);
  EXPECT_NEAR(d, 1.0, 0.03);
  EXPECT_NEAR(g.x(), 1.0, 0.06);
  EXPECT_NEAR(g.y(), 0.0, 0.06);

  map.queryStaticDistanceAndGrad(2.05, 2.05, d, g);
  EXPECT_NEAR(d, std::sqrt(2.0), 0.04);
  EXPECT_NEAR(g.x(), std::sqrt(0.5), 0.06);
  EXPECT_NEAR(g.y(), std::sqrt(0.5), 0.06);
}

