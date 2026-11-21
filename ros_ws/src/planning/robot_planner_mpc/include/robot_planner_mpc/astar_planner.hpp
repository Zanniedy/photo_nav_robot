#pragma once

#include <Eigen/Core>
#include <vector>

#include "robot_planner_mpc/grid_esdf_map.hpp"

namespace robot_planner_mpc {

struct AStarConfig {
  double search_resolution = 0.10;
  double robot_radius = 0.26;
  double hard_margin = 0.08;
  double tight_margin = 0.02;
  double safe_distance = 0.55;
  double static_obstacle_penalty = 15.0;
  double esdf_proximity_weight = 6.0;
  double local_horizon_m = 6.5;
  double segment_length_m = 0.65;
  int max_segments = 12;
  double window_padding_m = 4.0;
  double max_window_span_m = 36.0;
  int max_expansions = 35000;
};

struct AStarResult {
  bool success = false;
  bool used_tight_margin = false;
  bool reaches_final_goal = false;
  std::vector<Eigen::Vector2d> raw_path;   // 全局参考折线（供 RViz 可视化）
  std::vector<Eigen::Vector2d> waypoints;  // 滚动窗口内剪枝+重采样航点 (M+1 点，供 MINCO 优化)
};

class AStarPlanner {
public:
  explicit AStarPlanner(const AStarConfig& cfg = AStarConfig()) : cfg_(cfg) {}

  const AStarConfig& config() const { return cfg_; }
  void setConfig(const AStarConfig& cfg) { cfg_ = cfg; }

  // 软硬分层 A* 搜索：
  //   - 实时局部 ESDF (< robot_radius + margin) 为硬障碍；
  //   - 静态 2D 图占用仅作软高代价（不盲信静态图封路，先靠近再由实时感知确认可达性）。
  AStarResult plan(const GridEsdfMap& map,
                   const Eigen::Vector2d& start,
                   const Eigen::Vector2d& goal,
                   bool allow_tight_margin = false) const;

private:
  bool searchWithMargin(const GridEsdfMap& map,
                        const Eigen::Vector2d& start,
                        const Eigen::Vector2d& goal,
                        double margin,
                        std::vector<Eigen::Vector2d>& out_raw) const;

  bool isLineLocallyFree(const GridEsdfMap& map,
                         const Eigen::Vector2d& a,
                         const Eigen::Vector2d& b,
                         double clearance) const;

  std::vector<Eigen::Vector2d> pruneAndResample(const GridEsdfMap& map,
                                                const std::vector<Eigen::Vector2d>& raw,
                                                double clearance,
                                                bool& reaches_final_goal) const;

  AStarConfig cfg_;
};

}  // namespace robot_planner_mpc
