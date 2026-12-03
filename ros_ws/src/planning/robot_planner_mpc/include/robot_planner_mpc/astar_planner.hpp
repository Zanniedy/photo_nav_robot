#pragma once

#include <Eigen/Core>
#include <limits>
#include <vector>

#include "robot_planner_mpc/grid_esdf_map.hpp"
#include "robot_planner_mpc/robot_footprint.hpp"

namespace robot_planner_mpc {

struct AStarConfig {
  double search_resolution = 0.15;
  double robot_radius = 0.30;
  double hard_margin = 0.14;
  double tight_margin = 0.08;
  double safe_distance = 0.65;
  double safe_margin = 0.38;            // 多圆盘模式下，车体表面势场居中起始净空 (m)
  double prune_extra_margin = 0.06;     // 视线剪枝额外防擦边缓冲 (m)，绝不把路径削向墙角
  double heading_change_penalty = 0.22; // SE(2) 全局姿态规划转向惩罚（偏好平顺大弧）
  double inplace_turn_penalty = 0.55;   // SE(2) 原地转向高惩罚（非必要不原地扭动）
  bool use_custom_footprint = false;
  RobotFootprint footprint = RobotFootprint::fromCircle(0.30);
  double static_obstacle_penalty = 80.0;
  double esdf_proximity_weight = 4.5;
  double track_corridor_half_width = 0.75; // 轨道模式允许左右小幅绕障的最大半宽 (m)
  double track_attraction_weight = 18.0;   // 轨道强吸附势场权重（自由时死贴轨道中心，遇障可绕回）
  double local_horizon_m = 6.5;
  double segment_length_m = 0.65;
  int max_segments = 12;
  double window_padding_m = 4.0;
  double max_window_span_m = 36.0;
  int max_expansions = 60000;
};

struct AStarResult {
  bool success = false;
  bool used_tight_margin = false;
  bool reaches_final_goal = false;
  std::vector<Eigen::Vector2d> raw_path;   // 全局参考路径点（SE(2) 姿态规划输出）
  std::vector<double> raw_yaws;            // 与 raw_path 一一对应的全局规划姿态角 (rad)
  std::vector<Eigen::Vector2d> waypoints;  // 滚动窗口内防擦边剪枝+重采样航点 (M+1 点，供 MINCO 优化)
};

class AStarPlanner {
public:
  explicit AStarPlanner(const AStarConfig& cfg = AStarConfig()) : cfg_(cfg) {}

  const AStarConfig& config() const { return cfg_; }
  void setConfig(const AStarConfig& cfg) { cfg_ = cfg; }

  // 软硬分层 A* 搜索：
  //   - 实时局部 ESDF（按多圆盘/偏心轮廓 + margin 判定）为硬障碍；
  //   - 静态 2D 图 ESDF 仅作软高代价（全局走走廊居中且留足宽体裕度，但不硬封死，由实时感知确认可达性）。
  AStarResult plan(const GridEsdfMap& map,
                   const Eigen::Vector2d& start,
                   const Eigen::Vector2d& goal,
                   bool allow_tight_margin = false,
                   double start_yaw = std::numeric_limits<double>::quiet_NaN(),
                   const std::vector<Eigen::Vector2d>* track_guide = nullptr) const;

private:
  RobotFootprint effectiveFootprint() const;
  double effectiveSafeMargin() const;

  bool searchWithMargin(const GridEsdfMap& map,
                        const Eigen::Vector2d& start,
                        const Eigen::Vector2d& goal,
                        double margin,
                        double start_yaw,
                        const std::vector<Eigen::Vector2d>* track_guide,
                        std::vector<Eigen::Vector2d>& out_raw,
                        std::vector<double>& out_yaws) const;

  bool isLineLocallyFree(const GridEsdfMap& map,
                         const Eigen::Vector2d& a,
                         const Eigen::Vector2d& b,
                         double margin,
                         const std::vector<Eigen::Vector2d>* track_guide = nullptr) const;

  std::vector<Eigen::Vector2d> pruneAndResample(const GridEsdfMap& map,
                                                const std::vector<Eigen::Vector2d>& raw,
                                                double margin,
                                                const std::vector<Eigen::Vector2d>* track_guide,
                                                bool& reaches_final_goal) const;

  AStarConfig cfg_;
};

}  // namespace robot_planner_mpc
