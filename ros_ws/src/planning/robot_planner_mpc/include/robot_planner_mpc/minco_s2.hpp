#pragma once

#include <Eigen/Core>
#include <vector>

#include "robot_planner_mpc/grid_esdf_map.hpp"
#include "robot_planner_mpc/robot_footprint.hpp"

namespace robot_planner_mpc {

struct TrajectorySample {
  double t = 0.0;
  Eigen::Vector2d pos = Eigen::Vector2d::Zero();
  Eigen::Vector2d vel = Eigen::Vector2d::Zero();
  Eigen::Vector2d acc = Eigen::Vector2d::Zero();
  Eigen::Vector2d jerk = Eigen::Vector2d::Zero();
  double v = 0.0;      // 线速度 ||vel||
  double yaw = 0.0;    // 切线航向 atan2(vy, vx)
  double a_tan = 0.0;  // 切向加速度 (vel · acc) / ||vel||
  double omega = 0.0;  // 差速角速度 (vx*ay - vy*ax) / (||vel||^2 + eps)
  double alpha = 0.0;  // 差速角加速度 d(omega)/dt
};

class CubicTrajectory {
public:
  // coeffs: (4*M) x 2，每段 i 占行 [4*i .. 4*i+3]，对应 c0 + c1*t + c2*t^2 + c3*t^3
  void set(const Eigen::MatrixX2d& coeffs, const Eigen::VectorXd& durations);

  bool empty() const { return durations_.size() == 0; }
  int numPieces() const { return static_cast<int>(durations_.size()); }
  double totalDuration() const { return total_duration_; }
  const Eigen::MatrixX2d& coeffs() const { return coeffs_; }
  const Eigen::VectorXd& durations() const { return durations_; }

  TrajectorySample evaluate(double t, double fallback_yaw = 0.0) const;

  // 在给定时间窗内查找离点 pos 最近的轨迹时刻，用于重规划平滑衔接
  double findClosestTime(const Eigen::Vector2d& pos, double t_hint,
                         double window_s = 1.5, double dt = 0.05) const;

private:
  Eigen::MatrixX2d coeffs_;
  Eigen::VectorXd durations_;
  Eigen::VectorXd cum_times_;
  double total_duration_ = 0.0;
};

struct MincoS2Config {
  double v_max = 0.28;
  double a_max = 0.45;
  double w_max = 0.75;
  double safe_dist = 0.42;
  bool use_custom_footprint = false;
  RobotFootprint footprint = RobotFootprint::fromCircle(0.25);
  double safe_margin = 0.18;             // 多圆盘模式下，车体表面到障碍的目标安全净空 (m)
  double static_obs_weight_scale = 0.15; // 局部 ESDF 窗外 (4~6.5m) 静态图软斥力权重缩放
  double heading_eps = 0.05;             // 切线朝向单位向量平滑正则项 (m/s)
  double rho_time = 0.20;
  double w_obs = 1500.0;
  double w_track = 35.0;  // 轨道模式弹性回轨权重（远小于 w_obs，自由段贴轨、遇障礼让绕开）
  double w_vel = 2000.0;
  double w_acc = 1500.0;
  double w_omega = 800.0;
  int samples_per_seg = 8;
  int max_iterations = 80;
  double min_seg_time = 0.25;
  double omega_eps = 0.08;  // 低速防奇异正则项 (m/s)
};

// MINCO s=2（最小加速度三次样条）时空联合轨迹优化器
// 参考 ZJU FAST-Lab GCOPTER：带状 PLU O(M) 求解 + 伴随梯度精确反传 + L-BFGS 优化
class MincoS2Optimizer {
public:
  explicit MincoS2Optimizer(const MincoS2Config& cfg = MincoS2Config()) : cfg_(cfg) {}

  const MincoS2Config& config() const { return cfg_; }
  void setConfig(const MincoS2Config& cfg) { cfg_ = cfg; }

  // 给定固定边界 (p0, v0, pM, vM)、内部节点 q_1..q_{M-1} 和时间 T，解 C² 三次多项式系数
  static bool solveMincoS2Coefficients(const Eigen::Vector2d& p0,
                                       const Eigen::Vector2d& v0,
                                       const Eigen::Vector2d& pM,
                                       const Eigen::Vector2d& vM,
                                       const Eigen::MatrixX2d& inner_pts,
                                       const Eigen::VectorXd& durations,
                                       Eigen::MatrixX2d& out_coeffs);

  // 时间平滑微分同胚 tau <-> T (> min_seg_time)
  static double tauToTime(double tau, double min_t);
  static double timeToTau(double T, double min_t);
  static double dTimeDTau(double tau);

  // 计算目标函数与对优化变量 x = [q_1x, q_1y, ..., q_{M-1}x, q_{M-1}y, tau_0..tau_{M-1}] 的解析梯度
  // 公开以便单元测试做有限差分梯度精度验证
  double evaluateObjectiveAndGrad(const GridEsdfMap& map,
                                  const Eigen::Vector2d& p0,
                                  const Eigen::Vector2d& v0,
                                  const Eigen::Vector2d& pM,
                                  const Eigen::Vector2d& vM,
                                  int num_pieces,
                                  const Eigen::VectorXd& x,
                                  Eigen::VectorXd& grad,
                                  const std::vector<Eigen::Vector2d>* track_guide = nullptr) const;

  // 端到端优化：由前端 A* 航点 waypoints (M+1 个点) 与起止速度生成最优三次时空轨迹
  bool optimize(const GridEsdfMap& map,
                const std::vector<Eigen::Vector2d>& waypoints,
                const Eigen::Vector2d& start_vel,
                const Eigen::Vector2d& end_vel,
                CubicTrajectory& out_traj,
                const std::vector<Eigen::Vector2d>* track_guide = nullptr) const;

private:
  MincoS2Config cfg_;
};

}  // namespace robot_planner_mpc
