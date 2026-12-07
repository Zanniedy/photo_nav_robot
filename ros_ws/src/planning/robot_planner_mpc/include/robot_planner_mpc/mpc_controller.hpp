#pragma once

#include <Eigen/Core>

#include "robot_planner_mpc/minco_s2.hpp"

namespace robot_planner_mpc {

struct MpcConfig {
  int horizon = 15;
  double dt = 0.05;
  double q_x = 12.0;
  double q_y = 24.0;
  double q_yaw = 10.0;
  double terminal_scale = 2.0;
  double r_v = 1.5;
  double r_w = 1.0;
  double rd_v = 4.0;
  double rd_w = 3.0;
  double v_min = 0.0;
  double v_max = 0.28;
  double w_max = 0.75;
  double a_max = 0.45;
  double a_dec = 0.60;
  double alpha_max = 1.80;
  double tau_v = 0.10;   // 一阶线速度执行器滞后前馈补偿 (s)
  double tau_w = 0.08;   // 一阶角速度执行器滞后前馈补偿 (s)
  int max_qp_iters = 80;
};

struct MpcOutput {
  double v_cmd = 0.0;
  double w_cmd = 0.0;
  double v_ref = 0.0;
  double a_ref = 0.0;
  double w_ref = 0.0;
  double alpha_ref = 0.0;
  Eigen::Vector3d err = Eigen::Vector3d::Zero();  // [e_x, e_y, e_theta]
  double solve_ms = 0.0;
};

// 误差态 LTV-MPC 轨迹追踪器（Eigen3 致密盒约束 QP，零外部求解器依赖）
class DifferentialMpcController {
public:
  explicit DifferentialMpcController(const MpcConfig& cfg = MpcConfig()) : cfg_(cfg) {}

  const MpcConfig& config() const { return cfg_; }
  void setConfig(const MpcConfig& cfg) { cfg_ = cfg; }

  void reset();

  MpcOutput solve(const CubicTrajectory& traj,
                  double t_now,
                  double x,
                  double y,
                  double yaw,
                  double prev_v,
                  double prev_w,
                  double dist_v = 0.0,
                  double dist_w = 0.0);

  static double wrapAngle(double angle);

private:
  MpcConfig cfg_;
  Eigen::VectorXd warm_du_;
};

}  // namespace robot_planner_mpc
