#include "robot_planner_mpc/mpc_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

namespace robot_planner_mpc {

namespace {

// 投影到盒约束 [lb, ub]
void projectBox(Eigen::VectorXd& z, const Eigen::VectorXd& lb, const Eigen::VectorXd& ub) {
  z = z.cwiseMax(lb).cwiseMin(ub);
}

// 致密正定盒约束 QP: min 0.5 z^T H z + g^T z  s.t. lb <= z <= ub
// 采用带精确二次线搜索的投影 Barzilai-Borwein (PBB) 梯度法
void solveBoxQp(const Eigen::MatrixXd& H,
                const Eigen::VectorXd& g,
                const Eigen::VectorXd& lb,
                const Eigen::VectorXd& ub,
                Eigen::VectorXd& z,
                int max_iters) {
  const int n = static_cast<int>(g.size());
  if (z.size() != n) {
    z.setZero(n);
  }
  projectBox(z, lb, ub);

  Eigen::VectorXd grad = H * z + g;
  const double diag_max = std::max(1e-3, H.diagonal().maxCoeff());
  double alpha = 1.0 / diag_max;

  Eigen::VectorXd z_next(n), s(n), y(n), grad_next(n);
  for (int iter = 0; iter < max_iters; ++iter) {
    z_next = z - alpha * grad;
    projectBox(z_next, lb, ub);
    s = z_next - z;
    const double s_norm = s.norm();
    if (s_norm < 1e-6) {
      break;
    }

    // 沿可行段 s = z_next - z 做精确 1D 二次步长 t* ∈ (0, 1] 保证严格下降
    const Eigen::VectorXd Hs = H * s;
    const double sHs = s.dot(Hs);
    const double gs = grad.dot(s);
    double t_opt = 1.0;
    if (sHs > 1e-12 && gs < 0.0) {
      t_opt = std::clamp(-gs / sHs, 0.0, 1.0);
    }

    z += t_opt * s;
    grad_next = grad + t_opt * Hs;
    y = grad_next - grad;
    const double sy = (t_opt * s).dot(y);
    const double ss = (t_opt * s).squaredNorm();
    if (sy > 1e-12) {
      // BB1 / BB2 交替步长提升病态矩阵收敛速度
      if (iter % 2 == 0) {
        alpha = std::clamp(ss / sy, 1e-5, 1e3);
      } else {
        const double yy = y.squaredNorm();
        alpha = (yy > 1e-12) ? std::clamp(sy / yy, 1e-5, 1e3) : (1.0 / diag_max);
      }
    } else {
      alpha = 1.0 / diag_max;
    }
    grad = grad_next;
  }
}

}  // namespace

double DifferentialMpcController::wrapAngle(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

void DifferentialMpcController::reset() {
  warm_du_.resize(0);
}

MpcOutput DifferentialMpcController::solve(const CubicTrajectory& traj,
                                           double t_now,
                                           double x,
                                           double y,
                                           double yaw,
                                           double prev_v,
                                           double prev_w,
                                           double dist_v,
                                           double dist_w) {
  const auto t0 = std::chrono::steady_clock::now();
  MpcOutput out;
  if (traj.empty()) {
    return out;
  }

  const int N = std::max(3, cfg_.horizon);
  const double dt = std::max(0.01, cfg_.dt);

  // 1. 采样 N 步 MINCO 参考状态 (p_r, yaw_r, v_r, a_r, w_r, alpha_r)
  std::vector<TrajectorySample> refs(static_cast<size_t>(N));
  double last_yaw = yaw;
  for (int k = 0; k < N; ++k) {
    refs[static_cast<size_t>(k)] = traj.evaluate(t_now + k * dt, last_yaw);
    last_yaw = refs[static_cast<size_t>(k)].yaw;
  }

  const auto& r0 = refs[0];
  out.v_ref = r0.v;
  out.a_ref = r0.a_tan;
  out.w_ref = r0.omega;
  out.alpha_ref = r0.alpha;

  // 2. 在参考点 r0 的局部坐标系下计算初始误差状态 e0 = [e_x, e_y, e_theta]^T
  const double dx = x - r0.pos.x();
  const double dy = y - r0.pos.y();
  const double c = std::cos(r0.yaw);
  const double s = std::sin(r0.yaw);
  const Eigen::Vector3d e0(c * dx + s * dy, -s * dx + c * dy, wrapAngle(yaw - r0.yaw));
  out.err = e0;

  // 3. 构建 LTV 预测矩阵 E = Phi * e0 + Gamma * dU  (E ∈ R^{3N}, dU ∈ R^{2N})
  const int nx = 3 * N;
  const int nu = 2 * N;
  Eigen::MatrixXd Phi = Eigen::MatrixXd::Zero(nx, 3);
  Eigen::MatrixXd Gamma = Eigen::MatrixXd::Zero(nx, nu);

  std::vector<Eigen::Matrix3d> A_list(static_cast<size_t>(N));
  std::vector<Eigen::Matrix<double, 3, 2>> B_list(static_cast<size_t>(N));
  for (int k = 0; k < N; ++k) {
    const double vk = std::max(refs[static_cast<size_t>(k)].v, 0.08);
    const double wk = std::clamp(refs[static_cast<size_t>(k)].omega, -cfg_.w_max, cfg_.w_max);
    Eigen::Matrix3d Ak = Eigen::Matrix3d::Identity();
    Ak(0, 1) = wk * dt;
    Ak(1, 0) = -wk * dt;
    Ak(1, 2) = vk * dt;
    Eigen::Matrix<double, 3, 2> Bk = Eigen::Matrix<double, 3, 2>::Zero();
    Bk(0, 0) = dt;
    Bk(2, 1) = dt;
    A_list[static_cast<size_t>(k)] = Ak;
    B_list[static_cast<size_t>(k)] = Bk;
  }

  Eigen::Matrix3d A_pow = Eigen::Matrix3d::Identity();
  for (int k = 0; k < N; ++k) {
    A_pow = A_list[static_cast<size_t>(k)] * A_pow;
    Phi.block<3, 3>(3 * k, 0) = A_pow;

    Eigen::Matrix3d prod = Eigen::Matrix3d::Identity();
    for (int j = k; j >= 0; --j) {
      Gamma.block<3, 2>(3 * k, 2 * j) = prod * B_list[static_cast<size_t>(j)];
      if (j > 0) {
        prod = prod * A_list[static_cast<size_t>(j)];
      }
    }
  }

  // 4. 拼装权重矩阵 Q_bar, R_bar 以及控制变化平滑项 (u_k - u_{k-1})
  Eigen::VectorXd q_diag(nx);
  for (int k = 0; k < N; ++k) {
    const double sc = (k == N - 1) ? cfg_.terminal_scale : 1.0;
    q_diag(3 * k + 0) = cfg_.q_x * sc;
    q_diag(3 * k + 1) = cfg_.q_y * sc;
    q_diag(3 * k + 2) = cfg_.q_yaw * sc;
  }

  Eigen::VectorXd r_diag(nu);
  for (int k = 0; k < N; ++k) {
    r_diag(2 * k + 0) = cfg_.r_v;
    r_diag(2 * k + 1) = cfg_.r_w;
  }

  // u_k = u_ref_k + dU_k，控制变化增量 = D * dU + d0
  Eigen::MatrixXd D = Eigen::MatrixXd::Zero(nu, nu);
  Eigen::VectorXd d0 = Eigen::VectorXd::Zero(nu);
  Eigen::VectorXd rd_diag(nu);
  for (int k = 0; k < N; ++k) {
    rd_diag(2 * k + 0) = cfg_.rd_v;
    rd_diag(2 * k + 1) = cfg_.rd_w;
    D(2 * k + 0, 2 * k + 0) = 1.0;
    D(2 * k + 1, 2 * k + 1) = 1.0;
    if (k == 0) {
      d0(0) = refs[0].v - prev_v;
      d0(1) = std::clamp(refs[0].omega, -cfg_.w_max, cfg_.w_max) - prev_w;
    } else {
      D(2 * k + 0, 2 * (k - 1) + 0) = -1.0;
      D(2 * k + 1, 2 * (k - 1) + 1) = -1.0;
      d0(2 * k + 0) = refs[static_cast<size_t>(k)].v - refs[static_cast<size_t>(k - 1)].v;
      d0(2 * k + 1) = std::clamp(refs[static_cast<size_t>(k)].omega, -cfg_.w_max, cfg_.w_max) -
                      std::clamp(refs[static_cast<size_t>(k - 1)].omega, -cfg_.w_max, cfg_.w_max);
    }
  }

  const Eigen::MatrixXd Q_Gamma = q_diag.asDiagonal() * Gamma;
  const Eigen::MatrixXd Rd_D = rd_diag.asDiagonal() * D;
  Eigen::MatrixXd H = Gamma.transpose() * Q_Gamma + D.transpose() * Rd_D;
  H.diagonal() += r_diag;
  H = 0.5 * (H + H.transpose());

  // 无静差 MPC（Offset-Free MPC）扰动偏置注入：
  // 预测方程 E = Phi * e0 + Gamma * (dU + D_hat)，其中 D_hat = [d_v, d_w, ...] 为 6D EKF 估计的实时速度缺口
  // 当实车因掉电/载重/地面阻力比模型慢 d_v < 0 时，QP 自动在 20 步时域内抬升指令直到实测拟合参考轨迹
  Eigen::VectorXd e_free = Phi * e0;
  const double dv_clamped = std::isfinite(dist_v) ? std::clamp(dist_v, -0.14, 0.14) : 0.0;
  const double dw_clamped = std::isfinite(dist_w) ? std::clamp(dist_w, -0.35, 0.35) : 0.0;
  if (std::abs(dv_clamped) > 1e-5 || std::abs(dw_clamped) > 1e-5) {
    Eigen::VectorXd d_hat(nu);
    for (int k = 0; k < N; ++k) {
      d_hat(2 * k + 0) = dv_clamped;
      d_hat(2 * k + 1) = dw_clamped;
    }
    e_free.noalias() += Gamma * d_hat;
  }

  const Eigen::VectorXd g =
      Gamma.transpose() * (q_diag.asDiagonal() * e_free) + D.transpose() * (rd_diag.asDiagonal() * d0);

  // 5. 构建盒约束（含首步加速度率约束）
  Eigen::VectorXd lb(nu), ub(nu);
  for (int k = 0; k < N; ++k) {
    const double vr = refs[static_cast<size_t>(k)].v;
    const double wr = std::clamp(refs[static_cast<size_t>(k)].omega, -cfg_.w_max, cfg_.w_max);
    double v_lo = cfg_.v_min;
    double v_hi = cfg_.v_max;
    double w_lo = -cfg_.w_max;
    double w_hi = cfg_.w_max;
    if (k == 0) {
      v_lo = std::max(v_lo, prev_v - cfg_.a_dec * dt);
      v_hi = std::min(v_hi, prev_v + cfg_.a_max * dt);
      w_lo = std::max(w_lo, prev_w - cfg_.alpha_max * dt);
      w_hi = std::min(w_hi, prev_w + cfg_.alpha_max * dt);
      if (v_lo > v_hi) {
        const double mid = std::clamp(prev_v, cfg_.v_min, cfg_.v_max);
        v_lo = v_hi = mid;
      }
      if (w_lo > w_hi) {
        const double mid = std::clamp(prev_w, -cfg_.w_max, cfg_.w_max);
        w_lo = w_hi = mid;
      }
    }
    lb(2 * k + 0) = v_lo - vr;
    ub(2 * k + 0) = v_hi - vr;
    lb(2 * k + 1) = w_lo - wr;
    ub(2 * k + 1) = w_hi - wr;
  }

  // 移位上一帧解做 warm-start
  Eigen::VectorXd du = Eigen::VectorXd::Zero(nu);
  if (warm_du_.size() == nu) {
    du.head(nu - 2) = warm_du_.tail(nu - 2);
    du.tail(2) = warm_du_.tail(2);
  }

  solveBoxQp(H, g, lb, ub, du, cfg_.max_qp_iters);
  warm_du_ = du;

  const double v_opt = r0.v + du(0);
  const double w_opt = std::clamp(r0.omega, -cfg_.w_max, cfg_.w_max) + du(1);

  // 6. 叠加 MINCO 加速度一阶滞后前馈补偿：线速度允许前馈超前补偿滞后，角速度严格受角加速度变化率限幅防甩头
  const double v_ff = v_opt + cfg_.tau_v * std::clamp(r0.a_tan, -cfg_.a_dec, cfg_.a_max);
  const double w_ff = w_opt + cfg_.tau_w * std::clamp(r0.alpha, -cfg_.alpha_max, cfg_.alpha_max);

  const double w_lo_step = std::max(-cfg_.w_max, prev_w - cfg_.alpha_max * dt);
  const double w_hi_step = std::min(cfg_.w_max, prev_w + cfg_.alpha_max * dt);

  double v_out = std::clamp(v_ff, cfg_.v_min, cfg_.v_max);
  double w_out = (w_lo_step <= w_hi_step) ? std::clamp(w_ff, w_lo_step, w_hi_step)
                                          : std::clamp(w_ff, -cfg_.w_max, cfg_.w_max);

  // 航向偏差较大时自动柔和降速，避免车头没对齐就顶着前行导致走廊内来回甩头
  const double abs_eyaw = std::abs(e0.z());
  if (abs_eyaw > 0.50) {
    v_out *= std::max(0.25, std::cos(abs_eyaw));
  }

  // 小偏差柔和航向死区：仅当横向误差 < 6cm、航向误差 < 5°、无持续角速度扰动且所需角速度极小时归零，
  // 横向偏差超过 6cm 或 EKF 检测到持续偏航扰动时绝不吞掉转向纠偏指令，防止直线慢漂偏离轨迹
  if (std::abs(e0.y()) < 0.06 && abs_eyaw < 0.09 &&
      std::abs(r0.omega) < 0.06 && std::abs(dw_clamped) < 0.03 && std::abs(w_out) < 0.08) {
    w_out = 0.0;
  }
  out.v_cmd = v_out;
  out.w_cmd = w_out;
  out.solve_ms = std::chrono::duration<double, std::milli>(
                     std::chrono::steady_clock::now() - t0)
                     .count();
  return out;
}

}  // namespace robot_planner_mpc
