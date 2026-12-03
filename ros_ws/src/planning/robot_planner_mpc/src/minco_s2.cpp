#include "robot_planner_mpc/minco_s2.hpp"

#include <Eigen/Sparse>
#include <Eigen/SparseLU>
#include <algorithm>
#include <cmath>

#include "robot_planner_mpc/lbfgs.hpp"
#include "robot_planner_mpc/track_skeleton.hpp"

namespace robot_planner_mpc {

namespace {

// 构建 MINCO s=2 (三次样条, 4M x 4M) 稀疏带状约束矩阵 A(T)
Eigen::SparseMatrix<double> buildConstraintMatrix(const Eigen::VectorXd& T) {
  const int M = static_cast<int>(T.size());
  const int N = 4 * M;
  std::vector<Eigen::Triplet<double>> trips;
  trips.reserve(static_cast<size_t>(12 * M));

  // Row 0: p_0(0) = c_{0,0} = p0
  trips.emplace_back(0, 0, 1.0);
  // Row 1: v_0(0) = c_{0,1} = v0
  trips.emplace_back(1, 1, 1.0);

  for (int i = 0; i < M - 1; ++i) {
    const double t1 = T(i);
    const double t2 = t1 * t1;
    const double t3 = t2 * t1;
    const int r = 4 * i + 2;
    const int c = 4 * i;

    // Row r: p_i(T_i) = q_{i+1}
    trips.emplace_back(r, c + 0, 1.0);
    trips.emplace_back(r, c + 1, t1);
    trips.emplace_back(r, c + 2, t2);
    trips.emplace_back(r, c + 3, t3);

    // Row r+1: p_{i+1}(0) = q_{i+1}
    trips.emplace_back(r + 1, c + 4, 1.0);

    // Row r+2: v_i(T_i) - v_{i+1}(0) = 0
    trips.emplace_back(r + 2, c + 1, 1.0);
    trips.emplace_back(r + 2, c + 2, 2.0 * t1);
    trips.emplace_back(r + 2, c + 3, 3.0 * t2);
    trips.emplace_back(r + 2, c + 5, -1.0);

    // Row r+3: a_i(T_i) - a_{i+1}(0) = 0
    trips.emplace_back(r + 3, c + 2, 2.0);
    trips.emplace_back(r + 3, c + 3, 6.0 * t1);
    trips.emplace_back(r + 3, c + 6, -2.0);
  }

  // Last two rows: p_{M-1}(T_{M-1}) = pM, v_{M-1}(T_{M-1}) = vM
  {
    const double t1 = T(M - 1);
    const double t2 = t1 * t1;
    const double t3 = t2 * t1;
    const int r = 4 * M - 2;
    const int c = 4 * (M - 1);
    trips.emplace_back(r, c + 0, 1.0);
    trips.emplace_back(r, c + 1, t1);
    trips.emplace_back(r, c + 2, t2);
    trips.emplace_back(r, c + 3, t3);

    trips.emplace_back(r + 1, c + 1, 1.0);
    trips.emplace_back(r + 1, c + 2, 2.0 * t1);
    trips.emplace_back(r + 1, c + 3, 3.0 * t2);
  }

  Eigen::SparseMatrix<double> A(N, N);
  A.setFromTriplets(trips.begin(), trips.end());
  A.makeCompressed();
  return A;
}

Eigen::MatrixX2d buildRhsMatrix(const Eigen::Vector2d& p0,
                                const Eigen::Vector2d& v0,
                                const Eigen::Vector2d& pM,
                                const Eigen::Vector2d& vM,
                                const Eigen::MatrixX2d& inner_pts,
                                int M) {
  Eigen::MatrixX2d B = Eigen::MatrixX2d::Zero(4 * M, 2);
  B.row(0) = p0.transpose();
  B.row(1) = v0.transpose();
  for (int i = 0; i < M - 1; ++i) {
    B.row(4 * i + 2) = inner_pts.row(i);
    B.row(4 * i + 3) = inner_pts.row(i);
  }
  B.row(4 * M - 2) = pM.transpose();
  B.row(4 * M - 1) = vM.transpose();
  return B;
}

}  // namespace

void CubicTrajectory::set(const Eigen::MatrixX2d& coeffs, const Eigen::VectorXd& durations) {
  coeffs_ = coeffs;
  durations_ = durations;
  const int M = static_cast<int>(durations.size());
  cum_times_.resize(M + 1);
  cum_times_(0) = 0.0;
  for (int i = 0; i < M; ++i) {
    cum_times_(i + 1) = cum_times_(i) + durations(i);
  }
  total_duration_ = (M > 0) ? cum_times_(M) : 0.0;
}

TrajectorySample CubicTrajectory::evaluate(double t, double fallback_yaw) const {
  TrajectorySample out;
  if (empty()) {
    out.yaw = fallback_yaw;
    return out;
  }
  const int M = numPieces();
  const double tc = std::clamp(t, 0.0, total_duration_);
  out.t = tc;

  int seg = M - 1;
  for (int i = 0; i < M; ++i) {
    if (tc <= cum_times_(i + 1) || i == M - 1) {
      seg = i;
      break;
    }
  }

  const double tau = std::clamp(tc - cum_times_(seg), 0.0, durations_(seg));
  const double tau2 = tau * tau;
  const double tau3 = tau2 * tau;

  const int r = 4 * seg;
  const Eigen::Vector2d c0 = coeffs_.row(r + 0).transpose();
  const Eigen::Vector2d c1 = coeffs_.row(r + 1).transpose();
  const Eigen::Vector2d c2 = coeffs_.row(r + 2).transpose();
  const Eigen::Vector2d c3 = coeffs_.row(r + 3).transpose();

  out.pos = c0 + c1 * tau + c2 * tau2 + c3 * tau3;
  out.vel = c1 + 2.0 * c2 * tau + 3.0 * c3 * tau2;
  out.acc = 2.0 * c2 + 6.0 * c3 * tau;
  out.jerk = 6.0 * c3;

  const double v_sq = out.vel.squaredNorm();
  out.v = std::sqrt(v_sq);
  if (out.v > 1e-3) {
    out.yaw = std::atan2(out.vel.y(), out.vel.x());
    out.a_tan = out.vel.dot(out.acc) / out.v;
  } else {
    // 起点/终点零速处用短前向/后向割线给平滑朝向，避免 atan2(0,0) 跳变
    const double probe = (tc + 0.05 <= total_duration_) ? (tc + 0.05) : std::max(0.0, tc - 0.05);
    if (std::abs(probe - tc) > 1e-4) {
      const double p_tau = std::clamp(probe - cum_times_(seg), 0.0, durations_(seg));
      const Eigen::Vector2d p_pos =
          c0 + c1 * p_tau + c2 * (p_tau * p_tau) + c3 * (p_tau * p_tau * p_tau);
      const Eigen::Vector2d diff = (probe > tc) ? (p_pos - out.pos) : (out.pos - p_pos);
      out.yaw = (diff.norm() > 1e-5) ? std::atan2(diff.y(), diff.x()) : fallback_yaw;
    } else {
      out.yaw = fallback_yaw;
    }
    out.a_tan = 0.0;
  }

  constexpr double kRegSq = 0.05 * 0.05;
  const double denom = v_sq + kRegSq;
  const double cross_va = out.vel.x() * out.acc.y() - out.vel.y() * out.acc.x();
  out.omega = cross_va / denom;
  const double cross_vj = out.vel.x() * out.jerk.y() - out.vel.y() * out.jerk.x();
  const double d_denom = 2.0 * out.vel.dot(out.acc);
  out.alpha = (cross_vj * denom - cross_va * d_denom) / (denom * denom);
  return out;
}

double CubicTrajectory::findClosestTime(const Eigen::Vector2d& pos, double t_hint,
                                        double window_s, double dt) const {
  if (empty()) return 0.0;
  const double lo = std::clamp(t_hint - window_s, 0.0, total_duration_);
  const double hi = std::clamp(t_hint + window_s, 0.0, total_duration_);
  double best_t = std::clamp(t_hint, 0.0, total_duration_);
  double best_d2 = (evaluate(best_t).pos - pos).squaredNorm();
  const double step = std::max(0.01, dt);
  for (double t = lo; t <= hi + 1e-6; t += step) {
    const double d2 = (evaluate(t).pos - pos).squaredNorm();
    if (d2 < best_d2) {
      best_d2 = d2;
      best_t = t;
    }
  }
  return best_t;
}

double MincoS2Optimizer::tauToTime(double tau, double min_t) {
  if (tau >= 0.0) {
    return min_t + (0.5 * tau + 1.0) * tau + 1.0;
  }
  return min_t + 1.0 / ((0.5 * tau - 1.0) * tau + 1.0);
}

double MincoS2Optimizer::timeToTau(double T, double min_t) {
  const double dt = std::max(1e-4, T - min_t);
  if (dt >= 1.0) {
    return std::sqrt(2.0 * dt - 1.0) - 1.0;
  }
  return 1.0 - std::sqrt(2.0 / dt - 1.0);
}

double MincoS2Optimizer::dTimeDTau(double tau) {
  if (tau >= 0.0) {
    return tau + 1.0;
  }
  const double den = (0.5 * tau - 1.0) * tau + 1.0;
  return (1.0 - tau) / (den * den);
}

bool MincoS2Optimizer::solveMincoS2Coefficients(const Eigen::Vector2d& p0,
                                                const Eigen::Vector2d& v0,
                                                const Eigen::Vector2d& pM,
                                                const Eigen::Vector2d& vM,
                                                const Eigen::MatrixX2d& inner_pts,
                                                const Eigen::VectorXd& durations,
                                                Eigen::MatrixX2d& out_coeffs) {
  const int M = static_cast<int>(durations.size());
  if (M < 1 || inner_pts.rows() != M - 1) return false;
  for (int i = 0; i < M; ++i) {
    if (!(durations(i) > 1e-6) || !std::isfinite(durations(i))) return false;
  }
  const Eigen::SparseMatrix<double> A = buildConstraintMatrix(durations);
  Eigen::SparseLU<Eigen::SparseMatrix<double>> lu;
  lu.analyzePattern(A);
  lu.factorize(A);
  if (lu.info() != Eigen::Success) return false;

  const Eigen::MatrixX2d B = buildRhsMatrix(p0, v0, pM, vM, inner_pts, M);
  out_coeffs = lu.solve(B);
  return lu.info() == Eigen::Success && out_coeffs.allFinite();
}

double MincoS2Optimizer::evaluateObjectiveAndGrad(const GridEsdfMap& map,
                                                  const Eigen::Vector2d& p0,
                                                  const Eigen::Vector2d& v0,
                                                  const Eigen::Vector2d& pM,
                                                  const Eigen::Vector2d& vM,
                                                  int num_pieces,
                                                  const Eigen::VectorXd& x,
                                                  Eigen::VectorXd& grad,
                                                  const std::vector<Eigen::Vector2d>* track_guide) const {
  const int M = num_pieces;
  const int n_inner = M - 1;
  grad.setZero(2 * n_inner + M);

  Eigen::MatrixX2d inner_pts(n_inner, 2);
  for (int i = 0; i < n_inner; ++i) {
    inner_pts(i, 0) = x(2 * i);
    inner_pts(i, 1) = x(2 * i + 1);
  }
  Eigen::VectorXd T(M);
  for (int i = 0; i < M; ++i) {
    T(i) = tauToTime(x(2 * n_inner + i), cfg_.min_seg_time);
  }

  const Eigen::SparseMatrix<double> A = buildConstraintMatrix(T);
  Eigen::SparseLU<Eigen::SparseMatrix<double>> lu;
  lu.analyzePattern(A);
  lu.factorize(A);
  if (lu.info() != Eigen::Success) {
    return 1e12;
  }

  const Eigen::MatrixX2d B = buildRhsMatrix(p0, v0, pM, vM, inner_pts, M);
  const Eigen::MatrixX2d C = lu.solve(B);
  if (lu.info() != Eigen::Success || !C.allFinite()) {
    return 1e12;
  }

  double total_cost = 0.0;
  Eigen::MatrixX2d gdC = Eigen::MatrixX2d::Zero(4 * M, 2);
  Eigen::VectorXd gdT = Eigen::VectorXd::Zero(M);

  const int K = std::max(2, cfg_.samples_per_seg);
  const double v_max_sq = cfg_.v_max * cfg_.v_max;
  const double a_max_sq = cfg_.a_max * cfg_.a_max;
  const double w_max_sq = cfg_.w_max * cfg_.w_max;
  const double eps_sq = cfg_.omega_eps * cfg_.omega_eps;

  for (int i = 0; i < M; ++i) {
    const double Ti = T(i);
    const double Ti2 = Ti * Ti;
    const double Ti3 = Ti2 * Ti;
    const int r = 4 * i;
    const Eigen::Vector2d c0 = C.row(r + 0).transpose();
    const Eigen::Vector2d c1 = C.row(r + 1).transpose();
    const Eigen::Vector2d c2 = C.row(r + 2).transpose();
    const Eigen::Vector2d c3 = C.row(r + 3).transpose();

    // 1. 最小加速度能量: ∫ ||a(t)||^2 dt = 4||c2||^2 T + 12 (c2·c3) T^2 + 12||c3||^2 T^3
    total_cost += 4.0 * c2.squaredNorm() * Ti + 12.0 * c2.dot(c3) * Ti2 +
                  12.0 * c3.squaredNorm() * Ti3;
    gdC.row(r + 2) += (8.0 * Ti * c2 + 12.0 * Ti2 * c3).transpose();
    gdC.row(r + 3) += (12.0 * Ti2 * c2 + 24.0 * Ti3 * c3).transpose();
    gdT(i) += 4.0 * c2.squaredNorm() + 24.0 * c2.dot(c3) * Ti + 36.0 * c3.squaredNorm() * Ti2;

    // 2. 时间正则项
    total_cost += cfg_.rho_time * Ti;
    gdT(i) += cfg_.rho_time;

    // 3. 路径采样积分约束（梯形权重）
    const double step = Ti / static_cast<double>(K);
    for (int j = 0; j <= K; ++j) {
      const double w_quad = (j == 0 || j == K) ? 0.5 : 1.0;
      const double sigma = static_cast<double>(j) / static_cast<double>(K);
      const double t = sigma * Ti;
      const double t2 = t * t;
      const double t3 = t2 * t;

      const Eigen::Vector2d pos = c0 + c1 * t + c2 * t2 + c3 * t3;
      const Eigen::Vector2d vel = c1 + 2.0 * c2 * t + 3.0 * c3 * t2;
      const Eigen::Vector2d acc = 2.0 * c2 + 6.0 * c3 * t;
      const Eigen::Vector2d jerk = 6.0 * c3;

      double phi = 0.0;
      Eigen::Vector2d dphi_dp = Eigen::Vector2d::Zero();
      Eigen::Vector2d dphi_dv = Eigen::Vector2d::Zero();
      Eigen::Vector2d dphi_da = Eigen::Vector2d::Zero();

      // (a) ESDF 实时避障惩罚（支持偏心多圆盘 SE(2) 精确伴随梯度 + 局部窗外静态软先验）
      const double v_sq = vel.squaredNorm();
      if (cfg_.w_obs > 0.0) {
        if (cfg_.use_custom_footprint && !cfg_.footprint.disks().empty()) {
          const auto& disks = cfg_.footprint.disks();
          const double eps_h = std::max(1e-3, cfg_.heading_eps);
          const double s_sq = v_sq + eps_h * eps_h;
          const double s = std::sqrt(s_sq);
          const double inv_s = 1.0 / s;
          const double inv_s3 = inv_s / s_sq;
          const Eigen::Vector2d ex = vel * inv_s;      // 近似车头单位向量 (cos yaw, sin yaw)
          const Eigen::Vector2d ey(-ex.y(), ex.x());   // 近似车左单位向量 (-sin yaw, cos yaw)
          const double disk_w = cfg_.w_obs / std::sqrt(static_cast<double>(disks.size()));

          for (const auto& d : disks) {
            const Eigen::Vector2d pk = pos + d.x * ex + d.y * ey;
            const double d_safe = d.radius + cfg_.safe_margin;
            if (d_safe <= 1e-4) continue;

            double dist = 0.0;
            Eigen::Vector2d dgrad = Eigen::Vector2d::Zero();
            double w_use = 0.0;
            if (map.hasLocalEsdf() && map.isInLocalEsdf(pk.x(), pk.y())) {
              map.queryDistanceAndGrad(pk.x(), pk.y(), dist, dgrad);
              w_use = disk_w;
            } else if (cfg_.static_obs_weight_scale > 0.0 && map.hasStaticEsdf() &&
                       map.isInStaticMap(pk.x(), pk.y())) {
              map.queryStaticDistanceAndGrad(pk.x(), pk.y(), dist, dgrad);
              w_use = disk_w * cfg_.static_obs_weight_scale;
            } else {
              continue;
            }

            const double viol = (d_safe - dist) / d_safe;
            if (viol > 0.0) {
              phi += w_use * viol * viol * viol;
              const Eigen::Vector2d gk = (-3.0 * w_use * viol * viol / d_safe) * dgrad;
              dphi_dp += gk;
              // 链式法则回传至速度 vel（使轨迹切线自动转开，防 30cm 车尾扫障）
              const Eigen::Vector2d u(d.x * gk.x() + d.y * gk.y(),
                                      -d.y * gk.x() + d.x * gk.y());
              const double uv = u.dot(vel);
              dphi_dv += u * inv_s - vel * (uv * inv_s3);
            }
          }
        } else if (map.hasLocalEsdf() && cfg_.safe_dist > 1e-4) {
          double dist = 0.0;
          Eigen::Vector2d dgrad = Eigen::Vector2d::Zero();
          map.queryDistanceAndGrad(pos.x(), pos.y(), dist, dgrad);
          const double viol = (cfg_.safe_dist - dist) / cfg_.safe_dist;
          if (viol > 0.0) {
            phi += cfg_.w_obs * viol * viol * viol;
            dphi_dp += (-3.0 * cfg_.w_obs * viol * viol / cfg_.safe_dist) * dgrad;
          }
        }
      }

      // (a2) 先验轨道弹性回轨势场（0.5 * w_track * ||pos - closest||^2，无障碍时稳贴轨道中心）
      if (track_guide != nullptr && track_guide->size() >= 2 && cfg_.w_track > 0.0) {
        Eigen::Vector2d closest = pos;
        const double d_tr = TrackSkeleton::distanceAndClosestPoint(pos, *track_guide, &closest);
        if (d_tr > 1e-6) {
          phi += 0.5 * cfg_.w_track * d_tr * d_tr;
          dphi_dp += cfg_.w_track * (pos - closest);
        }
      }

      // (b) 线速度上限惩罚（无量纲归一化 (v^2 - v_max^2) / v_max^2）
      if (cfg_.w_vel > 0.0 && v_sq > v_max_sq && v_max_sq > 1e-8) {
        const double viol = (v_sq - v_max_sq) / v_max_sq;
        phi += cfg_.w_vel * viol * viol * viol;
        dphi_dv += (6.0 * cfg_.w_vel * viol * viol / v_max_sq) * vel;
      }

      // (c) 线加速度上限惩罚（无量纲归一化）
      const double a_sq = acc.squaredNorm();
      if (cfg_.w_acc > 0.0 && a_sq > a_max_sq && a_max_sq > 1e-8) {
        const double viol = (a_sq - a_max_sq) / a_max_sq;
        phi += cfg_.w_acc * viol * viol * viol;
        dphi_da += (6.0 * cfg_.w_acc * viol * viol / a_max_sq) * acc;
      }

      // (d) 差速角速度上限惩罚（无量纲归一化）: omega = (vx*ay - vy*ax) / (v_sq + eps_sq)
      if (cfg_.w_omega > 0.0 && w_max_sq > 1e-8) {
        const double num = vel.x() * acc.y() - vel.y() * acc.x();
        const double den = v_sq + eps_sq;
        const double omega = num / den;
        const double omega_sq = omega * omega;
        if (omega_sq > w_max_sq) {
          const double viol = (omega_sq - w_max_sq) / w_max_sq;
          phi += cfg_.w_omega * viol * viol * viol;
          const double dphi_dw = (6.0 * cfg_.w_omega * viol * viol / w_max_sq) * omega;
          const Eigen::Vector2d dw_dv(
              (acc.y() * den - 2.0 * num * vel.x()) / (den * den),
              (-acc.x() * den - 2.0 * num * vel.y()) / (den * den));
          const Eigen::Vector2d dw_da(-vel.y() / den, vel.x() / den);
          dphi_dv += dphi_dw * dw_dv;
          dphi_da += dphi_dw * dw_da;
        }
      }

      if (phi > 0.0) {
        const double wt = w_quad * step;
        total_cost += wt * phi;

        // 对系数 C 的梯度
        gdC.row(r + 0) += (wt * dphi_dp).transpose();
        gdC.row(r + 1) += (wt * (dphi_dp * t + dphi_dv)).transpose();
        gdC.row(r + 2) += (wt * (dphi_dp * t2 + dphi_dv * (2.0 * t) + dphi_da * 2.0)).transpose();
        gdC.row(r + 3) +=
            (wt * (dphi_dp * t3 + dphi_dv * (3.0 * t2) + dphi_da * (6.0 * t))).transpose();

        // 对段时长 T_i 的直接梯度（含积分测度 step=T_i/K 与采样点 t=sigma*T_i 的链式法则）
        const double dphi_dt = dphi_dp.dot(vel) + dphi_dv.dot(acc) + dphi_da.dot(jerk);
        gdT(i) += (w_quad / static_cast<double>(K)) * phi + wt * sigma * dphi_dt;
      }
    }
  }

  // 4. 伴随方程反向传播：A(T)^T G = gdC
  const Eigen::SparseMatrix<double> AT = A.transpose();
  Eigen::SparseLU<Eigen::SparseMatrix<double>> luT;
  luT.analyzePattern(AT);
  luT.factorize(AT);
  if (luT.info() != Eigen::Success) {
    return 1e12;
  }
  const Eigen::MatrixX2d G = luT.solve(gdC);
  if (luT.info() != Eigen::Success || !G.allFinite()) {
    return 1e12;
  }

  // dJ/dq_{i+1} = G[4*i+2] + G[4*i+3]
  for (int i = 0; i < n_inner; ++i) {
    const Eigen::Vector2d gq = (G.row(4 * i + 2) + G.row(4 * i + 3)).transpose();
    grad(2 * i) = gq.x();
    grad(2 * i + 1) = gq.y();
  }

  // dJ/dT_i 叠加 -G^T (dA/dT_i) C
  for (int i = 0; i < M - 1; ++i) {
    const double t1 = T(i);
    const double t2 = t1 * t1;
    const int r = 4 * i;
    const Eigen::Vector2d c1 = C.row(r + 1).transpose();
    const Eigen::Vector2d c2 = C.row(r + 2).transpose();
    const Eigen::Vector2d c3 = C.row(r + 3).transpose();

    const Eigen::Vector2d vel_end = c1 + 2.0 * c2 * t1 + 3.0 * c3 * t2;
    const Eigen::Vector2d acc_end = 2.0 * c2 + 6.0 * c3 * t1;
    const Eigen::Vector2d jerk_end = 6.0 * c3;

    gdT(i) -= G.row(4 * i + 2).dot(vel_end.transpose()) +
              G.row(4 * i + 4).dot(acc_end.transpose()) +
              G.row(4 * i + 5).dot(jerk_end.transpose());
  }
  {
    const double t1 = T(M - 1);
    const double t2 = t1 * t1;
    const int r = 4 * (M - 1);
    const Eigen::Vector2d c1 = C.row(r + 1).transpose();
    const Eigen::Vector2d c2 = C.row(r + 2).transpose();
    const Eigen::Vector2d c3 = C.row(r + 3).transpose();

    const Eigen::Vector2d vel_end = c1 + 2.0 * c2 * t1 + 3.0 * c3 * t2;
    const Eigen::Vector2d acc_end = 2.0 * c2 + 6.0 * c3 * t1;

    gdT(M - 1) -= G.row(4 * M - 2).dot(vel_end.transpose()) +
                  G.row(4 * M - 1).dot(acc_end.transpose());
  }

  // 链式法则转换为无约束变量 tau 的梯度
  for (int i = 0; i < M; ++i) {
    grad(2 * n_inner + i) = gdT(i) * dTimeDTau(x(2 * n_inner + i));
  }

  return total_cost;
}

bool MincoS2Optimizer::optimize(const GridEsdfMap& map,
                                const std::vector<Eigen::Vector2d>& waypoints,
                                const Eigen::Vector2d& start_vel,
                                const Eigen::Vector2d& end_vel,
                                CubicTrajectory& out_traj,
                                const std::vector<Eigen::Vector2d>* track_guide) const {
  if (waypoints.size() < 2) return false;
  const int M = static_cast<int>(waypoints.size()) - 1;
  const int n_inner = M - 1;
  const Eigen::Vector2d p0 = waypoints.front();
  const Eigen::Vector2d pM = waypoints.back();

  Eigen::VectorXd x(2 * n_inner + M);
  for (int i = 0; i < n_inner; ++i) {
    x(2 * i) = waypoints[static_cast<size_t>(i + 1)].x();
    x(2 * i + 1) = waypoints[static_cast<size_t>(i + 1)].y();
  }
  const double v_init = std::max(0.12, 0.80 * cfg_.v_max);
  for (int i = 0; i < M; ++i) {
    const double seg_len =
        (waypoints[static_cast<size_t>(i + 1)] - waypoints[static_cast<size_t>(i)]).norm();
    const double t_init = std::max(cfg_.min_seg_time + 0.15, seg_len / v_init);
    x(2 * n_inner + i) = timeToTau(t_init, cfg_.min_seg_time);
  }

  LbfgsParams lbfgs_cfg;
  lbfgs_cfg.max_iterations = cfg_.max_iterations;
  lbfgs_cfg.g_epsilon = 1e-4;
  lbfgs_cfg.f_rel_tol = 1e-6;

  auto obj_fn = [&](const Eigen::VectorXd& cur_x, Eigen::VectorXd& cur_g) -> double {
    return evaluateObjectiveAndGrad(map, p0, start_vel, pM, end_vel, M, cur_x, cur_g, track_guide);
  };
  lbfgsMinimize(x, obj_fn, lbfgs_cfg);

  Eigen::MatrixX2d inner_pts(n_inner, 2);
  for (int i = 0; i < n_inner; ++i) {
    inner_pts(i, 0) = x(2 * i);
    inner_pts(i, 1) = x(2 * i + 1);
  }
  Eigen::VectorXd T(M);
  for (int i = 0; i < M; ++i) {
    T(i) = tauToTime(x(2 * n_inner + i), cfg_.min_seg_time);
  }

  Eigen::MatrixX2d coeffs;
  if (!solveMincoS2Coefficients(p0, start_vel, pM, end_vel, inner_pts, T, coeffs)) {
    return false;
  }
  out_traj.set(coeffs, T);
  return true;
}

}  // namespace robot_planner_mpc
