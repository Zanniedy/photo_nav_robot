#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

namespace robot_planner_mpc {

struct LbfgsParams {
  int mem_size = 8;
  int max_iterations = 60;
  double g_epsilon = 1e-4;
  double f_rel_tol = 1e-6;
  double armijo_c1 = 1e-4;
  double max_step = 10.0;
  int max_linesearch = 20;
};

struct LbfgsResult {
  bool converged = false;
  int iterations = 0;
  double final_cost = 0.0;
};

// 轻量 header-only L-BFGS（两循环递归 + Armijo 回溯线搜索），零第三方依赖
inline LbfgsResult lbfgsMinimize(
    Eigen::VectorXd& x,
    const std::function<double(const Eigen::VectorXd&, Eigen::VectorXd&)>& obj_fn,
    const LbfgsParams& params = LbfgsParams()) {
  LbfgsResult res;
  const int n = static_cast<int>(x.size());
  if (n <= 0) {
    res.converged = true;
    return res;
  }

  Eigen::VectorXd g(n), g_new(n), x_new(n), d(n);
  double f = obj_fn(x, g);
  if (!std::isfinite(f) || !g.allFinite()) {
    res.final_cost = f;
    return res;
  }

  const int m = std::max(1, params.mem_size);
  std::vector<Eigen::VectorXd> s_hist(static_cast<size_t>(m), Eigen::VectorXd::Zero(n));
  std::vector<Eigen::VectorXd> y_hist(static_cast<size_t>(m), Eigen::VectorXd::Zero(n));
  std::vector<double> rho_hist(static_cast<size_t>(m), 0.0);
  std::vector<double> alpha_buf(static_cast<size_t>(m), 0.0);
  int count = 0;
  int head = 0;

  for (int iter = 0; iter < params.max_iterations; ++iter) {
    res.iterations = iter + 1;
    const double g_norm = g.norm();
    const double x_norm = std::max(1.0, x.norm());
    if (g_norm <= params.g_epsilon * x_norm) {
      res.converged = true;
      break;
    }

    // Two-loop recursion 计算搜索方向 d = -H_k * g
    Eigen::VectorXd q = g;
    const int k_max = std::min(count, m);
    for (int i = 0; i < k_max; ++i) {
      const int idx = (head - 1 - i + m) % m;
      alpha_buf[idx] = rho_hist[idx] * s_hist[idx].dot(q);
      q.noalias() -= alpha_buf[idx] * y_hist[idx];
    }

    double gamma = 1.0;
    if (k_max > 0) {
      const int last = (head - 1 + m) % m;
      const double yy = y_hist[last].squaredNorm();
      if (yy > 1e-16) {
        gamma = s_hist[last].dot(y_hist[last]) / yy;
        gamma = std::clamp(gamma, 1e-6, 1e6);
      }
    } else if (g_norm > 1.0) {
      gamma = 1.0 / g_norm;
    }

    Eigen::VectorXd r = gamma * q;
    for (int i = k_max - 1; i >= 0; --i) {
      const int idx = (head - 1 - i + m) % m;
      const double beta = rho_hist[idx] * y_hist[idx].dot(r);
      r.noalias() += s_hist[idx] * (alpha_buf[idx] - beta);
    }

    d = -r;
    double dg = d.dot(g);
    if (!std::isfinite(dg) || dg >= 0.0) {
      // 回退负梯度方向并重置曲率记忆
      d = -g;
      dg = -g.squaredNorm();
      count = 0;
      head = 0;
    }

    double step = 1.0;
    const double d_norm = d.norm();
    if (d_norm > params.max_step) {
      step = params.max_step / d_norm;
    }

    bool accepted = false;
    double f_new = f;
    for (int ls = 0; ls < params.max_linesearch; ++ls) {
      x_new = x + step * d;
      f_new = obj_fn(x_new, g_new);
      if (std::isfinite(f_new) && g_new.allFinite() &&
          f_new <= f + params.armijo_c1 * step * dg) {
        accepted = true;
        break;
      }
      step *= 0.5;
    }

    if (!accepted) {
      break;
    }

    Eigen::VectorXd s = x_new - x;
    Eigen::VectorXd y = g_new - g;
    const double sy = s.dot(y);
    if (sy > 1e-12 * s.norm() * y.norm()) {
      s_hist[head] = s;
      y_hist[head] = y;
      rho_hist[head] = 1.0 / sy;
      head = (head + 1) % m;
      if (count < m) ++count;
    }

    const double f_prev = f;
    x = x_new;
    g = g_new;
    f = f_new;

    if (std::abs(f_prev - f) <= params.f_rel_tol * std::max(1.0, std::abs(f)) &&
        iter >= 3) {
      res.converged = true;
      break;
    }
  }

  res.final_cost = f;
  return res;
}

}  // namespace robot_planner_mpc
