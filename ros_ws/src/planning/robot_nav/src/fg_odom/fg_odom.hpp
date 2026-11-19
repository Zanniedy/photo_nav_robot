#pragma once
/*
 * 平面因子图里程计（GTSAM 固定滞后平滑，iSAM2）。不依赖 ROS，节点在 fg_odom_node.cpp
 *
 * 状态：每帧 lio 一个节点
 *   X(k)  Pose2（lio_odom 系，x y yaw）
 *   B(k)  陀螺 z 零偏（rad/s）
 *   O(s)  第 s 段 VIO 的 yaw 偏差：yaw = vio_yaw + O(s)。VIO 每次重新初始化 yaw 零点会变，断开超过 vio_gap 就开新的一段
 *
 * 因子：
 *   lio    Between(X(k-1), X(k)) = lio 帧间相对位姿。被拒帧（只转 yaw、平移没测）平移给大方差
 *   gyro   X(k).θ - X(k-1).θ = Σ(ω - B(k-1))·dt，σ² = n_g²·T + (scale·|Δθ|)²（陀螺比例误差没标过）
 *   bias   B(k) - B(k-1) 随机游走；B(0) 先验
 *   vio    X(k).θ = vio_yaw + O(s)，Huber 鲁棒核（11-01 微空 MicoVIO 已拆掉，默认关；以后接自研 VIO）
 *   zupt   整段都静止（/imu_odom/still）：Between(X(k-1), X(k)) = 0，方差很小，零偏就靠它标出来
 *
 * 位置只有 lio 一个来源：IMU 加速度积分、VIO 位置都不进来（10-31 实测都不能用）
 */
#include <gtsam/geometry/Pose2.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam_unstable/nonlinear/IncrementalFixedLagSmoother.h>

#include <chrono>
#include <cmath>
#include <deque>
#include <limits>
#include <memory>

namespace fg_odom {

using gtsam::symbol_shorthand::B;
using gtsam::symbol_shorthand::O;
using gtsam::symbol_shorthand::X;

inline double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// X2.θ - X1.θ = Δθ_raw - b·T
class GyroYawFactor : public gtsam::NoiseModelFactor3<gtsam::Pose2, gtsam::Pose2, double> {
public:
    GyroYawFactor(gtsam::Key x1, gtsam::Key x2, gtsam::Key b, double dtheta, double T,
                  const gtsam::SharedNoiseModel& model)
        : NoiseModelFactor3(model, x1, x2, b), dtheta_(dtheta), T_(T) {}

    gtsam::Vector evaluateError(const gtsam::Pose2& x1, const gtsam::Pose2& x2, const double& b,
                                boost::optional<gtsam::Matrix&> H1 = boost::none,
                                boost::optional<gtsam::Matrix&> H2 = boost::none,
                                boost::optional<gtsam::Matrix&> H3 = boost::none) const override {
        // Pose2 的局部坐标里 θ 分量就是第 3 维，retract 时 θ 直接相加
        if (H1) *H1 = (gtsam::Matrix(1, 3) << 0, 0, -1).finished();
        if (H2) *H2 = (gtsam::Matrix(1, 3) << 0, 0, 1).finished();
        if (H3) *H3 = (gtsam::Matrix(1, 1) << T_).finished();
        return (gtsam::Vector(1) << wrap(x2.theta() - x1.theta() - (dtheta_ - b * T_))).finished();
    }
    gtsam::NonlinearFactor::shared_ptr clone() const override {
        return boost::static_pointer_cast<gtsam::NonlinearFactor>(
            gtsam::NonlinearFactor::shared_ptr(new GyroYawFactor(*this)));
    }

private:
    double dtheta_, T_;
};

// X.θ = vio_yaw + O
class VioYawFactor : public gtsam::NoiseModelFactor2<gtsam::Pose2, double> {
public:
    VioYawFactor(gtsam::Key x, gtsam::Key o, double vio_yaw, const gtsam::SharedNoiseModel& model)
        : NoiseModelFactor2(model, x, o), vio_(vio_yaw) {}

    gtsam::Vector evaluateError(const gtsam::Pose2& x, const double& o,
                                boost::optional<gtsam::Matrix&> H1 = boost::none,
                                boost::optional<gtsam::Matrix&> H2 = boost::none) const override {
        if (H1) *H1 = (gtsam::Matrix(1, 3) << 0, 0, 1).finished();
        if (H2) *H2 = (gtsam::Matrix(1, 1) << -1).finished();
        return (gtsam::Vector(1) << wrap(x.theta() - vio_ - o)).finished();
    }
    gtsam::NonlinearFactor::shared_ptr clone() const override {
        return boost::static_pointer_cast<gtsam::NonlinearFactor>(
            gtsam::NonlinearFactor::shared_ptr(new VioYawFactor(*this)));
    }

private:
    double vio_;
};

struct Params {
    double lag = 3.0;               // s，滑窗长度
    double lio_sigma_xy = 0.02;     // m，每帧 lio 相对平移
    double lio_sigma_yaw = 0.02;    // rad（~1.1°），每帧 lio 相对 yaw
    double lio_rej_sigma_xy = 1.0;  // m，被拒帧的平移
    double gyro_noise = 0.003;      // rad/√s，陀螺白噪声（静止实测 0.07°/s@200Hz，相邻采样强相关，放大用）
    double gyro_scale = 0.02;       // 陀螺比例误差（10-30：300s 转 731° 差约 5°，没真值，按 2% 给）
    double bias_rw = 1e-4;          // rad/s/√s，零偏随机游走
    double bias_prior = 0.01;       // rad/s（~0.6°/s），开机零偏先验
    double vio_sigma_yaw = 0.05;    // rad（~3°），10-31 实测每转 90° 和 lio 差 ≤7°
    double vio_huber = 1.345;
    double vio_gap = 0.5;           // s，/vio/yaw 断开超过这么久就当 VIO 重新初始化，开新的一段
    double vio_max_dt = 0.06;       // s，离 lio 帧最近的 vio 样本超过这个时间差就不用
    double zupt_sigma_xy = 0.002;   // m
    double zupt_sigma_yaw = 0.0005; // rad
    bool use_gyro = true, use_vio = false, use_zupt = true;   // use_vio：/vio/yaw 现在没人发
};

struct Stats {
    long nodes = 0, vio_factors = 0, zupt_factors = 0, lio_rejected = 0;
    int vio_sessions = 0;
    double solve_ms = 0.0;
};

class FgOdom {
public:
    explicit FgOdom(const Params& p = Params()) : p_(p) { reset(); }

    void reset() {
        gtsam::ISAM2Params ip;
        ip.relinearizeThreshold = 0.01;
        ip.relinearizeSkip = 1;
        smoother_ = std::make_unique<gtsam::IncrementalFixedLagSmoother>(p_.lag, ip);
        gyro_.clear();
        vio_.clear();
        k_ = -1;
        session_ = -1;
        vio_key_session_ = -1;
        last_vio_t_ = -1e18;
        still_since_ = std::numeric_limits<double>::infinity();
        stats_ = Stats();
    }

    // 陀螺 z（rad/s，ROS 约定），时间要单调
    void add_gyro(double t, double wz) {
        if (!gyro_.empty() && t <= gyro_.back().t) return;
        gyro_.push_back({t, wz});
        while (gyro_.size() > 2 && gyro_[1].t < t - 5.0) gyro_.pop_front();
    }

    // VIO yaw（rad，ROS 约定）。断开超过 vio_gap 就开新的一段
    void add_vio(double t, double yaw) {
        if (t <= last_vio_t_) return;
        if (t - last_vio_t_ > p_.vio_gap) ++session_;
        last_vio_t_ = t;
        vio_.push_back({t, yaw, session_});
        while (vio_.size() > 2 && vio_.front().t < t - 5.0) vio_.pop_front();
    }

    // 静止状态（/imu_odom/still 变化时发）
    void set_still(double t, bool still) {
        if (still && !std::isfinite(still_since_)) still_since_ = t;
        if (!still) still_since_ = std::numeric_limits<double>::infinity();
    }

    // lio 一帧：返回 true 表示估计更新了
    bool add_lio(double t, const gtsam::Pose2& lio, bool valid) {
        gtsam::NonlinearFactorGraph g;
        gtsam::Values v;
        gtsam::FixedLagSmoother::KeyTimestampMap ts;
        if (k_ < 0) {
            k_ = 0;
            g.add(gtsam::PriorFactor<gtsam::Pose2>(X(0), lio, gtsam::noiseModel::Isotropic::Sigma(3, 1e-3)));
            g.add(gtsam::PriorFactor<double>(B(0), 0.0, gtsam::noiseModel::Isotropic::Sigma(1, p_.bias_prior)));
            v.insert(X(0), lio);
            v.insert(B(0), 0.0);
            ts[X(0)] = t;
            ts[B(0)] = t;
            est_ = lio;
            bias_ = 0.0;
        } else {
            if (t <= t_) return false;
            const long k = k_ + 1;
            const double T = t - t_;
            const gtsam::Pose2 d = last_lio_.between(lio);
            const auto lio_noise = gtsam::noiseModel::Diagonal::Sigmas(
                (gtsam::Vector(3) << (valid ? p_.lio_sigma_xy : p_.lio_rej_sigma_xy),
                 (valid ? p_.lio_sigma_xy : p_.lio_rej_sigma_xy), p_.lio_sigma_yaw).finished());
            if (!valid) ++stats_.lio_rejected;
            g.add(gtsam::BetweenFactor<gtsam::Pose2>(X(k_), X(k), d, lio_noise));

            double pred_dtheta = d.theta();
            if (p_.use_gyro && have_gyro(t_, t)) {
                const double raw = integrate_gyro(t_, t);
                const double s = std::sqrt(p_.gyro_noise * p_.gyro_noise * T +
                                           std::pow(p_.gyro_scale * raw, 2));
                g.add(GyroYawFactor(X(k_), X(k), B(k_), raw, T, gtsam::noiseModel::Isotropic::Sigma(1, s)));
                pred_dtheta = raw - bias_ * T;
            }
            g.add(gtsam::BetweenFactor<double>(B(k_), B(k), 0.0,
                                               gtsam::noiseModel::Isotropic::Sigma(1, p_.bias_rw * std::sqrt(T))));
            if (p_.use_zupt && still_since_ <= t_) {
                g.add(gtsam::BetweenFactor<gtsam::Pose2>(
                    X(k_), X(k), gtsam::Pose2(),
                    gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector(3) << p_.zupt_sigma_xy, p_.zupt_sigma_xy,
                                                         p_.zupt_sigma_yaw).finished())));
                ++stats_.zupt_factors;
            }
            const gtsam::Pose2 init = est_ * gtsam::Pose2(d.x(), d.y(), pred_dtheta);
            v.insert(X(k), init);
            v.insert(B(k), bias_);
            ts[X(k)] = t;
            ts[B(k)] = t;

            if (p_.use_vio) {
                const Vio* m = nearest_vio(t);
                if (m) {
                    if (m->session != vio_key_session_) {   // 新的一段：偏差按当前预测初始化
                        vio_key_session_ = m->session;
                        ++stats_.vio_sessions;
                        v.insert(O(m->session), wrap(init.theta() - m->yaw));
                    }
                    ts[O(m->session)] = t;   // 一直在用就不让它滑出窗口
                    g.add(VioYawFactor(X(k), O(m->session), m->yaw,
                                       gtsam::noiseModel::Robust::Create(
                                           gtsam::noiseModel::mEstimator::Huber::Create(p_.vio_huber),
                                           gtsam::noiseModel::Isotropic::Sigma(1, p_.vio_sigma_yaw))));
                    ++stats_.vio_factors;
                }
            }
            k_ = k;
        }

        const auto t0 = std::chrono::steady_clock::now();
        smoother_->update(g, v, ts);
        stats_.solve_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        est_ = smoother_->calculateEstimate<gtsam::Pose2>(X(k_));
        bias_ = smoother_->calculateEstimate<double>(B(k_));
        ++stats_.nodes;
        t_ = t;
        last_lio_ = lio;
        return true;
    }

    const gtsam::Pose2& pose() const { return est_; }
    double bias() const { return bias_; }
    double time() const { return t_; }
    double vio_offset() const {
        if (vio_key_session_ < 0) return 0.0;
        try {
            return smoother_->calculateEstimate<double>(O(vio_key_session_));
        } catch (...) {
            return 0.0;
        }
    }
    const Stats& stats() const { return stats_; }
    // 最新陀螺（扣零偏），给 twist.angular.z
    double rate() const { return gyro_.empty() ? 0.0 : gyro_.back().w - bias_; }

private:
    struct Gyro { double t, w; };
    struct Vio { double t, yaw; int session; };

    bool have_gyro(double a, double b) const {
        return gyro_.size() >= 2 && gyro_.front().t <= a + 0.05 && gyro_.back().t >= b - 0.05;
    }

    // ∫ω dt over [a, b]，样本间线性插值，两头外推用最近的样本
    double integrate_gyro(double a, double b) const {
        auto w_at = [&](double t) {
            if (t <= gyro_.front().t) return gyro_.front().w;
            if (t >= gyro_.back().t) return gyro_.back().w;
            std::size_t lo = 0, hi = gyro_.size() - 1;
            while (hi - lo > 1) {
                const std::size_t mid = (lo + hi) / 2;
                (gyro_[mid].t <= t ? lo : hi) = mid;
            }
            const double r = (t - gyro_[lo].t) / (gyro_[hi].t - gyro_[lo].t);
            return gyro_[lo].w + r * (gyro_[hi].w - gyro_[lo].w);
        };
        double s = 0.0, prev_t = a, prev_w = w_at(a);
        for (const auto& g : gyro_) {
            if (g.t <= a) continue;
            if (g.t >= b) break;
            s += 0.5 * (prev_w + g.w) * (g.t - prev_t);
            prev_t = g.t;
            prev_w = g.w;
        }
        s += 0.5 * (prev_w + w_at(b)) * (b - prev_t);
        return s;
    }

    const Vio* nearest_vio(double t) const {
        const Vio* best = nullptr;
        double bd = p_.vio_max_dt;
        for (const auto& m : vio_) {
            const double d = std::abs(m.t - t);
            if (d <= bd) { bd = d; best = &m; }
        }
        return best;
    }

    Params p_;
    std::unique_ptr<gtsam::IncrementalFixedLagSmoother> smoother_;
    std::deque<Gyro> gyro_;
    std::deque<Vio> vio_;
    long k_ = -1;
    int session_ = -1, vio_key_session_ = -1;
    double t_ = 0.0, last_vio_t_ = -1e18, still_since_ = 0.0;
    gtsam::Pose2 est_, last_lio_;
    double bias_ = 0.0;
    Stats stats_;
};

}  // namespace fg_odom
