#pragma once
/*
 * 激光 / 视觉 / 惯性 紧耦合里程计后端（GTSAM 固定滞后平滑 iSAM2，不依赖 ROS）
 *
 * 世界系 W：重力对齐（z 朝上），原点和 yaw 是初始化时刻的 IMU 位姿
 * 变量：每个关键帧 X(k) Pose3 = T_W_imu、V(k) 世界系速度、B(k) IMU 零偏；每个地标 L(j) 世界系 Point3
 * 因子（增量加进 iSAM2，滑出 lag 的变量由平滑器边缘化，信息不丢）：
 *   imu     CombinedImuFactor（预积分 + 零偏随机游走）
 *   vision  GenericProjectionFactor（Huber）：地标在 ≥ min_obs 个关键帧里看到、视差角够、重投影误差小才进图
 *   lio     相邻关键帧之间 /lio_odom 的平面相对运动（x y yaw，在前一帧的 yaw 系里）；lio 晚到，到了再补；被拒帧只信 yaw
 *   planar  软约束：z = z0、roll/pitch = 初始值、v_z = 0（地面机器人，可关）
 *   zupt    前后两个关键帧都静止：速度 = 0，相对位姿 = 单位
 *   loop    局部回环（loop_closure.hpp）：当前关键帧 x / y / yaw = PnP 位姿（Huber）
 * 初始化：开机静止 init_time 秒，陀螺均值 → 陀螺零偏，加速度均值 → 重力方向（调平）和 |g|
 * imu_link 和 base_link 当成同一个系（lio 的相对运动直接当 IMU 的用；安装倾角 ~4° 只影响很小）
 *
 * 11-01 第一版是「每个关键帧整个窗口重建 + 最老帧固定方差先验」，合成绕圈测试 10m 漂 1.5m（尺度慢慢塌）、
 * 板子上一次优化 470ms，所以改成这一版
 */
#include <gtsam/base/numericalDerivative.h>
#include <gtsam/geometry/Cal3_S2.h>
#include <gtsam/geometry/PinholeCamera.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/triangulation.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/NavState.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/ProjectionFactor.h>
#include <gtsam_unstable/nonlinear/IncrementalFixedLagSmoother.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <map>
#include <memory>
#include <stdexcept>
#include <vector>

#include "frontend.hpp"
#include "loop_closure.hpp"

namespace vio {

using gtsam::symbol_shorthand::B;
using gtsam::symbol_shorthand::L;
using gtsam::symbol_shorthand::V;
using gtsam::symbol_shorthand::X;

inline double wrap_pi(double a) { return std::remainder(a, 2 * M_PI); }

// z = z0，roll = r0，pitch = p0（世界系重力对齐，地面平的时候车体倾角不变）
class PlanarFactor : public gtsam::NoiseModelFactor1<gtsam::Pose3> {
public:
    PlanarFactor(gtsam::Key k, double z0, double r0, double p0, const gtsam::SharedNoiseModel& m)
        : NoiseModelFactor1(m, k), z0_(z0), r0_(r0), p0_(p0) {}
    gtsam::Vector evaluateError(const gtsam::Pose3& x, boost::optional<gtsam::Matrix&> H = boost::none) const override {
        const auto f = [this](const gtsam::Pose3& p) { return err(p); };
        if (H) *H = gtsam::numericalDerivative11<gtsam::Vector3, gtsam::Pose3>(f, x, 1e-6);
        return err(x);
    }
    gtsam::NonlinearFactor::shared_ptr clone() const override {
        return gtsam::NonlinearFactor::shared_ptr(new PlanarFactor(*this));
    }

private:
    gtsam::Vector3 err(const gtsam::Pose3& p) const {
        const gtsam::Vector3 rpy = p.rotation().rpy();
        return gtsam::Vector3(p.z() - z0_, wrap_pi(rpy(0) - r0_), wrap_pi(rpy(1) - p0_));
    }
    double z0_, r0_, p0_;
};

// x、y、yaw = 目标（局部回环）
class XyYawFactor : public gtsam::NoiseModelFactor1<gtsam::Pose3> {
public:
    XyYawFactor(gtsam::Key k, const gtsam::Pose3& target, const gtsam::SharedNoiseModel& m)
        : NoiseModelFactor1(m, k), x_(target.x()), y_(target.y()), yaw_(target.rotation().yaw()) {}
    gtsam::Vector evaluateError(const gtsam::Pose3& p, boost::optional<gtsam::Matrix&> H = boost::none) const override {
        const auto f = [this](const gtsam::Pose3& q) { return err(q); };
        if (H) *H = gtsam::numericalDerivative11<gtsam::Vector3, gtsam::Pose3>(f, p, 1e-6);
        return err(p);
    }
    gtsam::NonlinearFactor::shared_ptr clone() const override {
        return gtsam::NonlinearFactor::shared_ptr(new XyYawFactor(*this));
    }

private:
    gtsam::Vector3 err(const gtsam::Pose3& p) const {
        return gtsam::Vector3(p.x() - x_, p.y() - y_, wrap_pi(p.rotation().yaw() - yaw_));
    }
    double x_, y_, yaw_;
};

// 平面相对运动：Rz(-yaw_a)·(p_b - p_a) = d_xy，yaw_b - yaw_a = d_yaw（lio）
class PlanarBetweenFactor : public gtsam::NoiseModelFactor2<gtsam::Pose3, gtsam::Pose3> {
public:
    PlanarBetweenFactor(gtsam::Key a, gtsam::Key b, const gtsam::Pose2& d, const gtsam::SharedNoiseModel& m)
        : NoiseModelFactor2(m, a, b), d_(d) {}
    gtsam::Vector evaluateError(const gtsam::Pose3& a, const gtsam::Pose3& b,
                                boost::optional<gtsam::Matrix&> Ha = boost::none,
                                boost::optional<gtsam::Matrix&> Hb = boost::none) const override {
        const auto f = [this](const gtsam::Pose3& x, const gtsam::Pose3& y) { return err(x, y); };
        if (Ha) *Ha = gtsam::numericalDerivative21<gtsam::Vector3, gtsam::Pose3, gtsam::Pose3>(f, a, b, 1e-6);
        if (Hb) *Hb = gtsam::numericalDerivative22<gtsam::Vector3, gtsam::Pose3, gtsam::Pose3>(f, a, b, 1e-6);
        return err(a, b);
    }
    gtsam::NonlinearFactor::shared_ptr clone() const override {
        return gtsam::NonlinearFactor::shared_ptr(new PlanarBetweenFactor(*this));
    }

private:
    gtsam::Vector3 err(const gtsam::Pose3& a, const gtsam::Pose3& b) const {
        const double ya = a.rotation().yaw(), c = std::cos(ya), s = std::sin(ya);
        const double dx = b.x() - a.x(), dy = b.y() - a.y();
        return gtsam::Vector3(c * dx + s * dy - d_.x(), -s * dx + c * dy - d_.y(),
                              wrap_pi(b.rotation().yaw() - ya - d_.theta()));
    }
    gtsam::Pose2 d_;
};

// v_z = 0
class VzFactor : public gtsam::NoiseModelFactor1<gtsam::Vector3> {
public:
    VzFactor(gtsam::Key k, const gtsam::SharedNoiseModel& m) : NoiseModelFactor1(m, k) {}
    gtsam::Vector evaluateError(const gtsam::Vector3& v, boost::optional<gtsam::Matrix&> H = boost::none) const override {
        if (H) *H = (gtsam::Matrix(1, 3) << 0, 0, 1).finished();
        return (gtsam::Vector(1) << v(2)).finished();
    }
    gtsam::NonlinearFactor::shared_ptr clone() const override {
        return gtsam::NonlinearFactor::shared_ptr(new VzFactor(*this));
    }
};

struct EstimatorParams {
    gtsam::Pose3 T_imu_cam;              // 相机在 IMU 系下的位姿（光学系：z 出镜头、x 向右、y 向下）
    // IMU 噪声（连续时间密度）。底盘 IMU 静止实测 gyro std ~0.12°/s、acc ~0.015m/s² @200Hz（5 帧平均、强相关），放大用
    double gyro_noise = 2e-3, acc_noise = 2e-2;       // rad/s/√Hz, m/s²/√Hz
    double gyro_bias_rw = 2e-5, acc_bias_rw = 5e-4;
    double imu_max_linear_acc = 5.0, imu_max_gyro_norm = 1.0;
    double init_time = 1.0;              // s，开机静止标定
    double init_max_gyro = 0.05;         // rad/s，静止判据（单帧尖峰 5 帧平均后约 0.027）
    bool use_vision = true;
    double pix_sigma = 1.5;              // px
    double huber_k = 1.345;
    double fx = 700.0;                   // 理想针孔的焦距（观测 = fx·归一化坐标）
    double lag = 6.0;                    // s，固定滞后平滑的窗口
    int min_obs = 3;                     // 地标至少在几个关键帧里看到才进图
    double min_parallax_deg = 1.5;       // 三角化：观测射线最大夹角
    double max_tri_err_px = 3.0;         // 三角化后各观测重投影误差上限
    int max_new_landmarks = 60;          // 每个关键帧最多新加几个地标
    double kf_min_dt = 0.1, kf_max_dt = 0.5, kf_parallax = 30.0;   // 关键帧：视差 px 或者最长间隔
    double kf_still_dt = 0.5;            // 静止时关键帧最长间隔
    bool use_lio = true;
    double lio_sigma_xy = 0.01, lio_sigma_xy_per_m = 0.02;          // m，m/m（相对运动越长越不准）
    double lio_sigma_yaw = 0.005, lio_sigma_yaw_per_rad = 0.02;     // rad，rad/rad
    double lio_rej_sigma_xy = 1.0;       // 区间里有被拒帧：平移基本不信
    double lio_max_wait = 1.0;           // s，lio 晚到最多等这么久，过了就不要这段了
    bool planar = true;
    double planar_z = 0.02, planar_rp = 0.02, planar_vz = 0.02;     // m, rad, m/s
    bool zupt = true;
    double zupt_v = 0.005, zupt_rot = 0.002, zupt_pos = 0.002;
    double prior_rot = 1e-3, prior_pos = 1e-3, prior_vel = 0.01, prior_ba = 0.02, prior_bg = 0.002;
    double max_speed = 2.0;              // m/s，超过当发散，重来
    double landmark_max_dist = 20.0;
    LoopParams loop;
    double loop_sigma_xy = 0.05, loop_sigma_yaw = 0.03;
    double loop_db_skip = 5.0;           // s，初始化后这么久内的关键帧不进回环库
};

struct EstimatorStats {
    int keyframes = 0, landmarks = 0, new_landmarks = 0, vision_factors = 0, lio_pending = 0;
    // 三角化被拒（累计）：观测关键帧不够 / 三角化异常 / 深度不对 / 重投影误差大 / 视差角小；最近一次被拒的重投影误差中位数
    long tri_few = 0, tri_fail = 0, tri_depth = 0, tri_reproj = 0, tri_parallax = 0, tri_ready = 0;
    double tri_err_med = 0.0, tri_ang_med = 0.0;
    long lio_factors = 0, lio_dropped = 0;
    long imu_rejected = 0;
    double solve_ms = 0.0;
    long resets = 0, total_kf = 0;
};

class Estimator {
public:
    enum class State { kWaitStill, kRunning };

    explicit Estimator(const EstimatorParams& p) : p_(p), loop_(p.loop, p.fx, p.T_imu_cam) {
        if (!std::isfinite(p_.imu_max_linear_acc) || p_.imu_max_linear_acc <= 0.0 ||
            !std::isfinite(p_.imu_max_gyro_norm) || p_.imu_max_gyro_norm <= 0.0)
            throw std::invalid_argument("IMU norm limits must be finite and positive");
        K_ = boost::make_shared<gtsam::Cal3_S2>(p_.fx, p_.fx, 0.0, 0.0, 0.0);
        pix_ = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(p_.huber_k),
                                                 gtsam::noiseModel::Isotropic::Sigma(2, p_.pix_sigma));
        reset();
    }

    void reset() {
        state_ = State::kWaitStill;
        kfs_.clear();
        imu_.clear();
        tracks_.clear();
        est_.clear();
        smoother_.reset();
        lio_pending_.clear();
        next_key_ = 0;
        next_lm_ = 0;
        last_frame_t_ = -1.0;
        loop_.clear();
    }

    State state() const { return state_; }
    const EstimatorStats& stats() const { return stats_; }
    const char* reason() const { return reason_; }
    const LoopStats& loop_stats() const { return loop_.stats(); }
    std::size_t loop_db_size() const { return loop_.size(); }

    bool add_imu(double t, const gtsam::Vector3& acc, const gtsam::Vector3& gyro) {
        if (!std::isfinite(t) || !acc.allFinite() || !gyro.allFinite() ||
            gyro.norm() > p_.imu_max_gyro_norm ||
            (!imu_.empty() && t <= imu_.back().t)) {
            ++stats_.imu_rejected;
            return false;
        }
        const double linear_acc = state_ == State::kRunning
            ? (acc - gravity_in_body(t)).norm() : std::abs(acc.norm() - 9.81);
        if (!std::isfinite(linear_acc) || linear_acc > p_.imu_max_linear_acc) {
            ++stats_.imu_rejected;
            return false;
        }
        imu_.push_back({t, acc, gyro});
        while (imu_.size() > 2 && imu_.front().t < t - 15.0) imu_.pop_front();
        if (state_ == State::kWaitStill) try_init(t);
        return true;
    }

    // /lio_odom：平面位姿（lio 自己的系，只用相对运动），valid = 不是被拒帧
    void add_lio(double t, double x, double y, double yaw, bool valid) {
        if (!lio_.empty() && t <= lio_.back().t) return;
        lio_.push_back({t, gtsam::Pose2(x, y, yaw), valid});
        while (lio_.size() > 2 && lio_.front().t < t - 15.0) lio_.pop_front();
    }

    void set_still(bool s) { still_ = s; }
    double imu_latest() const { return imu_.empty() ? -1.0 : imu_.back().t; }
    gtsam::Vector3 latest_gyro() const { return imu_.empty() ? gtsam::Vector3::Zero() : imu_.back().gyro; }

    // 每帧调用。返回 true = 这一帧当了关键帧并优化过
    bool add_frame(double t, const std::vector<Feature>& feats) {
        if (state_ != State::kRunning || t <= last_frame_t_) return false;
        last_frame_t_ = t;
        using namespace gtsam;
        NonlinearFactorGraph g;
        Values v;
        FixedLagSmoother::KeyTimestampMap ts;
        if (kfs_.empty()) {
            const uint64_t k = new_kf(t, feats);
            g.add(PriorFactor<Pose3>(X(k), init_nav_.pose(),
                                     noiseModel::Diagonal::Sigmas((Vector6() << Vector3::Constant(p_.prior_rot),
                                                                   Vector3::Constant(p_.prior_pos)).finished())));
            g.add(PriorFactor<Vector3>(V(k), init_nav_.v(), noiseModel::Isotropic::Sigma(3, p_.prior_vel)));
            g.add(PriorFactor<imuBias::ConstantBias>(
                B(k), init_bias_,
                noiseModel::Diagonal::Sigmas((Vector6() << Vector3::Constant(p_.prior_ba),
                                              Vector3::Constant(p_.prior_bg)).finished())));
            v.insert(X(k), init_nav_.pose());
            v.insert(V(k), init_nav_.v());
            v.insert(B(k), init_bias_);
            add_planar(g, k);
            ts[X(k)] = ts[V(k)] = ts[B(k)] = t;
            return update(g, v, ts, t);
        }
        const Kf& last = kfs_.back();
        const double dt = t - last.t;
        if (dt < p_.kf_min_dt) return false;
        const double par = p_.use_vision ? parallax_to(last, feats) : 0.0;
        const bool idle = still_ && last.still && par < p_.kf_parallax;
        if (idle ? dt < p_.kf_still_dt : (dt < p_.kf_max_dt && par < p_.kf_parallax)) return false;
        const auto b_last = bias_of(last.key);
        const auto pim = preintegrate(last.t, t, b_last);
        if (!pim) return false;
        const NavState pred = pim->predict(nav_of(last.key), b_last);
        const uint64_t a = last.key;
        const double ta = last.t;
        const bool a_still = last.still;
        const uint64_t k = new_kf(t, feats);
        g.add(CombinedImuFactor(X(a), V(a), X(k), V(k), B(a), B(k), *pim));
        v.insert(X(k), pred.pose());
        v.insert(V(k), pred.v());
        v.insert(B(k), b_last);
        ts[X(k)] = ts[V(k)] = ts[B(k)] = t;
        add_planar(g, k);
        if (p_.zupt && a_still && kfs_.back().still) {
            g.add(PriorFactor<Vector3>(V(k), Vector3::Zero(), noiseModel::Isotropic::Sigma(3, p_.zupt_v)));
            g.add(BetweenFactor<Pose3>(X(a), X(k), Pose3(),
                                       noiseModel::Diagonal::Sigmas((Vector6() << Vector3::Constant(p_.zupt_rot),
                                                                     Vector3::Constant(p_.zupt_pos)).finished())));
        }
        if (p_.use_lio) lio_pending_.push_back({a, k, ta, t});
        add_pending_lio(g, t);
        if (p_.use_vision) add_vision(g, v, ts, k, pred.pose(), t);
        return update(g, v, ts, t);
    }

    // add_frame 返回 true 后调用：给最新关键帧挂 ORB 描述子（ids[i] 对应 desc 第 i 行），顺便查回环
    // 返回 true = 加了回环约束
    bool attach_descriptors(const std::vector<int64_t>& ids, const cv::Mat& desc) {
        if (state_ != State::kRunning || kfs_.empty() || desc.rows != static_cast<int>(ids.size())) return false;
        Kf& k = kfs_.back();
        std::vector<cv::Point2f> uv;
        for (const auto id : ids) {
            const auto it = k.obs.find(id);
            if (it == k.obs.end()) return false;
            uv.emplace_back(static_cast<float>(it->second.x()), static_cast<float>(it->second.y()));
        }
        k.desc_ids = ids;
        k.desc = desc.clone();
        const auto c = loop_.query(k.t, est_.at<gtsam::Pose3>(X(k.key)), uv, k.desc);
        if (!c) return false;
        gtsam::NonlinearFactorGraph g;
        g.add(XyYawFactor(X(k.key), c->T_loop,
                          gtsam::noiseModel::Robust::Create(
                              gtsam::noiseModel::mEstimator::Huber::Create(p_.huber_k),
                              gtsam::noiseModel::Diagonal::Sigmas(
                                  gtsam::Vector3(p_.loop_sigma_xy, p_.loop_sigma_xy, p_.loop_sigma_yaw)))));
        update(g, gtsam::Values(), {}, k.t);
        return true;
    }

    // 导航输出用：最新关键帧状态 + 它的时间
    bool latest_kf(gtsam::NavState& out, double& t_kf) const {
        if (state_ != State::kRunning || kfs_.empty() || !est_.exists(X(kfs_.back().key))) return false;
        out = nav_of(kfs_.back().key);
        t_kf = kfs_.back().t;
        return true;
    }
    // lio 在 [t0, t1] 的平面相对运动（t0 的车体系里），t1 超出 lio 数据就截到最后一条
    bool lio_delta(double t0, double t1, gtsam::Pose2& d, double& t_used) const {
        if (lio_.size() < 2) return false;
        t_used = std::min(t1, lio_.back().t);
        gtsam::Pose2 a, b;
        if (!lio_at(t0, a) || !lio_at(t_used, b)) return false;
        d = a.between(b);
        return true;
    }

    // 最新状态：最后一个关键帧往后用 IMU 推到 t
    bool latest(double t, gtsam::NavState& out, gtsam::imuBias::ConstantBias* bias = nullptr) const {
        if (state_ != State::kRunning || kfs_.empty() || !est_.exists(X(kfs_.back().key))) return false;
        const Kf& k = kfs_.back();
        out = nav_of(k.key);
        const auto b = bias_of(k.key);
        if (bias) *bias = b;
        if (t > k.t) {
            const auto pim = preintegrate(k.t, t, b);
            if (pim) out = pim->predict(out, b);
        }
        return true;
    }

private:
    struct Imu { double t; gtsam::Vector3 acc, gyro; };
    struct Lio { double t; gtsam::Pose2 pose; bool valid; };
    struct LioPending { uint64_t a, b; double ta, tb; };
    struct Kf {
        double t;
        uint64_t key;
        std::map<int64_t, gtsam::Point2> obs;     // 特征 id → fx·归一化坐标（理想针孔像素，主点 0）
        std::map<int64_t, cv::Point2f> px;
        bool still = false;
        std::vector<int64_t> desc_ids;            // 回环用
        cv::Mat desc;
        bool in_db = false;
    };
    struct Track {
        std::vector<std::pair<uint64_t, gtsam::Point2>> obs;   // (关键帧 key, 观测)
        bool inserted = false;
        uint64_t lm = 0;          // 地标变量编号
        double last_t = 0.0;
    };

    gtsam::Vector3 gravity_in_body(double time) const {
        auto rotation = init_nav_.pose().rotation();
        auto gyro_bias = init_bias_.gyroscope();
        double start_time = init_t_;
        if (!kfs_.empty() && est_.exists(X(kfs_.back().key))) {
            rotation = nav_of(kfs_.back().key).pose().rotation();
            gyro_bias = bias_of(kfs_.back().key).gyroscope();
            start_time = kfs_.back().t;
        }
        for (std::size_t index = 0; index < imu_.size(); ++index) {
            const double end_time = index + 1 < imu_.size() ? std::min(time, imu_[index + 1].t) : time;
            const double duration = end_time - std::max(start_time, imu_[index].t);
            if (duration > 0.0)
                rotation = rotation * gtsam::Rot3::Expmap((imu_[index].gyro - gyro_bias) * duration);
            if (end_time >= time) break;
        }
        return rotation.unrotate(gtsam::Vector3(0.0, 0.0, g_));
    }

    void try_init(double t) {
        std::vector<Imu> buf;
        for (auto it = imu_.rbegin(); it != imu_.rend() && it->t >= t - p_.init_time; ++it) buf.push_back(*it);
        if (buf.size() < 50 || imu_.front().t > t - p_.init_time) return;
        gtsam::Vector3 ma = gtsam::Vector3::Zero(), mg = gtsam::Vector3::Zero();
        for (const auto& m : buf) { ma += m.acc; mg += m.gyro; }
        ma /= buf.size();
        mg /= buf.size();
        for (const auto& m : buf)
            if ((m.gyro - mg).norm() > p_.init_max_gyro || std::abs(m.acc.norm() - ma.norm()) > 0.3) {
                reason_ = "等静止（初始化）";
                return;
            }
        g_ = ma.norm();
        const gtsam::Vector3 up = ma.normalized(), z(0, 0, 1);
        const gtsam::Vector3 ax = up.cross(z);
        const double s = ax.norm(), c = up.dot(z);
        gtsam::Rot3 R = s < 1e-9 ? gtsam::Rot3() : gtsam::Rot3::AxisAngle(gtsam::Unit3(ax / s), std::atan2(s, c));
        const gtsam::Vector3 rpy = R.rpy();
        R = gtsam::Rot3::RzRyRx(rpy(0), rpy(1), 0.0);
        init_nav_ = gtsam::NavState(R, gtsam::Point3(0, 0, 0), gtsam::Velocity3(0, 0, 0));
        init_bias_ = gtsam::imuBias::ConstantBias(gtsam::Vector3::Zero(), mg);
        r0_ = rpy(0);
        p0_ = rpy(1);
        z0_ = 0.0;
        pim_params_ = gtsam::PreintegrationCombinedParams::MakeSharedU(g_);
        pim_params_->gyroscopeCovariance = gtsam::I_3x3 * std::pow(p_.gyro_noise, 2);
        pim_params_->accelerometerCovariance = gtsam::I_3x3 * std::pow(p_.acc_noise, 2);
        pim_params_->integrationCovariance = gtsam::I_3x3 * 1e-8;
        pim_params_->biasOmegaCovariance = gtsam::I_3x3 * std::pow(p_.gyro_bias_rw, 2);
        pim_params_->biasAccCovariance = gtsam::I_3x3 * std::pow(p_.acc_bias_rw, 2);
        pim_params_->biasAccOmegaInt = gtsam::I_6x6 * 1e-5;
        gtsam::ISAM2Params ip;
        ip.relinearizeThreshold = 0.05;
        ip.relinearizeSkip = 1;
        ip.findUnusedFactorSlots = true;
        smoother_ = std::make_unique<gtsam::IncrementalFixedLagSmoother>(p_.lag, ip);
        state_ = State::kRunning;
        init_t_ = t;
        kfs_.clear();
        tracks_.clear();
        est_.clear();
        lio_pending_.clear();
        reason_ = "运行";
    }

    uint64_t new_kf(double t, const std::vector<Feature>& feats) {
        Kf k;
        k.t = t;
        k.key = next_key_++;
        k.still = still_;
        for (const auto& f : feats) {
            k.obs[f.id] = gtsam::Point2(p_.fx * f.un.x, p_.fx * f.un.y);
            k.px[f.id] = f.px;
        }
        kfs_.push_back(std::move(k));
        ++stats_.total_kf;
        return kfs_.back().key;
    }

    void add_planar(gtsam::NonlinearFactorGraph& g, uint64_t k) const {
        if (!p_.planar) return;
        g.add(PlanarFactor(X(k), z0_, r0_, p0_,
                           gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(p_.planar_z, p_.planar_rp, p_.planar_rp))));
        g.add(VzFactor(V(k), gtsam::noiseModel::Isotropic::Sigma(1, p_.planar_vz)));
    }

    // lio 在 t 时刻的位姿（相邻两帧插值）
    bool lio_at(double t, gtsam::Pose2& out) const {
        if (lio_.size() < 2 || t < lio_.front().t || t > lio_.back().t) return false;
        std::size_t i = 1;
        while (i < lio_.size() && lio_[i].t < t) ++i;
        const Lio& a = lio_[i - 1];
        const Lio& b = lio_[i];
        const double r = (b.t - a.t) > 1e-9 ? (t - a.t) / (b.t - a.t) : 0.0;
        out = a.pose * gtsam::Pose2::Expmap(r * gtsam::Pose2::Logmap(a.pose.between(b.pose)));
        return true;
    }
    bool lio_invalid_between(double ta, double tb) const {
        for (const auto& m : lio_)
            if (m.t >= ta - 0.1 && m.t <= tb + 0.1 && !m.valid) return true;
        return false;
    }

    // 把 lio 已经覆盖到的待加 lio 因子加进图（两头的关键帧都还没被边缘化才加）
    void add_pending_lio(gtsam::NonlinearFactorGraph& g, double now) {
        while (!lio_pending_.empty()) {
            const LioPending& p = lio_pending_.front();
            // 两头的关键帧都还在平滑器里（或者是这次刚加的）才能加因子
            const auto alive_key = [this](uint64_t key) { return est_.exists(X(key)) || key == kfs_.back().key; };
            const bool alive = alive_key(p.a) && alive_key(p.b);
            gtsam::Pose2 la, lb;
            const bool have = lio_at(p.ta, la) && lio_at(p.tb, lb);
            if (!have) {
                if (now - p.tb > p_.lio_max_wait || !alive) {
                    ++stats_.lio_dropped;
                    lio_pending_.pop_front();
                    continue;
                }
                break;   // 后面的更晚，也还没到
            }
            if (alive) {
                const gtsam::Pose2 d = la.between(lb);
                const bool bad = lio_invalid_between(p.ta, p.tb);
                const double sxy = bad ? p_.lio_rej_sigma_xy
                                       : p_.lio_sigma_xy + p_.lio_sigma_xy_per_m * d.translation().norm();
                const double syaw = p_.lio_sigma_yaw + p_.lio_sigma_yaw_per_rad * std::abs(d.theta());
                // 不加 Huber：sigma 只有 1cm，Huber 在残差 >1.3cm 就降权，加速度计一漂 lio 就被压没了（11-01 真机）
                g.add(PlanarBetweenFactor(X(p.a), X(p.b), d,
                                          gtsam::noiseModel::Diagonal::Sigmas(gtsam::Vector3(sxy, sxy, syaw))));
                ++stats_.lio_factors;
            } else {
                ++stats_.lio_dropped;
            }
            lio_pending_.pop_front();
        }
        stats_.lio_pending = static_cast<int>(lio_pending_.size());
    }

    // 新关键帧 k 的观测：已在图里的地标加投影因子；没进图、看够了的三角化后进图
    void add_vision(gtsam::NonlinearFactorGraph& g, gtsam::Values& v, gtsam::FixedLagSmoother::KeyTimestampMap& ts,
                    uint64_t k, const gtsam::Pose3& T_k, double t) {
        using namespace gtsam;
        using Proj = GenericProjectionFactor<Pose3, Point3, Cal3_S2>;
        const Kf& kf = kfs_.back();
        int nf = 0, nnew = 0;
        std::vector<int64_t> ready;
        for (const auto& [id, uv] : kf.obs) {
            Track& tr = tracks_[id];
            if (tr.inserted && !est_.exists(L(tr.lm))) tr = Track();   // 地标已经被边缘化了：当成新轨迹重来
            tr.obs.push_back({k, uv});
            tr.last_t = t;
            if (tr.inserted) {
                g.add(Proj(uv, pix_, X(k), L(tr.lm), K_, p_.T_imu_cam));
                ts[L(tr.lm)] = t;
                ++nf;
            } else if (static_cast<int>(tr.obs.size()) >= p_.min_obs) {
                ready.push_back(id);
            }
        }
        std::sort(ready.begin(), ready.end(),
                  [this](int64_t a, int64_t b) { return tracks_[a].obs.size() > tracks_[b].obs.size(); });
        stats_.tri_ready += static_cast<long>(ready.size());
        std::vector<double> errs, angs;
        for (const int64_t id : ready) {
            if (nnew >= p_.max_new_landmarks) break;
            Track& tr = tracks_[id];
            CameraSet<PinholeCamera<Cal3_S2>> cams;
            Point2Vector meas;
            std::vector<uint64_t> keys;
            for (const auto& [key, uv] : tr.obs) {
                Pose3 T;
                if (key == k) T = T_k;
                else if (est_.exists(X(key))) T = est_.at<Pose3>(X(key));
                else continue;
                cams.emplace_back(T * p_.T_imu_cam, *K_);
                meas.push_back(uv);
                keys.push_back(key);
            }
            if (static_cast<int>(cams.size()) < p_.min_obs) { ++stats_.tri_few; continue; }
            Point3 pw;
            try {
                pw = triangulatePoint3<Cal3_S2>(cams, meas, 1e-9, true);
            } catch (const std::exception&) {
                ++stats_.tri_fail;
                continue;
            }
            double max_ang = 0.0, worst = 0.0;
            bool ok = true;
            for (std::size_t i = 0; i < cams.size() && ok; ++i) {
                const Point3 pc = cams[i].pose().transformTo(pw);
                if (pc.z() < 0.2 || pc.z() > p_.landmark_max_dist) ok = false;
                worst = std::max(worst, (cams[i].project(pw) - meas[i]).norm());
                const Vector3 ri = (pw - cams[i].pose().translation()).normalized();
                for (std::size_t j = 0; j < i; ++j) {
                    const Vector3 rj = (pw - cams[j].pose().translation()).normalized();
                    max_ang = std::max(max_ang, std::acos(std::clamp(ri.dot(rj), -1.0, 1.0)));
                }
            }
            errs.push_back(worst);
            angs.push_back(max_ang * 180 / M_PI);
            if (!ok) { ++stats_.tri_depth; continue; }
            if (max_ang < p_.min_parallax_deg * M_PI / 180) { ++stats_.tri_parallax; continue; }
            if (worst > p_.max_tri_err_px) { ++stats_.tri_reproj; continue; }
            tr.inserted = true;
            tr.lm = next_lm_++;
            v.insert(L(tr.lm), pw);
            ts[L(tr.lm)] = t;
            for (std::size_t i = 0; i < keys.size(); ++i) {
                g.add(Proj(meas[i], pix_, X(keys[i]), L(tr.lm), K_, p_.T_imu_cam));
                ++nf;
            }
            ++nnew;
        }
        stats_.new_landmarks = nnew;
        stats_.vision_factors = nf;
        auto med = [](std::vector<double>& x) {
            if (x.empty()) return 0.0;
            std::nth_element(x.begin(), x.begin() + x.size() / 2, x.end());
            return x[x.size() / 2];
        };
        if (!errs.empty()) {
            stats_.tri_err_med = med(errs);
            stats_.tri_ang_med = med(angs);
        }
    }

    bool update(gtsam::NonlinearFactorGraph& g, const gtsam::Values& v,
                const gtsam::FixedLagSmoother::KeyTimestampMap& ts, double t) {
        const auto t0 = std::chrono::steady_clock::now();
        try {
            smoother_->update(g, v, ts);
            est_ = smoother_->calculateEstimate();
            const Kf& k = kfs_.back();
            if (est_.at<gtsam::Vector3>(V(k.key)).norm() > p_.max_speed) throw std::runtime_error("速度发散");
        } catch (const std::exception& e) {
            ++stats_.resets;
            reason_ = "优化失败，重新初始化";
            reset();
            return false;
        }
        stats_.solve_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        housekeeping(t);
        return true;
    }

    // 滑出 lag 的关键帧：快被边缘化前存进回环库；清理没用的轨迹
    void housekeeping(double t) {
        while (!kfs_.empty() && !est_.exists(X(kfs_.front().key))) kfs_.pop_front();
        for (auto& kf : kfs_) {
            if (kf.t > t - p_.lag + 1.0) break;
            if (kf.in_db) continue;
            kf.in_db = true;
            to_loop_db(kf);
        }
        for (auto it = tracks_.begin(); it != tracks_.end();) {
            if (it->second.last_t < t - p_.lag) it = tracks_.erase(it);
            else ++it;
        }
        int nl = 0;
        for (const auto& [id, tr] : tracks_)
            if (tr.inserted && est_.exists(L(tr.lm))) ++nl;
        stats_.landmarks = nl;
        stats_.keyframes = static_cast<int>(kfs_.size());
    }

    void to_loop_db(const Kf& k) {
        // 刚初始化的几秒地标还不准（尺度、零偏没收敛），不进库
        if (!p_.loop.enable || k.desc.empty() || k.t < init_t_ + p_.loop_db_skip) return;
        DbEntry e;
        e.t = k.t;
        e.T_W_imu = est_.at<gtsam::Pose3>(X(k.key));
        std::vector<int> rows;
        for (std::size_t i = 0; i < k.desc_ids.size(); ++i) {
            const auto it = tracks_.find(k.desc_ids[i]);
            if (it == tracks_.end() || !it->second.inserted || !est_.exists(L(it->second.lm))) continue;
            const gtsam::Point3 pw = est_.at<gtsam::Point3>(L(it->second.lm));
            e.pts.emplace_back(static_cast<float>(pw.x()), static_cast<float>(pw.y()), static_cast<float>(pw.z()));
            rows.push_back(static_cast<int>(i));
        }
        if (rows.size() < 10) return;
        e.desc = cv::Mat(static_cast<int>(rows.size()), k.desc.cols, k.desc.type());
        for (std::size_t j = 0; j < rows.size(); ++j) k.desc.row(rows[j]).copyTo(e.desc.row(static_cast<int>(j)));
        loop_.add(std::move(e));
    }

    boost::shared_ptr<gtsam::PreintegratedCombinedMeasurements> preintegrate(
        double t0, double t1, const gtsam::imuBias::ConstantBias& b) const {
        if (imu_.empty() || imu_.back().t < t1 - 0.02 || imu_.front().t > t0) return nullptr;
        auto pim = boost::make_shared<gtsam::PreintegratedCombinedMeasurements>(pim_params_, b);
        std::size_t i = 0;
        while (i + 1 < imu_.size() && imu_[i + 1].t <= t0) ++i;
        double t = t0;
        for (; i < imu_.size() && t < t1; ++i) {
            const double tn = (i + 1 < imu_.size()) ? std::min(imu_[i + 1].t, t1) : t1;
            const double dt = tn - t;
            if (dt > 1e-6) pim->integrateMeasurement(imu_[i].acc, imu_[i].gyro, dt);
            t = tn;
        }
        return pim;
    }

    double parallax_to(const Kf& k, const std::vector<Feature>& feats) const {
        std::vector<double> d;
        for (const auto& f : feats) {
            const auto it = k.px.find(f.id);
            if (it != k.px.end()) d.push_back(cv::norm(f.px - it->second));
        }
        if (d.size() < 10) return 1e9;
        std::nth_element(d.begin(), d.begin() + d.size() / 2, d.end());
        return d[d.size() / 2];
    }

    gtsam::NavState nav_of(uint64_t key) const {
        return gtsam::NavState(est_.at<gtsam::Pose3>(X(key)), est_.at<gtsam::Vector3>(V(key)));
    }
    gtsam::imuBias::ConstantBias bias_of(uint64_t key) const { return est_.at<gtsam::imuBias::ConstantBias>(B(key)); }

    EstimatorParams p_;
    boost::shared_ptr<gtsam::Cal3_S2> K_;
    gtsam::SharedNoiseModel pix_;
    boost::shared_ptr<gtsam::PreintegrationCombinedParams> pim_params_;
    std::unique_ptr<gtsam::IncrementalFixedLagSmoother> smoother_;
    State state_ = State::kWaitStill;
    const char* reason_ = "等 IMU";
    std::deque<Imu> imu_;
    std::deque<Lio> lio_;
    std::deque<LioPending> lio_pending_;
    std::deque<Kf> kfs_;
    std::map<int64_t, Track> tracks_;
    gtsam::Values est_;
    uint64_t next_key_ = 0, next_lm_ = 0;
    double last_frame_t_ = -1.0, init_t_ = 0.0;
    bool still_ = false;
    double g_ = 9.81, z0_ = 0.0, r0_ = 0.0, p0_ = 0.0;
    gtsam::NavState init_nav_;
    gtsam::imuBias::ConstantBias init_bias_;
    EstimatorStats stats_;
    LoopCloser loop_;
};

}  // namespace vio
