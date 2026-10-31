#pragma once
// 局部回环（参照 MicoVIO「局部回环修正」）：不建全局位姿图，只在当前关键帧上加一个 x/y/yaw 约束，拉回之前走过的地方的估计
//   库：滑出窗口的关键帧，存它三角化好的地标（世界坐标）+ ORB 描述子 + 当时的位姿；只留最近 db_time 秒
//   查询：当前位姿 radius 以内、min_gap 秒以前的库帧，ORB 匹配（汉明 + 比值检验）→ PnP RANSAC → 当前 IMU 位姿
//   验证：内点数 / 比例、修正量上限、PnP 位姿的高度和倾角要和当前估计一致；连续两次修正一致（confirm_xy / yaw）才采用
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include <gtsam/geometry/Pose3.h>

#include <array>
#include <cmath>
#include <deque>
#include <optional>
#include <vector>

namespace vio {

using Desc = std::array<uint8_t, 32>;   // ORB 256 bit

struct LoopParams {
    bool enable = true;
    double radius = 2.0;          // m，只在当前位置附近找
    double min_gap = 20.0;        // s，至少这么久以前的库帧（太近的库帧和当前窗口误差相关，修正反而变差）
    double db_time = 600.0;       // s，库只留最近这么久
    int max_candidates = 3;
    int max_hamming = 50;
    double ratio = 0.8;
    int min_matches = 25, min_inliers = 20;
    double min_inlier_ratio = 0.35;
    double pnp_px = 3.0;
    double max_xy = 1.0, max_yaw_deg = 15.0;          // 修正量上限
    double max_dz = 0.2, max_tilt_deg = 5.0;          // PnP 位姿和当前估计在高度 / 倾角上最多差这么多
    double confirm_xy = 0.10, confirm_yaw_deg = 3.0, confirm_dt = 3.0;
    double min_interval = 0.5;    // s，两次查询最短间隔
};

struct LoopStats {
    long queries = 0, candidates = 0, pnp_ok = 0, rejected = 0, applied = 0;
    double last_dx = 0, last_dy = 0, last_dyaw_deg = 0, last_t = -1;
    int last_inliers = 0;
};

struct DbEntry {
    double t;
    gtsam::Pose3 T_W_imu;
    std::vector<cv::Point3f> pts;   // 世界系
    cv::Mat desc;                   // N×32 CV_8U，和 pts 一一对应
};

// 4 自由度修正：把当前估计 est 变成 loop（只动 x、y、yaw）
struct Correction {
    double dx = 0, dy = 0, dyaw = 0;   // 绕世界原点转 dyaw，再平移 (dx, dy)
    gtsam::Pose3 T_loop;               // PnP 算出来的当前 IMU 位姿（库那边的世界系）
    gtsam::Pose3 apply(const gtsam::Pose3& T) const {
        const gtsam::Rot3 R = gtsam::Rot3::Rz(dyaw);
        const gtsam::Point3 p = R.rotate(T.translation()) + gtsam::Point3(dx, dy, 0);
        return gtsam::Pose3(R * T.rotation(), p);
    }
    gtsam::Vector3 apply_vel(const gtsam::Vector3& v) const { return gtsam::Rot3::Rz(dyaw).rotate(v); }
    static Correction between(const gtsam::Pose3& est, const gtsam::Pose3& loop) {
        Correction c;
        c.dyaw = std::remainder(loop.rotation().yaw() - est.rotation().yaw(), 2 * M_PI);
        const gtsam::Point3 r = gtsam::Rot3::Rz(c.dyaw).rotate(est.translation());
        c.dx = loop.x() - r.x();
        c.dy = loop.y() - r.y();
        return c;
    }
};

class LoopCloser {
public:
    LoopCloser(const LoopParams& p, double fx, const gtsam::Pose3& T_imu_cam) : p_(p), fx_(fx), T_imu_cam_(T_imu_cam) {}

    void clear() {
        db_.clear();
        pending_.reset();
    }

    void add(DbEntry e) {
        if (e.pts.size() < 10) return;
        db_.push_back(std::move(e));
        while (!db_.empty() && db_.front().t < db_.back().t - p_.db_time) db_.pop_front();
    }

    std::size_t size() const { return db_.size(); }
    const LoopStats& stats() const { return stats_; }

    // uv：当前关键帧特征的理想针孔像素（fx·归一化坐标，主点 0），desc 一一对应
    // 返回要采用的修正（已经过两次确认）
    std::optional<Correction> query(double t, const gtsam::Pose3& T_est, const std::vector<cv::Point2f>& uv,
                                    const cv::Mat& desc) {
        if (!p_.enable || desc.empty() || t - last_query_ < p_.min_interval) return std::nullopt;
        last_query_ = t;
        ++stats_.queries;
        std::vector<std::pair<double, const DbEntry*>> cand;
        for (const auto& e : db_) {
            if (t - e.t < p_.min_gap) continue;
            const double d = std::hypot(e.T_W_imu.x() - T_est.x(), e.T_W_imu.y() - T_est.y());
            if (d <= p_.radius) cand.push_back({d, &e});
        }
        std::sort(cand.begin(), cand.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        if (static_cast<int>(cand.size()) > p_.max_candidates) cand.resize(p_.max_candidates);
        stats_.candidates += static_cast<long>(cand.size());
        cv::BFMatcher bf(cv::NORM_HAMMING);
        for (const auto& [d, e] : cand) {
            std::vector<std::vector<cv::DMatch>> knn;
            bf.knnMatch(desc, e->desc, knn, 2);
            std::vector<cv::Point3f> obj;
            std::vector<cv::Point2f> img;
            for (const auto& m : knn) {
                if (m.empty() || m[0].distance > p_.max_hamming) continue;
                if (m.size() > 1 && m[0].distance > p_.ratio * m[1].distance) continue;
                obj.push_back(e->pts[m[0].trainIdx]);
                img.push_back(uv[m[0].queryIdx]);
            }
            if (static_cast<int>(obj.size()) < p_.min_matches) continue;
            const cv::Mat K = (cv::Mat_<double>(3, 3) << fx_, 0, 0, 0, fx_, 0, 0, 0, 1);
            cv::Mat rvec, tvec;
            std::vector<int> inl;
            if (!cv::solvePnPRansac(obj, img, K, cv::noArray(), rvec, tvec, false, 200, p_.pnp_px, 0.99, inl))
                continue;
            if (static_cast<int>(inl.size()) < p_.min_inliers ||
                inl.size() < p_.min_inlier_ratio * obj.size())
                continue;
            ++stats_.pnp_ok;
            cv::Mat Rm;
            cv::Rodrigues(rvec, Rm);
            gtsam::Matrix3 R;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j) R(i, j) = Rm.at<double>(i, j);
            const gtsam::Pose3 T_cam_W(gtsam::Rot3(R), gtsam::Point3(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2)));
            const gtsam::Pose3 T_loop = T_cam_W.inverse() * T_imu_cam_.inverse();
            // 高度、倾角要和当前估计一致（重力方向本来就能观测，对不上说明是误匹配）
            const auto rl = T_loop.rotation().rpy(), re = T_est.rotation().rpy();
            const double tilt = std::max(std::abs(std::remainder(rl(0) - re(0), 2 * M_PI)),
                                         std::abs(std::remainder(rl(1) - re(1), 2 * M_PI)));
            Correction c = Correction::between(T_est, T_loop);
            c.T_loop = T_loop;
            if (std::abs(T_loop.z() - T_est.z()) > p_.max_dz || tilt > p_.max_tilt_deg * M_PI / 180 ||
                std::hypot(c.dx + 0, c.dy + 0) > p_.max_xy + p_.radius ||
                std::abs(c.dyaw) > p_.max_yaw_deg * M_PI / 180) {
                ++stats_.rejected;
                continue;
            }
            // 修正后当前位姿要移动的量（不是 dx/dy 本身：dyaw 绕原点转会让远处的点平移很多）
            const gtsam::Pose3 moved = c.apply(T_est);
            if (std::hypot(moved.x() - T_est.x(), moved.y() - T_est.y()) > p_.max_xy) {
                ++stats_.rejected;
                continue;
            }
            stats_.last_inliers = static_cast<int>(inl.size());
            // 两次确认：和上一次待定的修正一致才采用
            if (pending_ && t - pending_t_ <= p_.confirm_dt) {
                const gtsam::Pose3 a = pending_->apply(T_est), b = c.apply(T_est);
                if (std::hypot(a.x() - b.x(), a.y() - b.y()) <= p_.confirm_xy &&
                    std::abs(std::remainder(pending_->dyaw - c.dyaw, 2 * M_PI)) <= p_.confirm_yaw_deg * M_PI / 180) {
                    pending_.reset();
                    ++stats_.applied;
                    stats_.last_dx = moved.x() - T_est.x();
                    stats_.last_dy = moved.y() - T_est.y();
                    stats_.last_dyaw_deg = c.dyaw * 180 / M_PI;
                    stats_.last_t = t;
                    return c;
                }
            }
            pending_ = c;
            pending_t_ = t;
            return std::nullopt;
        }
        return std::nullopt;
    }

private:
    LoopParams p_;
    double fx_;
    gtsam::Pose3 T_imu_cam_;
    std::deque<DbEntry> db_;
    std::optional<Correction> pending_;
    double pending_t_ = -1e18, last_query_ = -1e18;
    LoopStats stats_;
};

}  // namespace vio
