#pragma once
// 单目特征跟踪（不依赖 ROS）：KLT 金字塔光流 + 往返检查 + 本质矩阵 RANSAC + 网格补点（只要两个方向都有梯度的角点）
//   格栅吊顶那种横条边缘点（λmin/λmax≈0）不要：只约束垂直于边缘的运动，还会沿边缘滑
//   原型和 11-01 本机实测见 robot_vio/scripts/frontend_proto.py
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>

#include <cstdint>
#include <vector>

namespace vio {

struct Feature {
    int64_t id;
    cv::Point2f px;   // 原始像素（画图、算视差）
    cv::Point2f un;   // 去畸变后的归一化平面坐标 (x/z, y/z)
    int age;          // 跟踪了多少帧
};

struct FrontendParams {
    int grid = 8, per_cell = 3, min_dist = 15;
    double min_ratio = 0.15;   // λmin/λmax 门限
    int win = 21, levels = 3;
    double fb_max = 1.0;       // 往返误差 px
    double ransac_px = 1.5;
    double replenish = 0.8;    // 点数掉到目标的这个比例以下才补点
};

struct FrontendStats {
    int n = 0, tracked = 0, fb_drop = 0, ransac_drop = 0, added = 0;
    double parallax = 0.0;     // 帧间位移中位数 px
};

class Frontend {
public:
    Frontend(const FrontendParams& p, const cv::Mat& K, const cv::Mat& D) : p_(p), K_(K.clone()), D_(D.clone()) {}

    void reset() {
        prev_.release();
        feats_.clear();
    }

    const std::vector<Feature>& track(const cv::Mat& gray) {
        stats_ = FrontendStats();
        if (!prev_.empty() && !feats_.empty()) {
            std::vector<cv::Point2f> p0, p1, p0r;
            for (const auto& f : feats_) p0.push_back(f.px);
            std::vector<uchar> s1, s2;
            std::vector<float> err;
            const cv::TermCriteria tc(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 0.01);
            cv::calcOpticalFlowPyrLK(prev_, gray, p0, p1, s1, err, cv::Size(p_.win, p_.win), p_.levels, tc);
            cv::calcOpticalFlowPyrLK(gray, prev_, p1, p0r, s2, err, cv::Size(p_.win, p_.win), p_.levels, tc);
            std::vector<Feature> kept;
            std::vector<cv::Point2f> a, b;
            for (std::size_t i = 0; i < p0.size(); ++i) {
                const bool inb = p1[i].x >= 0 && p1[i].y >= 0 && p1[i].x < gray.cols && p1[i].y < gray.rows;
                if (!s1[i] || !s2[i] || !inb || cv::norm(p0[i] - p0r[i]) > p_.fb_max) {
                    ++stats_.fb_drop;
                    continue;
                }
                Feature f = feats_[i];
                f.px = p1[i];
                ++f.age;
                kept.push_back(f);
                a.push_back(p0[i]);
                b.push_back(p1[i]);
            }
            if (kept.size() >= 8) {
                // 去畸变到理想针孔像素坐标，8 点法基础矩阵 RANSAC（比 5 点法本质矩阵快得多，板子上 92ms → 见 11-01）
                std::vector<cv::Point2f> ua, ub;
                cv::undistortPoints(a, ua, K_, D_, cv::noArray(), K_);
                cv::undistortPoints(b, ub, K_, D_, cv::noArray(), K_);
                cv::Mat mask;
                cv::findFundamentalMat(ua, ub, cv::FM_RANSAC, p_.ransac_px, 0.99, mask);
                if (!mask.empty()) {
                    std::vector<Feature> k2;
                    std::vector<double> disp;
                    for (std::size_t i = 0; i < kept.size(); ++i) {
                        if (mask.at<uchar>(static_cast<int>(i))) {
                            k2.push_back(kept[i]);
                            disp.push_back(cv::norm(b[i] - a[i]));
                        } else {
                            ++stats_.ransac_drop;
                        }
                    }
                    kept.swap(k2);
                    if (!disp.empty()) {
                        std::nth_element(disp.begin(), disp.begin() + disp.size() / 2, disp.end());
                        stats_.parallax = disp[disp.size() / 2];
                    }
                }
            }
            feats_.swap(kept);
            stats_.tracked = static_cast<int>(feats_.size());
        }
        add_new(gray);
        // 去畸变坐标
        if (!feats_.empty()) {
            std::vector<cv::Point2f> px, un;
            for (const auto& f : feats_) px.push_back(f.px);
            cv::undistortPoints(px, un, K_, D_);
            for (std::size_t i = 0; i < feats_.size(); ++i) feats_[i].un = un[i];
        }
        prev_ = gray.clone();
        stats_.n = static_cast<int>(feats_.size());
        return feats_;
    }

    const FrontendStats& stats() const { return stats_; }
    const std::vector<Feature>& features() const { return feats_; }

private:
    void add_new(const cv::Mat& gray) {
        const int g = p_.grid;
        const int target = g * g * p_.per_cell;
        // 掉到目标的 replenish 比例以下才补（每帧都找角点太贵）
        if (feats_.size() >= p_.replenish * target) return;
        const int need = target - static_cast<int>(feats_.size());
        const double cw = gray.cols / static_cast<double>(g), ch = gray.rows / static_cast<double>(g);
        std::vector<int> cnt(g * g, 0);
        cv::Mat mask(gray.size(), CV_8U, cv::Scalar(255));
        auto cell = [&](const cv::Point2f& p) {
            const int cx = std::min(static_cast<int>(p.x / cw), g - 1), cy = std::min(static_cast<int>(p.y / ch), g - 1);
            return cy * g + cx;
        };
        for (const auto& f : feats_) {
            ++cnt[cell(f.px)];
            cv::circle(mask, f.px, p_.min_dist, cv::Scalar(0), -1);
        }
        std::vector<cv::Point2f> cand;
        cv::goodFeaturesToTrack(gray, cand, need * 6, 0.005, p_.min_dist, mask, 7);
        if (cand.empty()) return;
        // 结构张量 λmin/λmax：只在候选点周围 7x7 上算（整图 Sobel + boxFilter 在板子上太贵）
        std::vector<cv::Point2f> fresh;
        for (const auto& p : cand) {
            const int x = std::clamp(static_cast<int>(std::lround(p.x)), 4, gray.cols - 5);
            const int y = std::clamp(static_cast<int>(std::lround(p.y)), 4, gray.rows - 5);
            double A = 0, B = 0, C = 0;
            for (int dy = -3; dy <= 3; ++dy) {
                const uchar* r0 = gray.ptr<uchar>(y + dy - 1);
                const uchar* r1 = gray.ptr<uchar>(y + dy);
                const uchar* r2 = gray.ptr<uchar>(y + dy + 1);
                for (int dx = -3; dx <= 3; ++dx) {
                    const int xx = x + dx;
                    const double ix = (r0[xx + 1] - r0[xx - 1]) + 2.0 * (r1[xx + 1] - r1[xx - 1]) + (r2[xx + 1] - r2[xx - 1]);
                    const double iy = (r2[xx - 1] - r0[xx - 1]) + 2.0 * (r2[xx] - r0[xx]) + (r2[xx + 1] - r0[xx + 1]);
                    A += ix * ix;
                    B += ix * iy;
                    C += iy * iy;
                }
            }
            const double tr = A + C, det = A * C - B * B;
            const double disc = std::sqrt(std::max(tr * tr / 4 - det, 0.0));
            const double ratio = (tr / 2 - disc) / std::max(tr / 2 + disc, 1e-9);
            if (ratio < p_.min_ratio) continue;
            int& k = cnt[cell(p)];
            if (k >= p_.per_cell) continue;
            ++k;
            fresh.push_back(p);
        }
        if (fresh.empty()) return;
        if (fresh.size() > 2)
            cv::cornerSubPix(gray, fresh, cv::Size(5, 5), cv::Size(-1, -1),
                             cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 20, 0.03));
        for (const auto& p : fresh) feats_.push_back({next_id_++, p, p, 0});
        stats_.added = static_cast<int>(fresh.size());
    }

    FrontendParams p_;
    cv::Mat K_, D_;
    cv::Mat prev_;
    std::vector<Feature> feats_;
    int64_t next_id_ = 0;
    FrontendStats stats_;
};

}  // namespace vio
