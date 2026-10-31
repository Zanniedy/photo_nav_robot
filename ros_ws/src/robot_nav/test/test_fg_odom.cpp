// 因子图里程计：合成数据（lio 10Hz、陀螺 200Hz、VIO yaw 60Hz）
#include <gtest/gtest.h>

#include <random>

#include "../src/fg_odom/fg_odom.hpp"

namespace {

constexpr double kDeg = M_PI / 180.0;

// 真值：先静止 still_s 秒，再按 w(t) 转、v 前进
struct Sim {
    double still_s = 5.0, v = 0.0, w = 0.0, dur = 20.0;
    double gyro_bias = 0.0;          // rad/s
    double lio_yaw_drift = 0.0;      // lio 每转 1rad 多报的比例（模拟 ICP 低估转角）
    double vio_offset = 1.0;         // VIO yaw 和真值的固定差
    double vio_jump_at = -1.0;       // 这个时刻 VIO 断 1s，回来后偏差变成 vio_offset2
    double vio_offset2 = 0.0;
    double lio_noise_xy = 0.003, lio_noise_yaw = 0.002;
    bool still_flag = true;

    double yaw(double t) const { return t < still_s ? 0.0 : w * (t - still_s); }
    gtsam::Pose2 truth(double t) const {
        if (t < still_s) return gtsam::Pose2();
        if (std::abs(w) < 1e-9) return gtsam::Pose2(v * (t - still_s), 0, 0);
        const double th = yaw(t);
        return gtsam::Pose2(v / w * std::sin(th), v / w * (1 - std::cos(th)), th);
    }

    // 跑完返回最后时刻的估计
    fg_odom::FgOdom run(const fg_odom::Params& p, std::vector<double>* yaw_err = nullptr) const {
        fg_odom::FgOdom fg(p);
        std::mt19937 rng(1);
        std::normal_distribution<double> n(0, 1);
        double lio_t = 0.0;
        gtsam::Pose2 lio_acc;   // lio 自己积分（带漂移）
        gtsam::Pose2 prev_truth = truth(0);
        if (still_flag) fg.set_still(0.0, true);
        bool still = true;
        for (int i = 0; i <= static_cast<int>(dur * 200); ++i) {
            const double t = i / 200.0;
            const double wt = t < still_s ? 0.0 : w;
            fg.add_gyro(t, wt + gyro_bias + 0.001 * n(rng));
            if (still_flag && still && t >= still_s) {
                fg.set_still(t, false);
                still = false;
            }
            const bool vio_gone = vio_jump_at > 0 && t >= vio_jump_at && t < vio_jump_at + 1.0;
            if (i % 3 == 0 && !vio_gone) {
                const double off = (vio_jump_at > 0 && t >= vio_jump_at) ? vio_offset2 : vio_offset;
                fg.add_vio(t, fg_odom::wrap(yaw(t) - off + 0.01 * n(rng)));
            }
            if (t + 1e-9 >= lio_t) {
                const gtsam::Pose2 tr = truth(t);
                gtsam::Pose2 d = prev_truth.between(tr);
                d = gtsam::Pose2(d.x() + lio_noise_xy * n(rng), d.y() + lio_noise_xy * n(rng),
                                 d.theta() * (1 + lio_yaw_drift) + lio_noise_yaw * n(rng));
                lio_acc = lio_acc * d;
                prev_truth = tr;
                fg.add_lio(t, lio_acc, true);
                if (yaw_err) yaw_err->push_back(fg_odom::wrap(fg.pose().theta() - yaw(t)));
                lio_t += 0.1;
            }
        }
        return fg;
    }
};

}  // namespace

TEST(FgOdom, StaticZuptEstimatesGyroBias) {
    Sim s;
    s.still_s = 30.0;
    s.dur = 30.0;
    s.gyro_bias = 0.5 * kDeg;
    fg_odom::Params p;
    p.use_vio = false;
    const auto fg = s.run(p);
    EXPECT_NEAR(fg.bias(), s.gyro_bias, 0.05 * kDeg);
    EXPECT_NEAR(fg.pose().theta(), 0.0, 0.2 * kDeg);
    EXPECT_LT(std::hypot(fg.pose().x(), fg.pose().y()), 0.01);
    EXPECT_GT(fg.stats().zupt_factors, 200);
}

TEST(FgOdom, GyroAndVioCorrectLioYawDrift) {
    Sim s;
    s.w = 0.4;
    s.v = 0.1;
    s.dur = 25.0;              // 转 20s × 0.4 = 8rad ≈ 458°
    s.gyro_bias = 0.3 * kDeg;
    s.lio_yaw_drift = -0.03;   // lio 每圈少 11°
    fg_odom::Params only_lio;
    only_lio.use_gyro = only_lio.use_vio = false;
    const double lio_err = std::abs(fg_odom::wrap(s.run(only_lio).pose().theta() - s.yaw(s.dur)));
    fg_odom::Params p;
    p.use_vio = true;
    const auto fg = s.run(p);
    const double fg_err = std::abs(fg_odom::wrap(fg.pose().theta() - s.yaw(s.dur)));
    EXPECT_GT(lio_err, 10 * kDeg);
    EXPECT_LT(fg_err, 2 * kDeg);
    EXPECT_GT(fg.stats().vio_factors, 200);
    EXPECT_EQ(fg.stats().vio_sessions, 1);
}

TEST(FgOdom, VioReinitDoesNotJumpYaw) {
    Sim s;
    s.w = 0.3;
    s.dur = 20.0;
    s.vio_jump_at = 12.0;
    s.vio_offset2 = 1.0 + 80 * kDeg;   // 重新初始化后 VIO yaw 零点变了 80°
    std::vector<double> err;
    fg_odom::Params p;
    p.use_vio = true;
    const auto fg = s.run(p, &err);
    EXPECT_EQ(fg.stats().vio_sessions, 2);
    double worst = 0.0;
    for (double e : err) worst = std::max(worst, std::abs(e));
    EXPECT_LT(worst, 3 * kDeg);
}

TEST(FgOdom, NoGyroNoVioFollowsLio) {
    Sim s;
    s.v = 0.2;
    s.dur = 15.0;
    s.still_flag = false;
    fg_odom::Params p;
    p.use_gyro = p.use_vio = p.use_zupt = false;
    const auto fg = s.run(p);
    const auto tr = s.truth(s.dur);
    EXPECT_NEAR(fg.pose().x(), tr.x(), 0.1);
    EXPECT_NEAR(fg.pose().y(), tr.y(), 0.1);
}
