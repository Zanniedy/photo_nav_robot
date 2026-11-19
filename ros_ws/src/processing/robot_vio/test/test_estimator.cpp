// VIO 后端合成测试：天花板上随机地标、相机朝上、车在地面上边走边转、IMU 装歪 3°
#include <gtest/gtest.h>

#include <cstring>
#include <limits>
#include <random>

#include "../src/estimator.hpp"

namespace {

constexpr double kD2R = M_PI / 180.0;
constexpr double kStill = 2.0;
constexpr double kG = 9.81;

struct Truth {
    gtsam::Rot3 tilt = gtsam::Rot3::RzRyRx(2.0 * kD2R, -3.0 * kD2R, 0.0);   // IMU 安装倾角
    double scale = 1.0;                                                     // 运动幅度
    void at(double t, gtsam::Pose3& T, gtsam::Vector3& v, gtsam::Vector3& a, double& wz) const {
        const double u = std::max(0.0, t - kStill);
        const double s = scale;
        const double x = s * 0.15 * (u - std::sin(u)), y = s * 0.5 * (1 - std::cos(0.4 * u));
        const double yaw = 0.6 * (1 - std::cos(0.3 * u));
        v = gtsam::Vector3(s * 0.15 * (1 - std::cos(u)), s * 0.2 * std::sin(0.4 * u), 0);
        a = t < kStill ? gtsam::Vector3::Zero() : gtsam::Vector3(s * 0.15 * std::sin(u), s * 0.08 * std::cos(0.4 * u), 0);
        wz = t < kStill ? 0.0 : 0.18 * std::sin(0.3 * u);
        T = gtsam::Pose3(gtsam::Rot3::Rz(yaw) * tilt, gtsam::Point3(x, y, 0));
    }
};

struct Result {
    gtsam::Pose3 est, truth;
    double path = 0.0;
    long resets = 0;
    bool running = false;
};

Result run(double duration, vio::EstimatorParams p, const Truth& tr, double px_noise = 0.5) {
    std::mt19937 rng(7);
    std::normal_distribution<double> n(0, 1);
    std::uniform_real_distribution<double> ux(-4, 8), uy(-4, 6);
    std::vector<gtsam::Point3> lm;
    for (int i = 0; i < 1500; ++i) lm.emplace_back(ux(rng), uy(rng), 2.5 + 0.2 * n(rng));
    const double fx = 700, cx = 320, cy = 240;
    p.fx = fx;
    vio::Estimator est(p);
    Result r;
    gtsam::Point3 prev(0, 0, 0);
    int frame = 0;
    for (int i = 0; i <= static_cast<int>(duration * 200); ++i) {
        const double t = i / 200.0;
        gtsam::Pose3 T;
        gtsam::Vector3 v, a;
        double wz;
        tr.at(t, T, v, a, wz);
        const gtsam::Vector3 w_body = tr.tilt.unrotate(gtsam::Vector3(0, 0, wz));
        const gtsam::Vector3 f_body = T.rotation().unrotate(a + gtsam::Vector3(0, 0, kG));
        est.set_still(t < kStill);
        est.add_imu(t, f_body + 0.01 * gtsam::Vector3(n(rng), n(rng), n(rng)) + gtsam::Vector3(0.05, -0.03, 0.02),
                    w_body + 0.001 * gtsam::Vector3(n(rng), n(rng), n(rng)) + gtsam::Vector3(0.002, -0.001, 0.003));
        if (i % 7 == 0) {   // ~28.6Hz
            const gtsam::Pose3 Tc = T * p.T_imu_cam;
            std::vector<vio::Feature> feats;
            for (std::size_t k = 0; k < lm.size(); ++k) {
                const gtsam::Point3 pc = Tc.transformTo(lm[k]);
                if (pc.z() < 0.3) continue;
                const double xn = pc.x() / pc.z() + 0.5 / fx * px_noise * n(rng) * 2;
                const double yn = pc.y() / pc.z() + 0.5 / fx * px_noise * n(rng) * 2;
                const double u = fx * xn + cx, vv = fx * yn + cy;
                if (u < 0 || u >= 640 || vv < 0 || vv >= 480) continue;
                feats.push_back({static_cast<int64_t>(k), cv::Point2f(u, vv), cv::Point2f(xn, yn), 10});
                if (feats.size() >= 150) break;
            }
            est.add_frame(t, feats);
            ++frame;
        }
        r.path += (T.translation() - prev).norm();
        prev = T.translation();
        r.truth = T;
    }
    gtsam::NavState nav;
    r.running = est.latest(duration, nav);
    r.est = nav.pose();
    r.resets = est.stats().resets;
    return r;
}

vio::EstimatorParams up_camera() {
    vio::EstimatorParams p;
    p.T_imu_cam = gtsam::Pose3(gtsam::Rot3::Rz(M_PI / 2), gtsam::Point3(0.1, 0, 0.3));
    return p;
}

}  // namespace

TEST(VioImuInput, AcceptsGravityAndExactNormLimits) {
    vio::Estimator estimator(up_camera());
    EXPECT_TRUE(estimator.add_imu(0.0, {0.0, 0.0, kG}, {0.0, 0.0, 0.0}));
    EXPECT_TRUE(estimator.add_imu(0.005, {0.0, 0.0, kG + 5.0}, {-1.0, 0.0, 0.0}));
    EXPECT_EQ(estimator.stats().imu_rejected, 0);
    EXPECT_DOUBLE_EQ(estimator.imu_latest(), 0.005);
}

TEST(VioImuInput, RejectsEitherNormWithoutUpdatingLastSample) {
    vio::Estimator estimator(up_camera());
    const gtsam::Vector3 gravity(0.0, 0.0, kG), gyro(0.1, 0.2, 0.3);
    ASSERT_TRUE(estimator.add_imu(0.0, gravity, gyro));
    EXPECT_FALSE(estimator.add_imu(0.005, {-31.0, 0.0, 0.0}, gyro));
    EXPECT_FALSE(estimator.add_imu(0.005, {22.0, 22.0, 0.0}, gyro));
    EXPECT_FALSE(estimator.add_imu(0.005, gravity, {0.0, -1.1, 0.0}));
    EXPECT_FALSE(estimator.add_imu(0.005, gravity, {0.7, 0.7, 0.7}));
    EXPECT_EQ(estimator.stats().imu_rejected, 4);
    EXPECT_DOUBLE_EQ(estimator.imu_latest(), 0.0);
    EXPECT_TRUE(estimator.latest_gyro().isApprox(gyro));
    EXPECT_TRUE(estimator.add_imu(0.005, gravity, gyro));
    EXPECT_DOUBLE_EQ(estimator.imu_latest(), 0.005);
}

TEST(VioImuInput, RejectsNonfiniteValuesAndNonincreasingTimestamps) {
    vio::Estimator estimator(up_camera());
    const gtsam::Vector3 gravity(0.0, 0.0, kG), gyro = gtsam::Vector3::Zero();
    ASSERT_TRUE(estimator.add_imu(0.0, gravity, gyro));
    for (const double invalid : {std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::infinity(),
                                 -std::numeric_limits<double>::infinity()}) {
        EXPECT_FALSE(estimator.add_imu(invalid, gravity, gyro));
        for (int axis = 0; axis < 3; ++axis) {
            gtsam::Vector3 invalid_acc = gravity, invalid_gyro = gyro;
            invalid_acc[axis] = invalid;
            invalid_gyro[axis] = invalid;
            EXPECT_FALSE(estimator.add_imu(0.005, invalid_acc, gyro));
            EXPECT_FALSE(estimator.add_imu(0.005, gravity, invalid_gyro));
        }
    }
    EXPECT_FALSE(estimator.add_imu(0.0, gravity, gyro));
    EXPECT_FALSE(estimator.add_imu(-0.005, gravity, gyro));
    EXPECT_EQ(estimator.stats().imu_rejected, 23);
    EXPECT_DOUBLE_EQ(estimator.imu_latest(), 0.0);
    EXPECT_TRUE(estimator.add_imu(0.005, gravity, gyro));
}

TEST(VioImuInput, UsesConfiguredLimits) {
    auto params = up_camera();
    params.imu_max_linear_acc = 2.0;
    params.imu_max_gyro_norm = 0.5;
    vio::Estimator estimator(params);
    EXPECT_TRUE(estimator.add_imu(0.0, {0.0, 0.0, kG}, {0.0, 0.0, 0.5}));
    EXPECT_FALSE(estimator.add_imu(0.005, {0.0, 0.0, kG + 2.1}, {0.0, 0.0, 0.0}));
    EXPECT_FALSE(estimator.add_imu(0.005, {0.0, 0.0, kG}, {0.0, 0.0, 0.6}));
    EXPECT_TRUE(estimator.add_imu(0.005, {0.0, 0.0, kG + 2.0}, {0.0, 0.0, 0.5}));
    EXPECT_EQ(estimator.stats().imu_rejected, 2);
}

TEST(VioImuInput, RejectsInvalidConfiguration) {
    for (const double invalid : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN(),
                                 std::numeric_limits<double>::infinity()}) {
        auto params = up_camera();
        params.imu_max_linear_acc = invalid;
        EXPECT_THROW({ vio::Estimator estimator(params); }, std::invalid_argument);
        params = up_camera();
        params.imu_max_gyro_norm = invalid;
        EXPECT_THROW({ vio::Estimator estimator(params); }, std::invalid_argument);
    }
}

TEST(VioImuInput, AllInvalidSamplesCannotInitialize) {
    vio::Estimator estimator(up_camera());
    for (int sample = 0; sample <= 400; ++sample)
        EXPECT_FALSE(estimator.add_imu(sample / 200.0, {0.0, 0.0, 100.0}, {0.0, 0.0, 0.0}));
    EXPECT_EQ(estimator.state(), vio::Estimator::State::kWaitStill);
    EXPECT_DOUBLE_EQ(estimator.imu_latest(), -1.0);
    EXPECT_EQ(estimator.stats().imu_rejected, 401);
}

TEST(VioImuInput, SpikesDoNotContaminateInitializationOrPropagation) {
    auto params = up_camera();
    params.use_lio = false;
    params.use_vision = false;
    params.loop.enable = false;
    vio::Estimator estimator(params);
    estimator.set_still(true);
    for (int sample = 0; sample <= 400; ++sample) {
        const double time = sample / 200.0;
        if (sample == 50 || sample == 300) {
            EXPECT_FALSE(estimator.add_imu(time, {100.0, 0.0, kG}, {0.0, 0.0, 0.0}));
            continue;
        }
        if (sample == 100 || sample == 350) {
            EXPECT_FALSE(estimator.add_imu(time, {0.0, 0.0, kG}, {0.0, 0.0, 100.0}));
            continue;
        }
        ASSERT_TRUE(estimator.add_imu(time, {0.0, 0.0, kG}, {0.0, 0.0, 0.0}));
        if (sample % 20 == 0) estimator.add_frame(time, {});
    }
    ASSERT_EQ(estimator.state(), vio::Estimator::State::kRunning);
    gtsam::NavState nav;
    gtsam::imuBias::ConstantBias bias;
    ASSERT_TRUE(estimator.latest(2.0, nav, &bias));
    EXPECT_LT(nav.pose().translation().norm(), 1e-8);
    EXPECT_LT(nav.pose().rotation().rpy().norm(), 1e-8);
    EXPECT_LT(nav.v().norm(), 1e-8);
    EXPECT_LT(bias.accelerometer().norm(), 1e-8);
    EXPECT_LT(bias.gyroscope().norm(), 1e-8);
    EXPECT_EQ(estimator.stats().imu_rejected, 4);
    EXPECT_EQ(estimator.stats().resets, 0);
}

TEST(VioImuInput, RejectsHorizontalAccelerationAfterInitialization) {
    vio::Estimator estimator(up_camera());
    for (int sample = 0; sample <= 220; ++sample)
        ASSERT_TRUE(estimator.add_imu(sample / 200.0, {0.0, 0.0, kG}, {0.0, 0.0, 0.0}));
    ASSERT_EQ(estimator.state(), vio::Estimator::State::kRunning);
    EXPECT_FALSE(estimator.add_imu(1.105, {5.01, 0.0, kG}, {0.0, 0.0, 0.0}));
    EXPECT_FALSE(estimator.add_imu(1.105, {0.0, -5.01, kG}, {0.0, 0.0, 0.0}));
    EXPECT_FALSE(estimator.add_imu(1.105, {4.0, 4.0, kG}, {0.0, 0.0, 0.0}));
    EXPECT_FALSE(estimator.add_imu(1.105, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}));
    EXPECT_TRUE(estimator.add_imu(1.105, {5.0, 0.0, kG}, {0.0, 0.0, 0.0}));
    EXPECT_EQ(estimator.stats().imu_rejected, 4);
}

TEST(VioImuInput, GravityGateFollowsAcceptedRotation) {
    vio::Estimator estimator(up_camera());
    const gtsam::Vector3 gravity(0.0, 0.0, kG);
    const auto mounting = gtsam::Rot3::Rx(0.3);
    for (int sample = 0; sample <= 220; ++sample)
        ASSERT_TRUE(estimator.add_imu(sample / 200.0, mounting.unrotate(gravity), {0.0, 0.0, 0.0}));
    ASSERT_EQ(estimator.state(), vio::Estimator::State::kRunning);
    for (int sample = 0; sample <= 200; ++sample) {
        const auto rotation = mounting * gtsam::Rot3::Rx(0.8 * sample / 200.0);
        ASSERT_TRUE(estimator.add_imu(1.105 + sample / 200.0, rotation.unrotate(gravity), {0.8, 0.0, 0.0}));
    }
    EXPECT_EQ(estimator.stats().imu_rejected, 0);
}

TEST(VioEstimator, CeilingPlanarMotion) {
    const Result r = run(22.0, up_camera(), Truth());
    ASSERT_TRUE(r.running);
    EXPECT_EQ(r.resets, 0);
    const double pos_err = (r.est.translation() - r.truth.translation()).norm();
    const double yaw_err = std::abs(std::remainder(r.est.rotation().yaw() - r.truth.rotation().yaw(), 2 * M_PI));
    std::printf("路程 %.2fm，终点误差 %.3fm（%.1f%%），yaw 误差 %.2f°\n", r.path, pos_err, 100 * pos_err / r.path,
                yaw_err / kD2R);
    EXPECT_LT(pos_err, 0.05 * r.path);
    EXPECT_LT(yaw_err, 2 * kD2R);
}

TEST(VioEstimator, WithoutPlanarStillWorks) {
    auto p = up_camera();
    p.planar = false;
    const Result r = run(22.0, p, Truth());
    ASSERT_TRUE(r.running);
    const double pos_err = (r.est.translation() - r.truth.translation()).norm();
    std::printf("不加平面约束：路程 %.2fm，终点误差 %.3fm\n", r.path, pos_err);
    EXPECT_LT(pos_err, 0.10 * r.path);
}

TEST(VioEstimator, StaysStillWhenStill) {
    const Result r = run(8.0, up_camera(), [] { Truth t; t.scale = 0.0; return t; }());
    // scale=0 只有 yaw 转动，没有平移：视觉没有基线定不了深度，全靠 IMU，6s 实测漂 ~6cm
    ASSERT_TRUE(r.running);
    EXPECT_LT(r.est.translation().norm(), 0.10);
}

namespace {

// 绕半径 R 的圆跑 laps 圈（车头沿切线），每个地标带固定的随机 ORB 描述子（每次观测随机翻 4 位）
struct LoopRun {
    double err_end = 0, path = 0;
    long applied = 0, pnp_ok = 0, resets = 0;
};

LoopRun run_circle(bool loop_on, double laps, double gyro_scale, int max_feats, double px_noise, bool lio = false,
                   bool vision = true, double acc_noise = -1, double acc_bias = 0.0) {
    constexpr double R = 0.8, W = 0.3, T0 = 1.5;
    vio::EstimatorParams p = up_camera();
    p.fx = 700;
    p.loop.enable = loop_on;
    p.loop.min_gap = 15.0;
    p.use_lio = lio;
    p.use_vision = vision;
    if (acc_noise > 0) p.acc_noise = acc_noise;
    gtsam::Pose2 lio_acc;
    gtsam::Pose2 lio_prev_truth;
    vio::Estimator est(p);
    std::mt19937 rng(11);
    std::normal_distribution<double> n(0, 1);
    std::uniform_real_distribution<double> ux(-3, 3), uy(-2.5, 4);
    std::uniform_int_distribution<int> byte(0, 255), bit(0, 255);
    std::vector<gtsam::Point3> lm;
    std::vector<vio::Desc> dsc;
    for (int i = 0; i < 2500; ++i) {
        lm.emplace_back(ux(rng), uy(rng), 2.5 + 0.2 * n(rng));
        vio::Desc d;
        for (auto& b : d) b = static_cast<uint8_t>(byte(rng));
        dsc.push_back(d);
    }
    const double dur = kStill + T0 + laps * 2 * M_PI / W;
    LoopRun out;
    gtsam::Point3 prev(0, 0, 0);
    gtsam::Pose3 T;
    for (int i = 0; i <= static_cast<int>(dur * 200); ++i) {
        const double t = i / 200.0, u = std::max(0.0, t - kStill);
        const double e = std::exp(-u / T0);
        const double th = W * (u - T0 * (1 - e)), thd = W * (1 - e), thdd = t < kStill ? 0.0 : W / T0 * e;
        const gtsam::Vector3 a(R * (thdd * std::cos(th) - thd * thd * std::sin(th)),
                               R * (thdd * std::sin(th) + thd * thd * std::cos(th)), 0);
        T = gtsam::Pose3(gtsam::Rot3::Rz(th), gtsam::Point3(R * std::sin(th), R * (1 - std::cos(th)), 0));
        est.set_still(t < kStill);
        est.add_imu(t, T.rotation().unrotate(a + gtsam::Vector3(0, 0, kG)) + 0.01 * gtsam::Vector3(n(rng), n(rng), n(rng)) +
                           gtsam::Vector3(acc_bias, -acc_bias, 0),
                    gtsam::Vector3(0, 0, gyro_scale * thd) + 0.001 * gtsam::Vector3(n(rng), n(rng), n(rng)));
        if (lio && i % 20 == 10) {   // lio 10Hz：帧间相对运动 + 噪声，转角少报 2%（ICP 常见），晚到 0.1s 也没关系
            const gtsam::Pose2 cur(T.x(), T.y(), T.rotation().yaw());
            gtsam::Pose2 d = lio_prev_truth.between(cur);
            d = gtsam::Pose2(d.x() + 0.003 * n(rng), d.y() + 0.003 * n(rng), d.theta() * 0.98 + 0.001 * n(rng));
            lio_acc = lio_acc * d;
            lio_prev_truth = cur;
            est.add_lio(t, lio_acc.x(), lio_acc.y(), lio_acc.theta(), true);
        }
        if (i % 7 == 0) {
            const gtsam::Pose3 Tc = T * p.T_imu_cam;
            std::vector<vio::Feature> feats;
            std::vector<int> lid;
            for (std::size_t k = 0; k < lm.size() && static_cast<int>(feats.size()) < max_feats; ++k) {
                const gtsam::Point3 pc = Tc.transformTo(lm[k]);
                if (pc.z() < 0.3) continue;
                const double xn = pc.x() / pc.z() + px_noise / 700 * n(rng), yn = pc.y() / pc.z() + px_noise / 700 * n(rng);
                const double uu = 700 * xn + 320, vv = 700 * yn + 240;
                if (uu < 0 || uu >= 640 || vv < 0 || vv >= 480) continue;
                // 地标第一次 / 再次进视野会被前端当成新点：id 每过一阵换一次，回环只能靠描述子认出来
                const int64_t id = static_cast<int64_t>(k) * 1000 + static_cast<int64_t>(t / 6.0);
                feats.push_back({id, cv::Point2f(uu, vv), cv::Point2f(xn, yn), 10});
                lid.push_back(static_cast<int>(k));
            }
            if (est.add_frame(t, feats)) {
                cv::Mat desc(static_cast<int>(feats.size()), 32, CV_8U);
                std::vector<int64_t> ids;
                for (std::size_t j = 0; j < feats.size(); ++j) {
                    vio::Desc d = dsc[lid[j]];
                    for (int f = 0; f < 4; ++f) d[bit(rng) / 8] ^= static_cast<uint8_t>(1 << (bit(rng) % 8));
                    std::memcpy(desc.ptr(static_cast<int>(j)), d.data(), 32);
                    ids.push_back(feats[j].id);
                }
                est.attach_descriptors(ids, desc);
            }
        }
        out.path += (T.translation() - prev).norm();
        prev = T.translation();
    }
    gtsam::NavState nav;
    est.latest(dur, nav);
    out.err_end = (nav.pose().translation() - T.translation()).norm();
    out.applied = est.loop_stats().applied;
    out.pnp_ok = est.loop_stats().pnp_ok;
    out.resets = est.stats().resets;
    const auto& ls = est.loop_stats();
    std::printf("  [loop=%d] 库 %zu 帧，查询 %ld，候选 %ld，PnP 成功 %ld，拒绝 %ld，采用 %ld\n", loop_on, est.loop_db_size(),
                ls.queries, ls.candidates, ls.pnp_ok, ls.rejected, ls.applied);
    return out;
}

}  // namespace

TEST(VioLoop, CircleTwoLapsVio) {
    const LoopRun r = run_circle(false, 2.0, 1.0, 120, 1.0);
    std::printf("纯 VIO 两圈 %.1fm：终点误差 %.3fm（%.1f%%）\n", r.path, r.err_end, 100 * r.err_end / r.path);
    EXPECT_EQ(r.resets, 0);
    EXPECT_LT(r.err_end, 0.03 * r.path);
}

TEST(VioLoop, CircleTwoLapsLioImu) {
    const LoopRun r = run_circle(false, 2.0, 1.0, 120, 1.0, true, false);
    std::printf("lio + IMU 两圈 %.1fm：终点误差 %.3fm\n", r.path, r.err_end);
    EXPECT_EQ(r.resets, 0);
    EXPECT_LT(r.err_end, 0.05 * r.path);
}

TEST(VioLoop, LioDominatesBadAccel) {
    // 加速度计很差（噪声参数放大到 0.1），lio 还是要把平移拉住
    const LoopRun r = run_circle(false, 1.0, 1.0, 120, 1.0, true, false, 0.1, 0.3);
    std::printf("加速度计零偏 0.3m/s² + lio：终点误差 %.3fm\n", r.err_end);
    EXPECT_LT(r.err_end, 0.10);
}

TEST(VioLoop, CircleTwoLapsLioImuVision) {
    const LoopRun r = run_circle(false, 2.0, 1.0, 120, 1.0, true, true);
    std::printf("lio + IMU + 视觉 两圈 %.1fm：终点误差 %.3fm\n", r.path, r.err_end);
    EXPECT_EQ(r.resets, 0);
    EXPECT_LT(r.err_end, 0.03 * r.path);
}

TEST(VioLoop, CircleTwoLapsLoopReducesDrift) {
    const LoopRun off = run_circle(false, 2.0, 1.015, 120, 1.5);
    const LoopRun on = run_circle(true, 2.0, 1.015, 120, 1.5);
    std::printf("两圈 %.1fm：不回环终点误差 %.3fm；回环 %.3fm（PnP 成功 %ld 次，采用 %ld 次）\n", on.path, off.err_end,
                on.err_end, on.pnp_ok, on.applied);
    EXPECT_EQ(on.resets, 0);
    EXPECT_GT(on.applied, 0);
    EXPECT_LE(on.err_end, off.err_end + 0.02);
}

TEST(VioLoop, HalfLapLoopDoesNotHurt) {
    // 半圈：终点离起点 1.6m，朝天相机看到的天花板（~2m 宽）还有重叠，可能会回环；回环了也不能让误差变大
    const LoopRun off = run_circle(false, 0.5, 1.0, 120, 1.0);
    const LoopRun on = run_circle(true, 0.5, 1.0, 120, 1.0);
    std::printf("半圈：不回环 %.3fm，回环 %.3fm（采用 %ld 次）\n", off.err_end, on.err_end, on.applied);
    EXPECT_EQ(on.resets, 0);
    EXPECT_LE(on.err_end, off.err_end + 0.02);
}
