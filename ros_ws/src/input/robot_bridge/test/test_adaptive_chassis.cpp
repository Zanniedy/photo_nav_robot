#include "adaptive_chassis_model.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <deque>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using robot_bridge::AdaptiveChassisParams;
using robot_bridge::ChassisDualEstimator;
using robot_bridge::ChassisStateSnapshot;
using robot_bridge::OnlineChassisModel;

TEST(AdaptiveChassisModel, TwoDimCouplingAndMonotoneInverse) {
    OnlineChassisModel m;

    // 实测现象验证：同等 u_wz=0.25，行进中角速度应显著高于原地转
    const double w_inplace = m.predictSteadyW(0.0, 0.25);
    const double w_moving  = m.predictSteadyW(0.45, 0.25);
    EXPECT_GT(w_moving, w_inplace * 1.25);

    // 行进中 |u_wz| < 0.14 死区悬崖验证
    EXPECT_DOUBLE_EQ(m.predictSteadyW(0.45, 0.12), 0.0);
    EXPECT_GT(m.predictSteadyW(0.45, 0.20), 0.30);

    // 逆解一致性：给期望 (0.25 m/s, 0.35 rad/s)，反解后再前向应吻合 < 0.015
    double u_v = 0.0, u_w = 0.0;
    m.invertToU(0.25, 0.35, 0.02, 0.12, 0.08, 0.60, u_v, u_w);
    EXPECT_GT(u_v, 0.20);
    EXPECT_LT(u_v, 0.60);
    EXPECT_NEAR(m.predictSteadyV(u_v, u_w), 0.25, 0.015);
    EXPECT_NEAR(m.predictSteadyW(u_v, u_w), 0.35, 0.02);

    // 原地转需要比行进中更大的 u_wz 才能达到相同 0.50 rad/s
    double u_v0 = 0.0, u_w_static = 0.0, u_w_moving = 0.0;
    m.invertToU(0.0, 0.50, 0.02, 0.12, 0.08, 0.60, u_v0, u_w_static);
    m.invertToU(0.30, 0.50, 0.02, 0.12, 0.08, 0.60, u_v0, u_w_moving);
    EXPECT_LT(u_w_moving, u_w_static);
}

TEST(ChassisDualEstimator, AdaptsToBatteryDropAndPayloadWithoutCollinearityBlowup) {
    AdaptiveChassisParams p;
    ChassisDualEstimator est(p);

    // 模拟真实底盘：电池掉电 25%（真实增益降为 0.66），延迟 0.24s，惯量 tau=0.22s
    const double true_k_v = 0.66;
    const double true_dz_v = 0.15;
    const double true_td = 0.24;
    const double true_tau = 0.22;

    const double dt = 0.02;  // 50Hz
    double v_real = 0.0;
    std::deque<double> delay_buf(static_cast<size_t>(std::round(true_td / dt)), 0.0);

    const double dz_before = est.model().u_dz_v();
    for (int step = 0; step < 1200; ++step) {
        const double t = step * dt;
        // 巡航直行 u_vx = 0.55（持续稳态）
        const double u_vx = (t > 1.0) ? 0.55 : 0.0;
        const double u_wz = 0.0;

        delay_buf.push_back(u_vx);
        const double u_del = delay_buf.front();
        delay_buf.pop_front();
        const double v_ss = (u_del > true_dz_v) ? true_k_v * (u_del - true_dz_v) : 0.0;
        v_real += (v_ss - v_real) * (dt / true_tau);

        est.predict(t, dt, u_vx, u_wz);
        est.updateGyro(t, 0.0);
        if (step % 5 == 0) {  // 10Hz LIO
            est.updateOdom(t, v_real, 0.0, 0.002);
        }
    }

    const auto snap = est.snapshot(1200 * dt, 0.60);
    EXPECT_DOUBLE_EQ(snap.health, 1.0);
    // 1. 线速度估计精确贴合真实车速
    EXPECT_NEAR(snap.v_hat, v_real, 0.02);
    // 2. 慢层 k_v_fwd 自动从 0.88 收敛向真实 0.66，v_max_eff 同步下调反哺 MINCO
    EXPECT_LT(snap.k_v_fwd, 0.76);
    EXPECT_GT(snap.k_v_fwd, 0.56);
    EXPECT_LT(snap.v_max_eff, 0.35);
    // 3. 匀速段死区不被共线拉飞（保持在合理范围内）
    EXPECT_NEAR(snap.u_dz_v, dz_before, 0.03);
}

TEST(ChassisDualEstimator, StallGuardProtectsGainFromWallBlock) {
    ChassisDualEstimator est;
    const double k_init = est.model().k_v_fwd();

    // 持续下发前进指令 u_vx=0.55，但车顶墙完全不动 v_real=0
    const double dt = 0.02;
    for (int step = 0; step < 300; ++step) {
        const double t = step * dt;
        est.predict(t, dt, 0.55, 0.0);
        est.updateGyro(t, 0.0);
        if (step % 5 == 0) {
            est.updateOdom(t, 0.0, 0.0, 0.002);
        }
    }

    // 失速门控应阻止慢层增益被拉垮，同时快层 d_v 感知到速度缺口
    EXPECT_NEAR(est.model().k_v_fwd(), k_init, 1e-6);
    EXPECT_LT(est.snapshot(6.0, 0.60).d_v, -0.05);
}

TEST(ChassisDualEstimator, SnapshotRoundTripProtocol) {
    ChassisStateSnapshot a;
    a.v_hat = 0.27;
    a.w_hat = -0.41;
    a.a_hat = 0.12;
    a.d_v = -0.04;
    a.d_w = 0.08;
    a.t_d_v = 0.25;
    a.t_d_w = 0.18;
    a.tau_v = 0.15;
    a.tau_w = 0.09;
    a.v_max_eff = 0.36;
    a.w_max_eff = 1.25;
    a.a_max_eff = 0.41;
    a.k_v_fwd = 0.82;
    a.k_w_moving = 6.40;
    a.u_dz_v = 0.15;
    a.health = 1.0;

    const auto arr = a.toArray();
    ChassisStateSnapshot b;
    ASSERT_TRUE(ChassisStateSnapshot::fromArray(arr.data(), arr.size(), b));
    EXPECT_DOUBLE_EQ(b.v_hat, a.v_hat);
    EXPECT_DOUBLE_EQ(b.d_v, a.d_v);
    EXPECT_DOUBLE_EQ(b.v_max_eff, a.v_max_eff);
    EXPECT_DOUBLE_EQ(b.health, 1.0);
}
