// 新固件上行帧解析（common.hpp）和 IMU 积分里程计（imu_odom.hpp）单元测试
#include "common.hpp"
#include "imu_odom.hpp"

#include <gtest/gtest.h>

#include <sstream>
#include <string>

using namespace robot_bridge;

namespace {

std::vector<uint8_t> hex(const std::string& s) {
    std::istringstream in(s);
    std::vector<uint8_t> out;
    std::string b;
    while (in >> b) out.push_back(static_cast<uint8_t>(std::stoul(b, nullptr, 16)));
    return out;
}

// 上位机通信接口文档 11.2
const char* kStill = "00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 "
                     "C3 F5 1C 41 00 00 00 00 00 00 00 00 00 00 00 00 0F 34";
const char* kYaw90 = "00 00 B4 42 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 "
                     "C3 F5 1C 41 00 00 00 00 00 00 00 00 00 00 00 00 F5 CB";
const char* kMixed = "79 E9 F6 42 66 66 36 C2 00 00 48 C1 00 00 E8 40 8F C2 F5 3D 7B 14 AE BE "
                     "E1 7A 1C 41 00 00 C0 3F 00 00 10 C0 66 66 36 42 19 FE";

using V3 = ImuOdom::V3;
constexpr double kDeg = M_PI / 180.0;

}  // namespace

TEST(UpFrame, DocExamples) {
    const auto still = hex(kStill), yaw90 = hex(kYaw90), mixed = hex(kMixed);
    ASSERT_EQ(still.size(), 42u);
    EXPECT_TRUE(crc16_verify(still.data(), 42));
    EXPECT_TRUE(crc16_verify(yaw90.data(), 42));
    EXPECT_TRUE(crc16_verify(mixed.data(), 42));

    UpFrameParser p;
    std::vector<PcUpFrame> got;
    p.push(mixed.data(), mixed.size(), [&](const PcUpFrame& f) { got.push_back(f); });
    ASSERT_EQ(got.size(), 1u);
    EXPECT_NEAR(got[0].Yaw, 123.456f, 1e-3);
    EXPECT_NEAR(got[0].Yaw_Speed, -45.6f, 1e-3);
    EXPECT_NEAR(got[0].Pitch, -12.5f, 1e-6);
    EXPECT_NEAR(got[0].Roll, 7.25f, 1e-6);
    EXPECT_NEAR(got[0].Acc[1], -0.34f, 1e-5);
    EXPECT_NEAR(got[0].Acc[2], 9.78f, 1e-5);
    EXPECT_NEAR(got[0].Gyro[2], 45.6f, 1e-4);
}

TEST(UpFrame, ResyncsAcrossGarbageAndSplitChunks) {
    std::vector<uint8_t> s = {0x12, 0x34, 0x56};
    for (const char* h : {kYaw90, kStill, kYaw90}) {
        const auto f = hex(h);
        s.insert(s.end(), f.begin(), f.end());
    }
    UpFrameParser p;
    std::vector<float> yaws;
    for (std::size_t i = 0; i < s.size(); i += 7)                 // 每次只到 7 字节
        p.push(s.data() + i, std::min<std::size_t>(7, s.size() - i),
               [&](const PcUpFrame& f) { yaws.push_back(f.Yaw); });
    EXPECT_EQ(yaws, (std::vector<float>{90.f, 0.f, 90.f}));
    EXPECT_EQ(p.dropped(), 3u);
}

TEST(UpFrame, AveragerKeepsLatestYaw) {
    UpFrameAverager avg(2);
    PcUpFrame a{}, b{}, out{};
    a.Yaw = 10; a.Gyro[2] = 1;
    b.Yaw = 11; b.Gyro[2] = 3;
    EXPECT_FALSE(avg.add(a, out));
    ASSERT_TRUE(avg.add(b, out));
    EXPECT_FLOAT_EQ(out.Yaw, 11.f);
    EXPECT_FLOAT_EQ(out.Gyro[2], 2.f);
}

namespace {
// 10-30 实测：安装倾角绕 x +3.58°、绕 y −2.12°，陀螺零偏 (−0.30, +0.50, 0)°/s
const V3 kG = {0.359, 0.625, 9.758};
const V3 kBias = {-0.30 * kDeg, 0.50 * kDeg, -0.003 * kDeg};

ImuOdom calibrated(ImuOdomParams p = {}) {
    ImuOdom o(p);
    for (int i = 0; i < 2 * 200 + 1; ++i) o.update(kBias, kG, 0.005);
    EXPECT_TRUE(o.ready());
    return o;
}
}  // namespace

TEST(ImuOdom, CalibrationLevelsTiltAndRemovesBias) {
    ImuOdom o = calibrated();
    const auto up = ImuOdom::rotate(o.q(), kG);                  // 调平后重力应在世界 +z
    EXPECT_NEAR(up[0], 0.0, 1e-9);
    EXPECT_NEAR(up[1], 0.0, 1e-9);
    for (int i = 0; i < 3; ++i) EXPECT_NEAR(o.bias()[i], kBias[i], 1e-12);

    const double yaw0 = o.rpy()[2];   // 纯倾斜的 ZYX 欧拉角 yaw 也不是 0（两个倾角耦合），比变化量
    for (int i = 0; i < 60 * 200; ++i) o.update(kBias, kG, 0.005);   // 静止 60s
    EXPECT_LT(std::hypot(o.pos()[0], o.pos()[1]), 1e-6);
    EXPECT_NEAR(o.rpy()[2], yaw0, 1e-9);
    EXPECT_TRUE(o.still());
}

TEST(ImuOdom, CalibrationRestartsWhenMoving) {
    ImuOdom o;
    for (int i = 0; i < 300; ++i) o.update(kBias, kG, 0.005);       // 1.5s 静止
    o.update({0, 0, 0.5}, kG, 0.005);                                 // 有人推了一下
    for (int i = 0; i < 300; ++i) o.update(kBias, kG, 0.005);       // 再 1.5s：不够 2s
    EXPECT_FALSE(o.ready());
}

TEST(ImuOdom, YawFollowsGyroAndStopsWithZupt) {
    ImuOdomParams p;
    p.kp = 0.0;                                                       // 只测积分
    ImuOdom o = calibrated(p);
    const double yaw0 = o.rpy()[2];
    // 机体 z 在世界系里是 up 方向（有倾角），绕机体 z 转 90° 等于绕世界 z 转 90°（近似 cos4°）
    const V3 w = {kBias[0], kBias[1], kBias[2] + 0.5};
    for (int i = 0; i < static_cast<int>(M_PI / 2 / 0.5 * 200); ++i) o.update(w, kG, 0.005);
    EXPECT_NEAR(o.rpy()[2] - yaw0, M_PI / 2, 2 * kDeg);
    EXPECT_FALSE(o.still());
    for (int i = 0; i < 200; ++i) o.update(kBias, kG, 0.005);
    EXPECT_TRUE(o.still());
    EXPECT_NEAR(std::hypot(o.vel()[0], o.vel()[1]), 0.0, 1e-12);
}

TEST(ImuOdom, ConstantAccelerationIntegratesPosition) {
    ImuOdomParams p;
    p.kp = 0.0;
    p.zupt = false;
    ImuOdom o = calibrated(p);
    // 世界系水平加速 0.2m/s² 1s：机体系 = 重力 + 旋转回机体的 0.2
    const auto qc = ImuOdom::Q{o.q()[0], -o.q()[1], -o.q()[2], -o.q()[3]};
    const V3 ab = ImuOdom::rotate(qc, V3{0.2, 0, o.g()});
    for (int i = 0; i < 200; ++i) o.update(kBias, ab, 0.005);
    EXPECT_NEAR(o.vel()[0], 0.2, 1e-6);
    EXPECT_NEAR(o.pos()[0], 0.1, 2e-3);                             // ½at²，一阶积分误差 ~at·dt/2
}
