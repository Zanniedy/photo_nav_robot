// MicoLink 拆帧、解码：帧是 2026-10-31 机器人上 MicoVIO 实录的
#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "micolink.hpp"

namespace {

std::vector<uint8_t> hex(const std::string& s) {
    std::vector<uint8_t> v;
    for (std::size_t i = 0; i + 1 < s.size(); i += 2) v.push_back(static_cast<uint8_t>(std::stoi(s.substr(i, 2), nullptr, 16)));
    return v;
}

const char* kHb = "ef140101eb0da9050700020a0a00014d55010571";
const char* kStatus = "ef140159ec060100a905070005";
const char* kOdom =
    "ef140156ee38020f014aa9050700800507000100000002e7edbb04c6c53c4a8288bdcd35aeb8c5be25b876919ab9"
    "a85ce1c06e405b40fc9ba1be3d00640032";

std::vector<micolink::Frame> parse_all(micolink::Parser& p, const std::vector<uint8_t>& d, std::size_t chunk) {
    std::vector<micolink::Frame> out;
    for (std::size_t i = 0; i < d.size(); i += chunk)
        p.feed(d.data() + i, std::min(chunk, d.size() - i), [&](const micolink::Frame& f) { out.push_back(f); });
    return out;
}

}  // namespace

TEST(MicoLink, ParsesRecordedFramesInSmallChunks) {
    std::vector<uint8_t> d = {0x00, 0xEF, 0x12};   // 垃圾 + 假帧头
    for (auto s : {kHb, kStatus, kOdom}) {
        auto f = hex(s);
        d.insert(d.end(), f.begin(), f.end());
    }
    micolink::Parser p;
    const auto frames = parse_all(p, d, 7);
    ASSERT_EQ(frames.size(), 3u);
    EXPECT_EQ(frames[0].id, 0x01);
    EXPECT_EQ(frames[1].id, 0x59);
    EXPECT_EQ(frames[2].id, 0x56);
    EXPECT_EQ(frames[2].payload.size(), 56u);
    EXPECT_EQ(p.lost(), 1u);   // seq eb → ec → ee，ed 是没录进来的 0x58
}

TEST(MicoLink, DecodesOdomAndStatus) {
    micolink::Parser p;
    std::vector<micolink::Frame> fr;
    auto d = hex(kOdom);
    auto s = hex(kStatus);
    d.insert(d.end(), s.begin(), s.end());
    p.feed(d.data(), d.size(), [&](const micolink::Frame& f) { fr.push_back(f); });
    ASSERT_EQ(fr.size(), 2u);
    micolink::Odom o;
    ASSERT_TRUE(micolink::decode_odom(fr[0], o));
    EXPECT_TRUE(o.tracking());
    EXPECT_EQ(o.features(), 0x4a);
    EXPECT_EQ(o.t_ms, 0x000705a9u);
    EXPECT_GT(o.t_ms, o.t2_ms);
    EXPECT_EQ(o.quality, 100);
    for (float v : o.pos) EXPECT_LT(std::abs(v), 1.0f);
    for (float v : o.rpy_deg) EXPECT_LT(std::abs(v), 180.0f);
    uint16_t st = 0;
    ASSERT_TRUE(micolink::decode_status(fr[1], st));
    EXPECT_EQ(st, 1);
}

TEST(MicoLink, BadChecksumResyncs) {
    auto d = hex(kOdom);
    d[20] ^= 0x55;
    auto good = hex(kHb);
    d.insert(d.end(), good.begin(), good.end());
    micolink::Parser p;
    const auto frames = parse_all(p, d, 64);
    ASSERT_EQ(frames.size(), 1u);
    EXPECT_EQ(frames[0].id, 0x01);
    EXPECT_GE(p.bad(), 1u);
}

TEST(MicoLink, ToRosFlipsZDownFrame) {
    micolink::Odom o;
    o.pos[0] = 1; o.pos[1] = 2; o.pos[2] = 3;
    o.vel[0] = 0.1f; o.vel[1] = 0.2f; o.vel[2] = 0.3f;
    o.rpy_deg[0] = 5; o.rpy_deg[1] = 10; o.rpy_deg[2] = -90;   // 设备里右手朝下的 -90 = 实际左转 90°
    auto r = micolink::to_ros(o);
    EXPECT_DOUBLE_EQ(r.pos[0], 1);
    EXPECT_DOUBLE_EQ(r.pos[1], -2);
    EXPECT_DOUBLE_EQ(r.pos[2], -3);
    EXPECT_NEAR(r.vel[1], -0.2, 1e-6);
    EXPECT_NEAR(r.rpy[0], 5 * M_PI / 180, 1e-9);
    EXPECT_NEAR(r.rpy[1], -10 * M_PI / 180, 1e-9);
    EXPECT_NEAR(r.rpy[2], M_PI / 2, 1e-9);
    // 跨 ±180：设备 -170° → ROS +170°；设备 +179 → ROS -179
    o.rpy_deg[2] = -170;
    EXPECT_NEAR(micolink::to_ros(o).rpy[2], 170 * M_PI / 180, 1e-6);
    o.rpy_deg[2] = 179;
    EXPECT_NEAR(micolink::to_ros(o).rpy[2], -179 * M_PI / 180, 1e-6);
}

TEST(MicoLink, HeartbeatMatchesWebFormat) {
    const auto hb = micolink::host_heartbeat(5, 0x01020304);
    ASSERT_EQ(hb.size(), 20u);
    EXPECT_EQ(hb[0], 0xEF);
    EXPECT_EQ(hb[1], 0x01);
    EXPECT_EQ(hb[3], 0x01);
    EXPECT_EQ(hb[4], 5);
    EXPECT_EQ(hb[5], 13);
    EXPECT_EQ(hb[6], 0x04);
    EXPECT_EQ(hb.back(), micolink::checksum(hb.data(), hb.size() - 1));
    micolink::Parser p;
    int n = 0;
    p.feed(hb.data(), hb.size(), [&](const micolink::Frame&) { ++n; });
    EXPECT_EQ(n, 1);
}
