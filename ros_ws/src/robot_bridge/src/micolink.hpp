#pragma once
// 微空 MicoVIO 的 MicoLink 协议（2026-10-31 按实测和网页抓包整理，没有官方文档）
//   帧：EF | dev | sys | msg_id | seq | len | payload[len] | chk
//   chk = 从 EF 到 payload 最后一字节的累加和 & 0xFF；多字节字段小端
//   设备 dev=0x14 sys=0x01；主机 dev=0x01 sys=0x00
//   设备要 DTR 拉高 + 主机每秒一帧心跳（0x01）才输出
//
// 0x56 位姿（56B，40~100Hz）。字段含义是推断的：
//   [0..3]  hdr：hdr[1]=0x0f && hdr[2]=0x01 时在跟踪，hdr[3] 像特征点数；
//           08 00 ff = 没初始化，1d 03 ff / 0d 03 ff = 不跟踪（位置冻住、速度全 0）
//   [4..7]  t_ms（设备开机毫秒）  [8..11] t2_ms（比 t_ms 早 30~80ms，像图像时刻）
//   [12..15] flag（int32，不是跟踪状态）
//   [16..51] 9 个 float：位置 xyz(m)、速度 xyz(m/s)、欧拉角 roll pitch yaw(度)
//   [52..53] u16（静止约 60~280，快转时上千，像误差指标）  [54] u8（一直是 100）
// 0x59 状态（6B，1Hz）：u16 status（1 = 正常，1025 = 跟踪丢失）+ u32 t_ms
// 0x01 心跳（13B，1Hz）：u32 t_ms + 固件版本 3 字节 + ...
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace micolink {

constexpr uint8_t kHead = 0xEF;
constexpr uint8_t kMsgHeartbeat = 0x01;
constexpr uint8_t kMsgOdom = 0x56;
constexpr uint8_t kMsgStatus = 0x59;

struct Frame {
    uint8_t dev = 0, sys = 0, id = 0, seq = 0;
    std::vector<uint8_t> payload;
};

inline uint8_t checksum(const uint8_t* p, std::size_t n) {
    unsigned s = 0;
    for (std::size_t i = 0; i < n; ++i) s += p[i];
    return static_cast<uint8_t>(s & 0xFF);
}

// 流式拆帧：任意分块喂入，校验不过丢 1 字节重新找帧头
class Parser {
public:
    template <class F>
    void feed(const uint8_t* data, std::size_t n, F&& on_frame) {
        buf_.insert(buf_.end(), data, data + n);
        std::size_t i = 0;
        while (true) {
            while (i < buf_.size() && buf_[i] != kHead) ++i;
            if (buf_.size() - i < 6) break;
            const std::size_t len = buf_[i + 5];
            if (buf_.size() - i < 7 + len) break;
            const uint8_t* f = buf_.data() + i;
            if (checksum(f, 6 + len) != f[6 + len]) {
                ++bad_;
                ++i;
                continue;
            }
            Frame fr;
            fr.dev = f[1]; fr.sys = f[2]; fr.id = f[3]; fr.seq = f[4];
            fr.payload.assign(f + 6, f + 6 + len);
            if (have_seq_) lost_ += static_cast<uint8_t>(fr.seq - last_seq_ - 1);
            last_seq_ = fr.seq;
            have_seq_ = true;
            i += 7 + len;
            on_frame(fr);
        }
        buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(i));
    }
    uint64_t bad() const { return bad_; }
    uint64_t lost() const { return lost_; }

private:
    std::vector<uint8_t> buf_;
    uint64_t bad_ = 0, lost_ = 0;
    uint8_t last_seq_ = 0;
    bool have_seq_ = false;
};

template <class T>
inline T rd(const uint8_t* p) { T v; std::memcpy(&v, p, sizeof(T)); return v; }   // 小端主机

struct Odom {
    uint8_t hdr[4] = {0, 0, 0, 0};
    uint32_t t_ms = 0, t2_ms = 0;
    int32_t flag = 0;
    float pos[3] = {0, 0, 0}, vel[3] = {0, 0, 0}, rpy_deg[3] = {0, 0, 0};
    uint16_t err = 0;
    uint8_t quality = 0;
    bool tracking() const { return hdr[1] == 0x0f && hdr[2] == 0x01; }
    int features() const { return tracking() ? hdr[3] : 0; }
};

inline bool decode_odom(const Frame& f, Odom& o) {
    if (f.id != kMsgOdom || f.payload.size() != 56) return false;
    const uint8_t* p = f.payload.data();
    std::memcpy(o.hdr, p, 4);
    o.t_ms = rd<uint32_t>(p + 4);
    o.t2_ms = rd<uint32_t>(p + 8);
    o.flag = rd<int32_t>(p + 12);
    for (int k = 0; k < 3; ++k) {
        o.pos[k] = rd<float>(p + 16 + 4 * k);
        o.vel[k] = rd<float>(p + 28 + 4 * k);
        o.rpy_deg[k] = rd<float>(p + 40 + 4 * k);
    }
    o.err = rd<uint16_t>(p + 52);
    o.quality = p[54];
    return true;
}

inline bool decode_status(const Frame& f, uint16_t& status) {
    if (f.id != kMsgStatus || f.payload.size() != 6) return false;
    status = rd<uint16_t>(f.payload.data());
    return true;
}

// 设备系（z 朝下，10-31 实测左转 yaw 变负）→ ROS 约定（z 朝上、逆时针为正）：绕 x 转 180°
//   y → -y，z → -z，yaw → -yaw，pitch → -pitch，roll 不变；角度转成弧度，yaw 包到 (-π, π]
//   VIO 的 yaw 零点不是开机时的车头（10-31 起始就是 98°），和 lio/odom 系差一个常数 yaw，用的人自己对齐
//   （lio_ekf 的 update_yaw 第一帧会记偏差；odom_align.py 拟合旋转）
struct RosPose {
    double pos[3], vel[3], rpy[3];
};

inline double wrap_pi(double a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a <= -M_PI) a += 2 * M_PI;
    return a;
}

inline RosPose to_ros(const Odom& o) {
    RosPose r;
    const double d2r = M_PI / 180.0;
    for (int k = 0; k < 3; ++k) {
        const double sgn = k == 0 ? 1.0 : -1.0;
        r.pos[k] = sgn * o.pos[k];
        r.vel[k] = sgn * o.vel[k];
    }
    r.rpy[0] = o.rpy_deg[0] * d2r;
    r.rpy[1] = -o.rpy_deg[1] * d2r;
    r.rpy[2] = wrap_pi(-o.rpy_deg[2] * d2r);
    return r;
}

// 主机心跳，照抄微空网页每秒发的帧
inline std::vector<uint8_t> host_heartbeat(uint8_t seq, uint32_t t_ms) {
    std::vector<uint8_t> f = {kHead, 0x01, 0x00, kMsgHeartbeat, seq, 13};
    for (int k = 0; k < 4; ++k) f.push_back(static_cast<uint8_t>(t_ms >> (8 * k)));
    const uint8_t tail[9] = {0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00};
    f.insert(f.end(), tail, tail + 9);
    f.push_back(checksum(f.data(), f.size()));
    return f;
}

}  // namespace micolink
