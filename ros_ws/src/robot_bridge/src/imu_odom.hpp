#pragma once
// IMU 纯积分里程计（不融合雷达/lio）：四元数积分陀螺 → 姿态；加速度转世界系减重力 → 积分速度、位置。
// 和 scripts/imu_analyze.py 同一套（10-30 实测离线对比见 HANDOFF）：
//   - 开机先静止 calib_time 秒：陀螺均值 = 零偏，加速度均值 = 重力方向（初始姿态由它调平，安装倾角 ~4°）
//   - Mahony 比例修正：||a|-g| 小时用加速度计把 roll/pitch 拉回，不修 yaw
//   - ZUPT：静止（|ω|、||a|-g| 的低通值都小，持续 zupt_hold 秒）时速度清零，零偏慢慢跟
// 位置只靠加速度二次积分，误差随时间平方涨（10-30 实测 5 分钟漂 23m），只能当参考，不能单独导航
#include <algorithm>
#include <array>
#include <cmath>

namespace robot_bridge {

struct ImuOdomParams {
    double calib_time   = 2.0;    // s，开机静止标定时长
    double calib_max_w  = 0.03;   // rad/s，标定期间 |ω| 超过它就重来（有人推车）
    double kp           = 1.0;    // 1/s，Mahony 倾角修正增益，0 = 不修
    double kp_acc_gate  = 0.3;    // m/s²，||a|-g| 超过它不信加速度计
    double still_w      = 0.0087; // rad/s（0.5°/s）
    double still_a      = 0.05;   // m/s²
    double still_tau    = 0.05;   // s，静止判据的低通时间常数（压掉单帧尖峰）
    double zupt_hold    = 0.2;    // s
    double bias_tau     = 30.0;   // s，静止时零偏跟随时间常数，<=0 不跟
    bool   zupt         = true;
};

class ImuOdom {
public:
    using V3 = std::array<double, 3>;
    using Q  = std::array<double, 4>;   // w x y z，机体 → 世界

    explicit ImuOdom(const ImuOdomParams& p = {}) : p_(p) {}

    void reset() {
        ready_ = false;
        n_ = 0; t_calib_ = 0.0;
        w_sum_ = a_sum_ = V3{};
        q_ = Q{1, 0, 0, 0}; v_ = p_pos_ = V3{};
        still_t_ = 0.0; w_lp_ = a_lp_ = 1.0;
    }

    // w: rad/s，a: m/s²，都是机体系；dt: s。返回是否已标定完、在输出
    bool update(const V3& w, const V3& a, double dt) {
        if (!(dt > 0.0) || dt > 0.1) dt = 0.0;
        if (!ready_) return calibrate(w, a, dt);
        if (dt == 0.0) return true;

        const V3 wc = sub(w, bias_);
        const double na = norm(a);

        // 静止判据：低通后的 |ω|、||a|-g|
        const double k = dt / (p_.still_tau + dt);
        w_lp_ += k * (norm(wc) - w_lp_);
        a_lp_ += k * (std::abs(na - g_) - a_lp_);
        const bool calm = w_lp_ < p_.still_w && a_lp_ < p_.still_a;
        still_t_ = calm ? still_t_ + dt : 0.0;
        still_ = still_t_ >= p_.zupt_hold;
        if (still_ && p_.bias_tau > 0.0) {
            const double kb = dt / p_.bias_tau;
            for (int i = 0; i < 3; ++i) bias_[i] += kb * (w[i] - bias_[i]);
        }

        // 姿态：Mahony 比例修正 + 一阶四元数积分
        V3 we = wc;
        if (p_.kp > 0.0 && na > 1e-6 && std::abs(na - g_) < p_.kp_acc_gate) {
            const V3 up = rotate(conj(q_), V3{0, 0, 1});          // 世界 z 在机体系
            const V3 e  = cross(scale(a, 1.0 / na), up);
            for (int i = 0; i < 3; ++i) we[i] += p_.kp * e[i];
        }
        q_ = normalize(mul(q_, Q{1.0, 0.5 * we[0] * dt, 0.5 * we[1] * dt, 0.5 * we[2] * dt}));

        // 速度、位置（世界系）
        V3 aw = rotate(q_, a);
        aw[2] -= g_;
        if (p_.zupt && still_) {
            v_ = V3{};
        } else {
            for (int i = 0; i < 3; ++i) v_[i] += aw[i] * dt;
        }
        for (int i = 0; i < 3; ++i) p_pos_[i] += v_[i] * dt;
        w_body_ = wc;
        return true;
    }

    bool ready() const { return ready_; }
    bool still() const { return still_; }
    const Q&  q()    const { return q_; }
    const V3& pos()  const { return p_pos_; }
    const V3& vel()  const { return v_; }       // 世界系
    const V3& bias() const { return bias_; }
    const V3& w_body() const { return w_body_; }  // 扣零偏后的角速度
    double g() const { return g_; }

    // 欧拉角 rad：roll pitch yaw（ZYX）
    V3 rpy() const {
        const auto& [w, x, y, z] = q_;
        return {std::atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
                std::asin(std::clamp(2 * (w * y - z * x), -1.0, 1.0)),
                std::atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))};
    }

    // 把机体系重力方向 g 转到世界 +z 的四元数
    static Q level(const V3& g) {
        const V3 u = scale(g, 1.0 / norm(g));
        const V3 v = cross(u, V3{0, 0, 1});
        const double s = norm(v);
        if (s < 1e-9) return u[2] > 0 ? Q{1, 0, 0, 0} : Q{0, 1, 0, 0};
        const double ang = std::atan2(s, u[2]);
        const double h = std::sin(ang / 2) / s;
        return {std::cos(ang / 2), v[0] * h, v[1] * h, v[2] * h};
    }

    static V3 rotate(const Q& q, const V3& v) {
        const auto& [w, x, y, z] = q;
        return {(1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - w * z) * v[1] + 2 * (x * z + w * y) * v[2],
                2 * (x * y + w * z) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - w * x) * v[2],
                2 * (x * z - w * y) * v[0] + 2 * (y * z + w * x) * v[1] + (1 - 2 * (x * x + y * y)) * v[2]};
    }

private:
    bool calibrate(const V3& w, const V3& a, double dt) {
        const V3 ref = n_ ? scale(w_sum_, 1.0 / n_) : V3{};      // 第一帧和 0 比（零偏 ~0.01rad/s）
        if (norm(sub(w, ref)) > p_.calib_max_w) {
            n_ = 0; t_calib_ = 0.0; w_sum_ = a_sum_ = V3{};          // 在动，重来
            return false;
        }
        for (int i = 0; i < 3; ++i) { w_sum_[i] += w[i]; a_sum_[i] += a[i]; }
        ++n_;
        t_calib_ += dt;
        if (t_calib_ < p_.calib_time) return false;
        bias_ = scale(w_sum_, 1.0 / n_);
        const V3 gb = scale(a_sum_, 1.0 / n_);
        g_ = norm(gb);
        q_ = level(gb);
        v_ = p_pos_ = V3{};
        ready_ = true;
        return true;
    }

    static V3 sub(const V3& a, const V3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
    static V3 scale(const V3& a, double s) { return {a[0] * s, a[1] * s, a[2] * s}; }
    static double norm(const V3& a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }
    static V3 cross(const V3& a, const V3& b) {
        return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    }
    static Q conj(const Q& q) { return {q[0], -q[1], -q[2], -q[3]}; }
    static Q mul(const Q& p, const Q& q) {
        return {p[0] * q[0] - p[1] * q[1] - p[2] * q[2] - p[3] * q[3],
                p[0] * q[1] + p[1] * q[0] + p[2] * q[3] - p[3] * q[2],
                p[0] * q[2] - p[1] * q[3] + p[2] * q[0] + p[3] * q[1],
                p[0] * q[3] + p[1] * q[2] - p[2] * q[1] + p[3] * q[0]};
    }
    static Q normalize(const Q& q) {
        const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
        return {q[0] / n, q[1] / n, q[2] / n, q[3] / n};
    }

    ImuOdomParams p_;
    bool ready_ = false;
    int n_ = 0;
    double t_calib_ = 0.0;
    V3 w_sum_{}, a_sum_{};
    V3 bias_{}, w_body_{};
    double g_ = 9.81;
    Q q_{1, 0, 0, 0};
    V3 v_{}, p_pos_{};
    double still_t_ = 0.0, w_lp_ = 1.0, a_lp_ = 1.0;
    bool still_ = false;
};

}  // namespace robot_bridge
