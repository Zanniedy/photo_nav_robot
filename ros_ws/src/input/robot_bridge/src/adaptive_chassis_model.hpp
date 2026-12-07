#pragma once
// 快慢双层自适应底盘动力学模型与 6D 状态-扰动 EKF（纯 C++17，零外部依赖，便于单测与板端亚毫秒运行）
//
// 架构（Dual-Timescale Estimation，规避单层 9D+ Joint-EKF 匀速段共线不可观发散问题）：
//   1. OnlineChassisModel（在线可更新 2D 耦合前向/逆向模型 + 局部残差网格）：
//      - 显式建模 2026-12-07 实车 openloop_v1 抓到的强 2D 耦合：
//        * 线速度：死区 u_dz_v + 前后独立增益 k_v_fwd/k_v_rev + 转弯轻微拖拽；
//        * 角速度：原地转 (u_dz_w_static, k_w_static) 与 行进中转 (u_dz_w_moving, k_w_moving) 连续混合，
//          解决行进中同等 u_wz 角速度暴涨 +60%~100% 与 |u_wz|<0.14 死区悬崖；
//      - 叠加在线维护的 4x5 双线性残差表（带遗忘衰减与硬限幅），应对电量/载重/地面变化；
//      - 提供有效能力边界 (v_max_eff, w_max_eff, a_max_eff, alpha_max_eff) 反哺 MINCO 与 MPC。
//   2. 快层 6D 状态+扰动 EKF（50~100Hz，全天候满秩可观）：
//      - 状态 x = [v_x, w_z, a_x, d_v, d_w, b_gz]^T
//      - 预测步：按当前估计纯延迟 (t_d_v, t_d_w) 从指令环形队列回查 u(t - t_d)，经 OnlineChassisModel 与一阶惯量 (tau_v, tau_w) 推进；
//      - 观测步：100Hz 陀螺仪 (w_z + b_gz)、10Hz 扣杆臂 LIO 速度 (v_x, w_z)、静止 ZUPT，全部线性更新 + 马氏距离野值门控。
//   3. 慢层门控参数辨识器（1~5Hz，持续激励门控 Persistent Excitation Gating）：
//      - 增益 k_v / k_w：仅在稳态巡航 (|u|>死区+裕度, |du/dt|小, 非失速) 下 RLS 慢更；
//      - 死区 u_dz：仅在静止→刚起动跃变窗口微调；
//      - 延迟 t_d 与惯量 tau：仅在明显加减速激励窗口做互相关/一阶拟合更新；
//      - 2D 残差表：稳态且观测健康时对当前工作点单元做保守在线修正。

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>

namespace robot_bridge {

// 发布到 /robot/chassis_state (std_msgs/Float64MultiArray) 的 16 字段固定协议
struct ChassisStateSnapshot {
    static constexpr int kMsgSize = 16;

    double v_hat{0.0};         // [0]  6D EKF 干净低延迟 base_link 线速度 (m/s)
    double w_hat{0.0};         // [1]  6D EKF 干净低延迟 base_link 角速度 (rad/s)
    double a_hat{0.0};         // [2]  估计纵向加速度 (m/s^2)
    double d_v{0.0};           // [3]  线速度实时扰动/模型缺口 v_real - v_model (m/s)
    double d_w{0.0};           // [4]  角速度实时扰动/模型缺口 w_real - w_model (rad/s)
    double t_d_v{0.25};        // [5]  在线估计线速度纯延迟 (s)
    double t_d_w{0.18};        // [6]  在线估计角速度纯延迟 (s)
    double tau_v{0.14};        // [7]  在线估计线速度惯量时间常数 (s)
    double tau_w{0.09};        // [8]  在线估计角速度惯量时间常数 (s)
    double v_max_eff{0.40};    // [9]  当前电量/载重下 u_max 可达最大线速度 (m/s)
    double w_max_eff{1.40};    // [10] 当前电量/载重下 u_max 可达最大角速度 (rad/s)
    double a_max_eff{0.45};    // [11] 当前载重下可达有效最大加速度 (m/s^2)
    double k_v_fwd{0.88};      // [12] 在线前向线速度增益 (m/s per eff_u)
    double k_w_moving{6.80};   // [13] 在线行进中转向增益 (rad/s per eff_u)
    double u_dz_v{0.15};       // [14] 在线线速度死区门槛 (u)
    double health{0.0};        // [15] 1.0=已融合健康可用，0.0=未初始化或超时

    std::array<double, kMsgSize> toArray() const {
        return {v_hat, w_hat, a_hat, d_v, d_w,
                t_d_v, t_d_w, tau_v, tau_w,
                v_max_eff, w_max_eff, a_max_eff,
                k_v_fwd, k_w_moving, u_dz_v, health};
    }

    static bool fromArray(const double* data, std::size_t n, ChassisStateSnapshot& out) {
        if (!data || n < static_cast<std::size_t>(kMsgSize)) return false;
        for (int i = 0; i < kMsgSize; ++i) {
            if (!std::isfinite(data[i])) return false;
        }
        out.v_hat      = data[0];
        out.w_hat      = data[1];
        out.a_hat      = data[2];
        out.d_v        = data[3];
        out.d_w        = data[4];
        out.t_d_v      = data[5];
        out.t_d_w      = data[6];
        out.tau_v      = data[7];
        out.tau_w      = data[8];
        out.v_max_eff  = data[9];
        out.w_max_eff  = data[10];
        out.a_max_eff  = data[11];
        out.k_v_fwd    = data[12];
        out.k_w_moving = data[13];
        out.u_dz_v     = data[14];
        out.health     = data[15];
        return true;
    }
};

struct AdaptiveChassisParams {
    // 2D 物理骨架初始先验（源自 2026-12-07 实车 openloop_v1 分箱辨识结果）
    double u_dz_v_init{0.15};          // 线速度起步死区 (u)
    double k_v_fwd_init{0.88};         // u_vx=0.60 -> ~0.396 m/s
    double k_v_rev_init{0.95};         // u_vx=-0.60 -> ~-0.43 m/s
    double turn_drag_c{0.08};          // 转弯时对线速度的轻微拖拽耦合系数

    double u_dz_w_static_init{0.08};   // 原地转角速度死区 (u)
    double k_w_static_init{3.40};      // 原地转 u_wz=0.25 -> ~0.58 rad/s
    double u_dz_w_moving_init{0.14};   // 行进中转向死区悬崖门槛 (u)
    double k_w_moving_init{6.80};      // 行进中 u_wz=0.25 -> ~0.75~0.92 rad/s
    double u_moving_full{0.30};        // |u_vx| 达此值完全进入行进中转向模态

    double t_d_v_init{0.25};           // 实测 MCU 线速度纯延迟 (s)
    double t_d_w_init{0.18};           // 实测 MCU 角速度纯延迟 (s)
    double tau_v_init{0.14};           // 线速度一阶惯量时间常数 (s)
    double tau_w_init{0.09};           // 角速度一阶惯量时间常数 (s)

    double nominal_u_max{0.60};        // 计算实时能力边界参考的最大摇杆上限
    double nominal_a_max{0.45};        // 标称加速度基准 (m/s^2)

    // 物理安全上下界（任何在线辨识都严禁突破）
    double k_v_min{0.45},       k_v_max{1.55};
    double k_w_static_min{1.8}, k_w_static_max{6.0};
    double k_w_moving_min{2.5}, k_w_moving_max{10.5};
    double u_dz_v_min{0.06},    u_dz_v_max{0.26};
    double u_dz_w_min{0.04},    u_dz_w_max{0.22};
    double t_d_min{0.08},       t_d_max{0.38};
    double tau_min{0.05},       tau_max{0.42};
    double res_v_clamp{0.12};          // 2D 残差网格单点最大修正 (m/s)
    double res_w_clamp{0.35};          // 2D 残差网格单点最大修正 (rad/s)

    // 6D EKF 噪声配置
    double q_v{0.04};                  // 线速度过程噪声 (m/s)^2/s
    double q_w{0.12};                  // 角速度过程噪声 (rad/s)^2/s
    double q_ax{0.80};                 // 纵向加速度随机游走 (m/s^2)^2/s
    double q_dv{0.025};                // 线速度扰动慢漂过程噪声 (m/s)^2/s
    double q_dw{0.08};                 // 角速度扰动慢漂过程噪声 (rad/s)^2/s
    double q_bgz{1e-5};                // 陀螺零偏随机游走 (rad/s)^2/s

    double r_gyro_w{0.0025};           // 100Hz 陀螺观测方差 (rad/s)^2 (std=0.05)
    double r_odom_v{0.0036};           // 10Hz LIO 线速度观测方差 (m/s)^2 (std=0.06)
    double r_odom_w{0.0064};           // 10Hz LIO 角速度观测方差 (rad/s)^2 (std=0.08)
    double r_acc_x{0.25};              // 可选纵向加速度计观测方差 (m/s^2)^2
    double r_zupt_v{0.0004};           // 静止 ZUPT 线速度观测方差

    // 慢层辨识开关与速率
    bool   enable_slow_param_id{true};
    bool   enable_delay_id{true};
    bool   enable_table_online_update{true};
    double rls_forgetting{0.992};      // 增益 RLS 遗忘因子（~125 帧时间窗口，约 12 秒跟踪掉电/换地）
    double table_learn_rate{0.06};     // 2D 残差网格单次保守更新步长
    double table_decay{0.999};         // 残差网格轻微回弹衰减，防过拟合陈旧工况
};

// 在线可维护 2D 耦合底盘前向/逆向模型（物理骨架 + 4x5 双线性残差表）
class OnlineChassisModel {
public:
    static constexpr int kNv = 5;  // |u_vx| 网格节点
    static constexpr int kNw = 5;  // |u_wz| 网格节点

    explicit OnlineChassisModel(const AdaptiveChassisParams& p = {}) : p_(p) {
        reset();
    }

    void reset() {
        u_dz_v_        = p_.u_dz_v_init;
        k_v_fwd_       = p_.k_v_fwd_init;
        k_v_rev_       = p_.k_v_rev_init;
        u_dz_w_static_ = p_.u_dz_w_static_init;
        k_w_static_    = p_.k_w_static_init;
        u_dz_w_moving_ = p_.u_dz_w_moving_init;
        k_w_moving_    = p_.k_w_moving_init;
        t_d_v_         = p_.t_d_v_init;
        t_d_w_         = p_.t_d_w_init;
        tau_v_         = p_.tau_v_init;
        tau_w_         = p_.tau_w_init;
        res_v_.fill(0.0);
        res_w_.fill(0.0);
    }

    const AdaptiveChassisParams& params() const { return p_; }

    // 参数读取
    double u_dz_v() const { return u_dz_v_; }
    double k_v_fwd() const { return k_v_fwd_; }
    double k_v_rev() const { return k_v_rev_; }
    double u_dz_w_static() const { return u_dz_w_static_; }
    double k_w_static() const { return k_w_static_; }
    double u_dz_w_moving() const { return u_dz_w_moving_; }
    double k_w_moving() const { return k_w_moving_; }
    double t_d_v() const { return t_d_v_; }
    double t_d_w() const { return t_d_w_; }
    double tau_v() const { return tau_v_; }
    double tau_w() const { return tau_w_; }

    // 安全限幅 setter（慢层辨识器调用）
    void setKv(bool forward, double k) {
        const double kc = std::clamp(k, p_.k_v_min, p_.k_v_max);
        if (forward) k_v_fwd_ = kc; else k_v_rev_ = kc;
    }
    void setKwStatic(double k) { k_w_static_ = std::clamp(k, p_.k_w_static_min, p_.k_w_static_max); }
    void setKwMoving(double k) { k_w_moving_ = std::clamp(k, p_.k_w_moving_min, p_.k_w_moving_max); }
    void setUdzV(double d) { u_dz_v_ = std::clamp(d, p_.u_dz_v_min, p_.u_dz_v_max); }
    void setUdzWStatic(double d) { u_dz_w_static_ = std::clamp(d, p_.u_dz_w_min, p_.u_dz_w_max); }
    void setUdzWMoving(double d) { u_dz_w_moving_ = std::clamp(d, p_.u_dz_w_min, p_.u_dz_w_max); }
    void setDelayV(double td) { t_d_v_ = std::clamp(td, p_.t_d_min, p_.t_d_max); }
    void setDelayW(double td) { t_d_w_ = std::clamp(td, p_.t_d_min, p_.t_d_max); }
    void setTauV(double tau) { tau_v_ = std::clamp(tau, p_.tau_min, p_.tau_max); }
    void setTauW(double tau) { tau_w_ = std::clamp(tau, p_.tau_min, p_.tau_max); }

    // 稳态前向模型：给定 MCU 摇杆 (u_vx, u_wz) ∈ [-1, 1]^2，预测稳态 base_link 线速度 (m/s)
    double predictSteadyV(double u_vx, double u_wz) const {
        const double au = std::abs(u_vx);
        if (au <= u_dz_v_) return 0.0;
        const double k = (u_vx >= 0.0) ? k_v_fwd_ : k_v_rev_;
        const double drag = std::max(0.75, 1.0 - p_.turn_drag_c * std::abs(u_wz));
        const double base_v = k * (au - u_dz_v_) * drag;
        const double res = evalGrid(res_v_, au, std::abs(u_wz));
        const double mag = std::max(0.0, base_v + res);
        return (u_vx >= 0.0) ? mag : -mag;
    }

    // 稳态前向模型：给定 MCU 摇杆 (u_vx, u_wz) ∈ [-1, 1]^2，预测稳态 base_link 角速度 (rad/s)
    // 显式捕获原地转 vs 行进中转的死区漂移与增益跃迁
    double predictSteadyW(double u_vx, double u_wz) const {
        const double aw = std::abs(u_wz);
        const double m = movingFactor(u_vx);
        const double u_dz = (1.0 - m) * u_dz_w_static_ + m * u_dz_w_moving_;
        if (aw <= u_dz) return 0.0;
        const double k = (1.0 - m) * k_w_static_ + m * k_w_moving_;
        const double base_w = k * (aw - u_dz);
        const double res = evalGrid(res_w_, std::abs(u_vx), aw);
        const double mag = std::max(0.0, base_w + res);
        return (u_wz >= 0.0) ? mag : -mag;
    }

    // 2D 逆向映射：期望 (v_des, w_des) → 推荐 MCU 摇杆 (u_vx, u_wz)
    // 通过在当前工作点做单调二分反解（8 次迭代精度 < 0.002 u，微秒级、永不震荡）
    void invertToU(double v_des, double w_des,
                   double v_min_cmd, double w_min_static, double w_min_moving,
                   double u_max,
                   double& u_vx_out, double& u_wz_out) const {
        // 1) 先用目标速度估出 u_vx（迭代 2 轮处理轻微转弯拖拽耦合）
        u_vx_out = 0.0;
        u_wz_out = 0.0;
        if (std::abs(v_des) >= v_min_cmd) {
            u_vx_out = solveMonoV(v_des, 0.0, u_max);
        }
        const double m = movingFactor(u_vx_out);
        const double w_min = (1.0 - m) * w_min_static + m * w_min_moving;
        if (std::abs(w_des) >= w_min) {
            u_wz_out = solveMonoW(w_des, u_vx_out, u_max);
        }
        // 第 2 轮精细耦合：把刚解出的 u_wz 代回线速度拖拽项
        if (std::abs(v_des) >= v_min_cmd && std::abs(u_wz_out) > 0.05) {
            u_vx_out = solveMonoV(v_des, u_wz_out, u_max);
        }
    }

    // 在线更新 2D 残差表（带轻微全局衰减防陈旧工况过拟合）
    void updateResidualV(double u_vx, double u_wz, double v_meas_abs) {
        if (!p_.enable_table_online_update) return;
        const double au = std::abs(u_vx);
        if (au <= u_dz_v_ + 0.04) return;
        const double pred = std::abs(predictSteadyV(u_vx, u_wz));
        const double err = std::clamp(v_meas_abs - pred, -p_.res_v_clamp, p_.res_v_clamp);
        applyGridUpdate(res_v_, au, std::abs(u_wz), err, p_.table_learn_rate, p_.res_v_clamp);
    }

    void updateResidualW(double u_vx, double u_wz, double w_meas_abs) {
        if (!p_.enable_table_online_update) return;
        const double m = movingFactor(u_vx);
        const double u_dz = (1.0 - m) * u_dz_w_static_ + m * u_dz_w_moving_;
        const double aw = std::abs(u_wz);
        if (aw <= u_dz + 0.03) return;
        const double pred = std::abs(predictSteadyW(u_vx, u_wz));
        const double err = std::clamp(w_meas_abs - pred, -p_.res_w_clamp, p_.res_w_clamp);
        applyGridUpdate(res_w_, std::abs(u_vx), aw, err, p_.table_learn_rate, p_.res_w_clamp);
    }

    // 实时能力边界（反哺 MINCO 与 MPC 的动态限幅）
    void effectiveCapabilities(double u_max_ref,
                               double& v_max_eff,
                               double& w_max_eff,
                               double& a_max_eff) const {
        const double u_ref = std::clamp(u_max_ref, 0.30, 1.0);
        v_max_eff = std::clamp(predictSteadyV(u_ref, 0.0), 0.14, 0.90);
        w_max_eff = std::clamp(predictSteadyW(0.0, u_ref), 0.35, 2.20);
        // 惯量 tau_v 越大（载重越重）或 v_max 越低（电量越低），可达加速度按比例收敛
        const double gain_ratio = std::clamp(k_v_fwd_ / std::max(0.1, p_.k_v_fwd_init), 0.55, 1.20);
        const double tau_ratio  = std::clamp(p_.tau_v_init / std::max(0.05, tau_v_), 0.50, 1.25);
        a_max_eff = std::clamp(p_.nominal_a_max * gain_ratio * std::sqrt(tau_ratio), 0.22, 0.85);
    }

    double movingFactor(double u_vx) const {
        return std::clamp(std::abs(u_vx) / std::max(0.05, p_.u_moving_full), 0.0, 1.0);
    }

private:
    static constexpr std::array<double, kNv> kGridV = {0.0, 0.25, 0.45, 0.65, 1.0};
    static constexpr std::array<double, kNw> kGridW = {0.0, 0.15, 0.25, 0.40, 0.70};

    static void locateAxis(const std::array<double, 5>& axis, double val,
                           int& i0, int& i1, double& alpha) {
        if (val <= axis.front()) { i0 = i1 = 0; alpha = 0.0; return; }
        if (val >= axis.back())  { i0 = i1 = 4; alpha = 0.0; return; }
        for (int i = 0; i < 4; ++i) {
            if (val <= axis[i + 1]) {
                i0 = i; i1 = i + 1;
                alpha = (val - axis[i]) / std::max(1e-6, axis[i + 1] - axis[i]);
                return;
            }
        }
        i0 = i1 = 4; alpha = 0.0;
    }

    static double evalGrid(const std::array<double, kNv * kNw>& grid, double av, double aw) {
        int iv0, iv1, iw0, iw1;
        double fv, fw;
        locateAxis(kGridV, av, iv0, iv1, fv);
        locateAxis(kGridW, aw, iw0, iw1, fw);
        const double g00 = grid[iv0 * kNw + iw0];
        const double g01 = grid[iv0 * kNw + iw1];
        const double g10 = grid[iv1 * kNw + iw0];
        const double g11 = grid[iv1 * kNw + iw1];
        const double g0 = g00 + fw * (g01 - g00);
        const double g1 = g10 + fw * (g11 - g10);
        return g0 + fv * (g1 - g0);
    }

    void applyGridUpdate(std::array<double, kNv * kNw>& grid,
                         double av, double aw, double err, double lr, double clamp_abs) {
        for (double& cell : grid) cell *= p_.table_decay;
        int iv0, iv1, iw0, iw1;
        double fv, fw;
        locateAxis(kGridV, av, iv0, iv1, fv);
        locateAxis(kGridW, aw, iw0, iw1, fw);
        const double w00 = (1.0 - fv) * (1.0 - fw);
        const double w01 = (1.0 - fv) * fw;
        const double w10 = fv * (1.0 - fw);
        const double w11 = fv * fw;
        auto upd = [&](int iv, int iw, double w) {
            double& c = grid[iv * kNw + iw];
            c = std::clamp(c + lr * w * err, -clamp_abs, clamp_abs);
        };
        upd(iv0, iw0, w00);
        upd(iv0, iw1, w01);
        upd(iv1, iw0, w10);
        upd(iv1, iw1, w11);
    }

    double solveMonoV(double v_des, double u_wz, double u_max) const {
        const double sgn = (v_des >= 0.0) ? 1.0 : -1.0;
        const double target = std::abs(v_des);
        double lo = u_dz_v_;
        double hi = std::max(lo, u_max);
        if (std::abs(predictSteadyV(sgn * hi, u_wz)) <= target) return sgn * hi;
        for (int it = 0; it < 10; ++it) {
            const double mid = 0.5 * (lo + hi);
            if (std::abs(predictSteadyV(sgn * mid, u_wz)) < target) lo = mid;
            else hi = mid;
        }
        return sgn * 0.5 * (lo + hi);
    }

    double solveMonoW(double w_des, double u_vx, double u_max) const {
        const double sgn = (w_des >= 0.0) ? 1.0 : -1.0;
        const double target = std::abs(w_des);
        const double m = movingFactor(u_vx);
        const double u_dz = (1.0 - m) * u_dz_w_static_ + m * u_dz_w_moving_;
        double lo = u_dz;
        double hi = std::max(lo, u_max);
        if (std::abs(predictSteadyW(u_vx, sgn * hi)) <= target) return sgn * hi;
        for (int it = 0; it < 10; ++it) {
            const double mid = 0.5 * (lo + hi);
            if (std::abs(predictSteadyW(u_vx, sgn * mid)) < target) lo = mid;
            else hi = mid;
        }
        return sgn * 0.5 * (lo + hi);
    }

    AdaptiveChassisParams p_;
    double u_dz_v_{0.15}, k_v_fwd_{0.88}, k_v_rev_{0.95};
    double u_dz_w_static_{0.08}, k_w_static_{3.40};
    double u_dz_w_moving_{0.14}, k_w_moving_{6.80};
    double t_d_v_{0.25}, t_d_w_{0.18};
    double tau_v_{0.14}, tau_w_{0.09};
    std::array<double, kNv * kNw> res_v_{};
    std::array<double, kNv * kNw> res_w_{};
};

// 快慢双层底盘估计器：6D EKF (快层) + 持续激励门控参数/延迟/残差表辨识 (慢层)
class ChassisDualEstimator {
public:
    static constexpr int kDim = 6;  // [v_x, w_z, a_x, d_v, d_w, b_gz]

    explicit ChassisDualEstimator(const AdaptiveChassisParams& p = {})
        : p_(p), model_(p) {
        reset();
    }

    void reset() {
        model_.reset();
        x_.fill(0.0);
        for (int i = 0; i < kDim; ++i) {
            for (int j = 0; j < kDim; ++j) P_[i][j] = 0.0;
        }
        P_[0][0] = 0.04;   // v_x
        P_[1][1] = 0.09;   // w_z
        P_[2][2] = 0.25;   // a_x
        P_[3][3] = 0.02;   // d_v
        P_[4][4] = 0.04;   // d_w
        P_[5][5] = 0.0025; // b_gz

        u_hist_.clear();
        delay_win_v_.clear();
        delay_win_w_.clear();
        last_odom_t_ = -1.0;
        last_gyro_t_ = -1.0;
        last_delay_id_t_ = -1.0;
        odom_updates_ = 0;
        gyro_updates_ = 0;

        // 1D RLS 协方差（各增益独立，互不干扰）
        p_rls_vf_ = 0.25;
        p_rls_vr_ = 0.25;
        p_rls_ws_ = 0.50;
        p_rls_wm_ = 0.80;
        was_stopped_v_ = true;
    }

    const OnlineChassisModel& model() const { return model_; }
    OnlineChassisModel& mutableModel() { return model_; }

    // 50~100Hz 预测步：记录当前发往 MCU 的原始 u，并按延迟队列推进 6D 状态与协方差
    void predict(double t_now, double dt, double u_vx_sent, double u_wz_sent) {
        if (!(dt > 0.0) || dt > 0.25) return;

        // 1. 记录指令环形队列（保留最近 2.0 秒）
        if (u_hist_.empty() || t_now >= u_hist_.back().t) {
            u_hist_.push_back({t_now, u_vx_sent, u_wz_sent});
            while (u_hist_.size() > 250 && (t_now - u_hist_.front().t) > 2.5) {
                u_hist_.pop_front();
            }
        }

        // 2. 按当前在线延迟回查对齐后的控制输入 u(t - t_d)
        const auto uv = lookupU(t_now - model_.t_d_v());
        const auto uw = lookupU(t_now - model_.t_d_w());
        const double v_ss = model_.predictSteadyV(uv.u_vx, uv.u_wz);
        const double w_ss = model_.predictSteadyW(uw.u_vx, uw.u_wz);

        const double tau_v = std::max(0.04, model_.tau_v());
        const double tau_w = std::max(0.04, model_.tau_w());
        const double av = std::clamp(dt / tau_v, 0.0, 0.85);
        const double aw = std::clamp(dt / tau_w, 0.0, 0.85);

        // 扰动带温和漏积分（tau_d ≈ 8s），静止无激励时平滑回零不漂移
        const double leak_d = std::exp(-dt / 8.0);
        const bool cmd_zero_v = std::abs(uv.u_vx) < 0.01 && std::abs(u_vx_sent) < 0.01;
        const bool cmd_zero_w = std::abs(uw.u_wz) < 0.01 && std::abs(u_wz_sent) < 0.01;
        const double leak_dv = cmd_zero_v ? std::exp(-dt / 1.0) : leak_d;
        const double leak_dw = cmd_zero_w ? std::exp(-dt / 1.0) : leak_d;

        const double v_prev = x_[0];
        const double w_prev = x_[1];
        const double d_v    = x_[3];
        const double d_w    = x_[4];

        // 离散状态转移：v_{k+1} = (1 - av)*v_k + av*(v_ss + d_v)
        const double v_next = (1.0 - av) * v_prev + av * (v_ss + d_v);
        const double w_next = (1.0 - aw) * w_prev + aw * (w_ss + d_w);
        const double a_next = (v_next - v_prev) / dt;

        x_[0] = v_next;
        x_[1] = w_next;
        x_[2] = 0.7 * a_next + 0.3 * x_[2];
        x_[3] = std::clamp(d_v * leak_dv, -0.25, 0.25);
        x_[4] = std::clamp(d_w * leak_dw, -0.60, 0.60);
        // x_[5] = b_gz 保持随机游走

        // 构造精确 6x6 状态转移雅可比 F
        Mat6 F = eye6();
        F[0][0] = 1.0 - av;
        F[0][3] = av;
        F[1][1] = 1.0 - aw;
        F[1][4] = aw;
        F[2][0] = -0.7 * av / dt;
        F[2][2] = 0.3;
        F[2][3] = 0.7 * av / dt;
        F[3][3] = leak_dv;
        F[4][4] = leak_dw;

        // P = F * P * F^T + Q * dt
        Mat6 FP{};
        for (int i = 0; i < kDim; ++i) {
            for (int j = 0; j < kDim; ++j) {
                double s = 0.0;
                for (int k = 0; k < kDim; ++k) s += F[i][k] * P_[k][j];
                FP[i][j] = s;
            }
        }
        Mat6 Pnew{};
        for (int i = 0; i < kDim; ++i) {
            for (int j = 0; j < kDim; ++j) {
                double s = 0.0;
                for (int k = 0; k < kDim; ++k) s += FP[i][k] * F[j][k];
                Pnew[i][j] = s;
            }
        }
        Pnew[0][0] += p_.q_v   * dt;
        Pnew[1][1] += p_.q_w   * dt;
        Pnew[2][2] += p_.q_ax  * dt;
        Pnew[3][3] += p_.q_dv  * dt;
        Pnew[4][4] += p_.q_dw  * dt;
        Pnew[5][5] += p_.q_bgz * dt;
        P_ = symmetrize(Pnew);

        // 3. 静止 ZUPT：双轴零指令且估计静止，抑制微漂并稳住 b_gz
        if (cmd_zero_v && std::abs(x_[0]) < 0.03) {
            scalarUpdate({1.0, 0.0, 0.0, 0.0, 0.0, 0.0}, 0.0, p_.r_zupt_v, 9.0);
        }
    }

    // 100Hz 陀螺仪观测更新：z = w_z + b_gz
    void updateGyro(double t_now, double wz_meas) {
        if (!std::isfinite(wz_meas)) return;
        last_gyro_t_ = t_now;
        ++gyro_updates_;
        scalarUpdate({0.0, 1.0, 0.0, 0.0, 0.0, 1.0}, wz_meas, p_.r_gyro_w, 16.0);

        // 记录窗口样本供延迟辨识（约 20Hz 下采样存储）
        if (delay_win_w_.empty() || (t_now - delay_win_w_.back().t) >= 0.045) {
            const auto u_now = u_hist_.empty() ? URecord{t_now, 0.0, 0.0} : u_hist_.back();
            delay_win_w_.push_back({t_now, u_now.u_wz, wz_meas});
            while (delay_win_w_.size() > 80 && (t_now - delay_win_w_.front().t) > 3.5) {
                delay_win_w_.pop_front();
            }
        }
    }

    // 可选 100Hz 纵向加速度计观测更新（已扣重力与离心加速度）
    void updateAccelX(double ax_meas) {
        if (!std::isfinite(ax_meas)) return;
        scalarUpdate({0.0, 0.0, 1.0, 0.0, 0.0, 0.0}, ax_meas, p_.r_acc_x, 12.0);
    }

    // 10Hz 里程计更新（已扣除旋转中心杆臂的 base_link 速度）+ 触发慢层门控参数辨识
    void updateOdom(double t_now, double vx_base, double wz_base, double var_v = -1.0) {
        if (!std::isfinite(vx_base) || !std::isfinite(wz_base)) return;
        const double rv = (var_v > 1e-5 && var_v < 0.25) ? std::max(var_v, p_.r_odom_v) : p_.r_odom_v;
        scalarUpdate({1.0, 0.0, 0.0, 0.0, 0.0, 0.0}, vx_base, rv, 16.0);
        scalarUpdate({0.0, 1.0, 0.0, 0.0, 0.0, 0.0}, wz_base, p_.r_odom_w, 16.0);
        last_odom_t_ = t_now;
        ++odom_updates_;

        // 记录线速度延迟辨识窗口
        const auto u_now = u_hist_.empty() ? URecord{t_now, 0.0, 0.0} : u_hist_.back();
        if (delay_win_v_.empty() || (t_now - delay_win_v_.back().t) >= 0.045) {
            delay_win_v_.push_back({t_now, u_now.u_vx, vx_base});
            while (delay_win_v_.size() > 80 && (t_now - delay_win_v_.front().t) > 3.5) {
                delay_win_v_.pop_front();
            }
        }

        // 触发慢层门控辨识（仅当协方差健康且存在历史指令）
        if (p_.enable_slow_param_id && !u_hist_.empty() && rv < 0.04) {
            runSlowParamId(t_now, vx_base, wz_base);
        }
    }

    ChassisStateSnapshot snapshot(double t_now, double u_max_ref = -1.0) const {
        ChassisStateSnapshot s;
        s.v_hat = x_[0];
        s.w_hat = x_[1];
        s.a_hat = x_[2];
        s.d_v   = std::clamp(x_[3], -0.20, 0.20);
        s.d_w   = std::clamp(x_[4], -0.50, 0.50);
        s.t_d_v = model_.t_d_v();
        s.t_d_w = model_.t_d_w();
        s.tau_v = model_.tau_v();
        s.tau_w = model_.tau_w();
        const double u_ref = (u_max_ref > 0.0) ? u_max_ref : p_.nominal_u_max;
        model_.effectiveCapabilities(u_ref, s.v_max_eff, s.w_max_eff, s.a_max_eff);
        s.k_v_fwd    = model_.k_v_fwd();
        s.k_w_moving = model_.k_w_moving();
        s.u_dz_v     = model_.u_dz_v();

        const bool odom_fresh = (odom_updates_ >= 3) && (last_odom_t_ > 0.0) && ((t_now - last_odom_t_) < 1.0);
        const bool gyro_fresh = (gyro_updates_ >= 5) && (last_gyro_t_ > 0.0) && ((t_now - last_gyro_t_) < 0.5);
        s.health = (odom_fresh || gyro_fresh) ? 1.0 : 0.0;
        return s;
    }

    const std::array<double, kDim>& state() const { return x_; }
    double diagCov(int i) const { return P_[i][i]; }

private:
    using Vec6 = std::array<double, kDim>;
    using Mat6 = std::array<Vec6, kDim>;

    struct URecord {
        double t{0.0};
        double u_vx{0.0};
        double u_wz{0.0};
    };
    struct DelaySample {
        double t{0.0};
        double u{0.0};
        double y{0.0};
    };

    static Mat6 eye6() {
        Mat6 I{};
        for (int i = 0; i < kDim; ++i) I[i][i] = 1.0;
        return I;
    }

    static Mat6 symmetrize(const Mat6& A) {
        Mat6 B{};
        for (int i = 0; i < kDim; ++i) {
            for (int j = 0; j < kDim; ++j) {
                B[i][j] = 0.5 * (A[i][j] + A[j][i]);
            }
            if (B[i][i] < 1e-9) B[i][i] = 1e-9;
        }
        return B;
    }

    // 标量线性卡尔曼更新（Joseph 形式保正定 + 马氏距离野值门控）
    void scalarUpdate(const Vec6& H, double z, double R, double maha_gate_sq) {
        double z_pred = 0.0;
        for (int i = 0; i < kDim; ++i) z_pred += H[i] * x_[i];
        const double innov = z - z_pred;

        Vec6 PH{};
        double S = R;
        for (int i = 0; i < kDim; ++i) {
            double s = 0.0;
            for (int j = 0; j < kDim; ++j) s += P_[i][j] * H[j];
            PH[i] = s;
            S += H[i] * s;
        }
        if (!(S > 1e-12)) return;

        // 野值门控：仅在已初始化后剔除极端毛刺（放宽门槛保证真实急变能跟上）
        if (odom_updates_ > 10 && (innov * innov / S) > maha_gate_sq) {
            // 不直接丢弃，放大观测方差 8 倍柔和吸收
            S += 7.0 * R;
        }

        Vec6 K{};
        for (int i = 0; i < kDim; ++i) {
            K[i] = PH[i] / S;
            x_[i] += K[i] * innov;
        }
        x_[3] = std::clamp(x_[3], -0.25, 0.25);
        x_[4] = std::clamp(x_[4], -0.60, 0.60);
        x_[5] = std::clamp(x_[5], -0.15, 0.15);

        // Joseph 稳定更新：P = (I - K H) P (I - K H)^T + K R K^T
        Mat6 IKH = eye6();
        for (int i = 0; i < kDim; ++i)
            for (int j = 0; j < kDim; ++j)
                IKH[i][j] -= K[i] * H[j];

        Mat6 tmp{};
        for (int i = 0; i < kDim; ++i)
            for (int j = 0; j < kDim; ++j) {
                double s = 0.0;
                for (int k = 0; k < kDim; ++k) s += IKH[i][k] * P_[k][j];
                tmp[i][j] = s;
            }

        Mat6 Pnew{};
        for (int i = 0; i < kDim; ++i)
            for (int j = 0; j < kDim; ++j) {
                double s = 0.0;
                for (int k = 0; k < kDim; ++k) s += tmp[i][k] * IKH[j][k];
                Pnew[i][j] = s + K[i] * R * K[j];
            }
        P_ = symmetrize(Pnew);
    }

    URecord lookupU(double t_query) const {
        if (u_hist_.empty()) return {};
        if (t_query <= u_hist_.front().t) return u_hist_.front();
        if (t_query >= u_hist_.back().t)  return u_hist_.back();
        auto it = std::lower_bound(u_hist_.begin(), u_hist_.end(), t_query,
            [](const URecord& r, double t) { return r.t < t; });
        if (it == u_hist_.begin()) return *it;
        const auto& b = *it;
        const auto& a = *(it - 1);
        const double span = std::max(1e-6, b.t - a.t);
        const double f = std::clamp((t_query - a.t) / span, 0.0, 1.0);
        return {t_query, a.u_vx + f * (b.u_vx - a.u_vx), a.u_wz + f * (b.u_wz - a.u_wz)};
    }

    // 标量遗忘因子 RLS 更新：y ≈ k * phi
    void rlsUpdate1D(double& k_param, double& p_cov, double phi, double y_meas) const {
        if (std::abs(phi) < 0.05) return;
        const double lam = p_.rls_forgetting;
        const double denom = lam + p_cov * phi * phi;
        const double gain = (p_cov * phi) / denom;
        const double err = y_meas - k_param * phi;
        k_param += gain * err;
        p_cov = std::clamp((p_cov - gain * phi * p_cov) / lam, 1e-4, 2.0);
    }

    // 慢层门控参数辨识（各参数在各自可观窗口独立更新，杜绝共线打架）
    void runSlowParamId(double t_now, double vx_base, double wz_base) {
        const auto uv_now  = lookupU(t_now - model_.t_d_v());
        const auto uv_prev = lookupU(t_now - model_.t_d_v() - 0.30);
        const auto uw_now  = lookupU(t_now - model_.t_d_w());
        const auto uw_prev = lookupU(t_now - model_.t_d_w() - 0.25);

        // 门控 1：线速度增益 k_v（稳态直行 + 远离死区 + 非卡死失速）
        const bool steady_v = std::abs(uv_now.u_vx - uv_prev.u_vx) < 0.04
                           && std::abs(uv_now.u_wz) < 0.08
                           && std::abs(uv_prev.u_wz) < 0.08;
        const double au_v = std::abs(uv_now.u_vx);
        if (steady_v && au_v > model_.u_dz_v() + 0.10) {
            const double v_expected = std::abs(model_.predictSteadyV(uv_now.u_vx, 0.0));
            const double av_meas = std::abs(vx_base);
            const bool same_dir = (uv_now.u_vx * vx_base) > 0.0;
            // 失速保护：若实际速度不足预期 30%（撞墙/急停/遥控接管），严禁污染增益
            if (same_dir && av_meas > 0.30 * v_expected && av_meas > 0.05) {
                const double phi = au_v - model_.u_dz_v();
                if (uv_now.u_vx > 0.0) {
                    double k = model_.k_v_fwd();
                    rlsUpdate1D(k, p_rls_vf_, phi, av_meas);
                    model_.setKv(true, k);
                } else {
                    double k = model_.k_v_rev();
                    rlsUpdate1D(k, p_rls_vr_, phi, av_meas);
                    model_.setKv(false, k);
                }
                model_.updateResidualV(uv_now.u_vx, uv_now.u_wz, av_meas);
            }
        }

        // 门控 2：起步死区事件微调（仅在刚从静止跨过死区起动瞬间触发）
        if (std::abs(vx_base) < 0.025 && au_v < 0.05) {
            was_stopped_v_ = true;
        } else if (was_stopped_v_ && au_v > 0.07 && au_v < 0.28 && std::abs(uv_now.u_wz) < 0.08) {
            if (std::abs(vx_base) > 0.045) {
                // 在当前 au_v 已经起动，说明真实死区 <= au_v - 0.02
                const double target_dz = std::max(p_.u_dz_v_min, au_v - 0.025);
                model_.setUdzV(0.92 * model_.u_dz_v() + 0.08 * target_dz);
                was_stopped_v_ = false;
            } else if (std::abs(vx_base) < 0.015 && std::abs(uv_now.u_vx - uv_prev.u_vx) < 0.03) {
                // 稳给 au_v 仍完全不动，说明死区略高于 au_v
                const double target_dz = std::min(p_.u_dz_v_max, au_v + 0.01);
                model_.setUdzV(0.95 * model_.u_dz_v() + 0.05 * target_dz);
            }
        }

        // 门控 3：角速度增益 k_w_static / k_w_moving（按原地 vs 行进彻底分桶，绝不混淆！）
        const bool steady_w = std::abs(uw_now.u_wz - uw_prev.u_wz) < 0.035;
        const double aw_u = std::abs(uw_now.u_wz);
        const double av_u = std::abs(uw_now.u_vx);
        const double aw_meas = std::abs(x_[1]);  // 优先用已融合 100Hz 陀螺的干净 w_hat
        const bool same_w = (uw_now.u_wz * x_[1]) > 0.0;
        if (steady_w && same_w && aw_meas > 0.12) {
            if (av_u < 0.05 && aw_u > model_.u_dz_w_static() + 0.06) {
                const double phi = aw_u - model_.u_dz_w_static();
                double k = model_.k_w_static();
                rlsUpdate1D(k, p_rls_ws_, phi, aw_meas);
                model_.setKwStatic(k);
                model_.updateResidualW(uw_now.u_vx, uw_now.u_wz, aw_meas);
            } else if (av_u >= p_.u_moving_full && aw_u > model_.u_dz_w_moving() + 0.04) {
                const double phi = aw_u - model_.u_dz_w_moving();
                double k = model_.k_w_moving();
                rlsUpdate1D(k, p_rls_wm_, phi, aw_meas);
                model_.setKwMoving(k);
                model_.updateResidualW(uw_now.u_vx, uw_now.u_wz, aw_meas);
            }
        }

        // 门控 4：窗口互相关辨识纯延迟 t_d 与一阶惯量 tau（每 1.5s 仅在存在显著加减速激励时运行）
        if (p_.enable_delay_id && (last_delay_id_t_ < 0.0 || (t_now - last_delay_id_t_) >= 1.5)) {
            last_delay_id_t_ = t_now;
            double td_est = 0.0, tau_est = 0.0;
            if (identifyDelayAndTau(delay_win_v_, td_est, tau_est)) {
                model_.setDelayV(0.85 * model_.t_d_v() + 0.15 * td_est);
                model_.setTauV(0.85 * model_.tau_v() + 0.15 * tau_est);
            }
            if (identifyDelayAndTau(delay_win_w_, td_est, tau_est)) {
                model_.setDelayW(0.85 * model_.t_d_w() + 0.15 * td_est);
                model_.setTauW(0.85 * model_.tau_w() + 0.15 * tau_est);
            }
        }
        (void)wz_base;
    }

    // 滑动窗口互相关辨识纯延迟 t_d + 一阶上升惯量估测（仅在足够激励且相关性 > 0.80 时生效）
    bool identifyDelayAndTau(const std::deque<DelaySample>& win,
                             double& td_out, double& tau_out) const {
        const int n = static_cast<int>(win.size());
        if (n < 28) return false;

        double mu_u = 0.0, mu_y = 0.0;
        for (const auto& s : win) { mu_u += s.u; mu_y += s.y; }
        mu_u /= n; mu_y /= n;

        double var_u = 0.0, var_y = 0.0;
        for (const auto& s : win) {
            var_u += (s.u - mu_u) * (s.u - mu_u);
            var_y += (s.y - mu_y) * (s.y - mu_y);
        }
        // 持续激励门控：指令与输出都必须有显著变化（匀速段直接跳过！）
        if (std::sqrt(var_u / n) < 0.06 || std::sqrt(var_y / n) < 0.05) return false;

        const double dt_avg = (win.back().t - win.front().t) / std::max(1, n - 1);
        if (dt_avg < 0.015 || dt_avg > 0.15) return false;

        const int k_min = std::max(1, static_cast<int>(std::round(p_.t_d_min / dt_avg)));
        const int k_max = std::min(n / 3, static_cast<int>(std::round(p_.t_d_max / dt_avg)));
        double best_r = -1.0;
        int best_k = k_min;
        for (int k = k_min; k <= k_max; ++k) {
            double num = 0.0, du2 = 0.0, dy2 = 0.0;
            for (int i = 0; i + k < n; ++i) {
                const double du = win[i].u - mu_u;
                const double dy = win[i + k].y - mu_y;
                num += du * dy;
                du2 += du * du;
                dy2 += dy * dy;
            }
            const double den = std::sqrt(du2 * dy2);
            const double r = (den > 1e-9) ? (num / den) : 0.0;
            if (r > best_r) { best_r = r; best_k = k; }
        }
        if (best_r < 0.80) return false;

        td_out = best_k * dt_avg;
        // 粗估一阶时间常数：互相关峰值滞后 ≈ t_d + 0.5*tau，拆出保守惯量项
        tau_out = std::clamp(0.45 * td_out, p_.tau_min, p_.tau_max);
        return true;
    }

    AdaptiveChassisParams p_;
    OnlineChassisModel model_;
    Vec6 x_{};
    Mat6 P_{};

    std::deque<URecord> u_hist_;
    std::deque<DelaySample> delay_win_v_;
    std::deque<DelaySample> delay_win_w_;

    double last_odom_t_{-1.0};
    double last_gyro_t_{-1.0};
    double last_delay_id_t_{-1.0};
    int odom_updates_{0};
    int gyro_updates_{0};

    double p_rls_vf_{0.25}, p_rls_vr_{0.25}, p_rls_ws_{0.50}, p_rls_wm_{0.80};
    bool was_stopped_v_{true};
};

}  // namespace robot_bridge
