#!/usr/bin/env python3
"""离线分析 imu_dump.py 录的 CSV：标定（零偏、调水平）→ 去噪 → 姿态积分 → 惯性里程计，输出前后对比。

  python3 imu_analyze.py imu_run1.csv                   # 自动切静止段：第一段标零偏，静止段当评估真值

处理链（每步都是因果的，可以搬到 bridge 里在线跑）：
  1. 去尖峰：单点跳变（陀螺偶尔一帧 ±7.8°/s）
  2. 减零偏：第一段静止的陀螺均值；调水平：所有静止段的平均重力方向（实测是安装倾角，和朝向无关）
  3. 低通：2 阶 Butterworth（biquad）。实测噪声 70% 以上在 10~50Hz，车体运动在几 Hz 以内
  4. 姿态：四元数积分陀螺；初始姿态由标定段重力方向给（调水平）；
     可选 Mahony 修正：|acc|≈g 时用加速度计把 roll/pitch 往回拉，yaw 不修
  5. 里程计：acc 转到世界系减重力 → 积分速度 → 积分位置；可选 ZUPT（静止时速度清零）
"""
import argparse
import math
import sys

import numpy as np

FS = 1000.0
D2R = math.pi / 180.0


def load(path):
    d = np.genfromtxt(path, delimiter=",", names=True)
    gyr = np.c_[d["gx"], d["gy"], d["gz"]]          # °/s，机体系
    acc = np.c_[d["ax"], d["ay"], d["az"]]          # m/s²，含重力
    return d, gyr, acc


def deglitch(x, th):
    """单点尖峰：x[i] 和前后两点都差 > th、前后两点彼此接近，换成前后均值（只延迟 1 帧）。
    实测陀螺静止时偶尔有一帧跳 ±7.8°/s（250 LSB）然后马上回来"""
    y = x.copy()
    d1, d2 = x[1:-1] - x[:-2], x[1:-1] - x[2:]
    bad = (np.abs(d1) > th) & (np.abs(d2) > th) & (np.sign(d1) == np.sign(d2)) & \
          (np.abs(x[:-2] - x[2:]) < 0.3 * th)
    i = np.flatnonzero(bad) + 1
    y[i] = 0.5 * (x[i - 1] + x[i + 1])
    return y, len(i)


def butter2(fc, fs=FS):
    """2 阶 Butterworth 低通系数（双线性变换）"""
    k = math.tan(math.pi * fc / fs)
    n = 1.0 / (1.0 + math.sqrt(2) * k + k * k)
    b = np.array([k * k, 2 * k * k, k * k]) * n
    a = np.array([1.0, 2 * (k * k - 1) * n, (1 - math.sqrt(2) * k + k * k) * n])
    return b, a


def biquad(x, b, a):
    y = np.empty_like(x)
    x1 = x2 = x[0]
    y1 = y2 = x[0]                                   # 用首值初始化，避免开头的阶跃
    for i, v in enumerate(x):
        o = b[0] * v + b[1] * x1 + b[2] * x2 - a[1] * y1 - a[2] * y2
        x2, x1, y2, y1 = x1, v, y1, o
        y[i] = o
    return y


def level_quat(g):
    """把机体系重力方向 g 转到世界系 +z 的四元数 (w,x,y,z)"""
    u = g / np.linalg.norm(g)
    v = np.cross(u, [0, 0, 1.0])
    s, c = np.linalg.norm(v), u[2]
    if s < 1e-9:
        return np.array([1.0, 0, 0, 0])
    ang = math.atan2(s, c)
    ax = v / s
    return np.r_[math.cos(ang / 2), ax * math.sin(ang / 2)]


def qmul(p, q):
    w1, x1, y1, z1 = p
    w2, x2, y2, z2 = q
    return np.array([w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
                     w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2])


def qrot(q, v):
    w, x, y, z = q
    return np.array([
        (1 - 2 * (y * y + z * z)) * v[0] + 2 * (x * y - w * z) * v[1] + 2 * (x * z + w * y) * v[2],
        2 * (x * y + w * z) * v[0] + (1 - 2 * (x * x + z * z)) * v[1] + 2 * (y * z - w * x) * v[2],
        2 * (x * z - w * y) * v[0] + 2 * (y * z + w * x) * v[1] + (1 - 2 * (x * x + y * y)) * v[2]])


def integrate(gyr, acc, q0, g, kp=0.0, zupt=False, dt=1.0 / FS):
    """返回 (欧拉角 °[N,3] roll/pitch/yaw, 位置 m[N,3], 机体系重力方向 [N,3])。gyr °/s、acc m/s²，机体系
    kp>0：Mahony 比例修正 roll/pitch。zupt：|ω|<0.5°/s 且 ||a|-g|<0.05 连续 50ms 视为静止"""
    n = len(gyr)
    q = q0.copy()
    v = np.zeros(3)
    p = np.zeros(3)
    eul = np.empty((n, 3))
    pos = np.empty((n, 3))
    gbs = np.empty((n, 3))
    still = 0
    for i in range(n):
        w = gyr[i] * D2R
        a = acc[i]
        na = np.linalg.norm(a)
        if kp > 0 and abs(na - g) < 0.3:              # 加速度计只在没明显运动加速度时可信
            g_body = qrot(q * [1, -1, -1, -1], [0, 0, 1.0])   # 世界 z 在机体系的方向
            w = w + kp * np.cross(a / na, g_body)
        dq = np.r_[1.0, 0.5 * w * dt]
        q = qmul(q, dq)
        q /= np.linalg.norm(q)
        aw = qrot(q, a) - [0, 0, g]
        still = still + 1 if (np.linalg.norm(gyr[i]) < 0.5 and abs(na - g) < 0.05) else 0
        if zupt and still >= 50:
            v[:] = 0
        else:
            v += aw * dt
        p += v * dt
        w0, x, y, z = q
        eul[i] = [math.atan2(2 * (w0 * x + y * z), 1 - 2 * (x * x + y * y)),
                  math.asin(max(-1.0, min(1.0, 2 * (w0 * y - z * x)))),
                  math.atan2(2 * (w0 * z + x * y), 1 - 2 * (y * y + z * z))]
        pos[i] = p
        gbs[i] = qrot(q * [1, -1, -1, -1], [0, 0, 1.0])
    return np.degrees(eul), pos, gbs


def static_segments(gz, acc, min_len=8.0, margin=1.0):
    """静止段：1s 窗口内 |gz - 中位数| 最大 < 1.5°/s 且 |a| 波动 < 0.05。两头各去 margin 秒"""
    from numpy.lib.stride_tricks import sliding_window_view as sw
    n = int(FS)
    gz0 = gz - np.median(gz)
    an = np.linalg.norm(acc, axis=1)
    calm = np.abs(gz0) < 1.5
    calm &= np.abs(an - np.median(an)) < 0.15
    ok = np.r_[np.zeros(n - 1, bool), sw(calm, n).all(1)]          # 过去 1s 全平静
    e = np.flatnonzero(np.diff(np.r_[0, ok.astype(int), 0]))
    m = int(margin * FS)
    return [(a + m, b - m) for a, b in zip(e[::2], e[1::2]) if b - a > min_len * FS + 2 * m]


def tilt_xy(g):
    return (math.degrees(math.atan2(g[1], g[2])), math.degrees(math.atan2(-g[0], math.hypot(g[1], g[2]))))


def bands(x, edges=(0, 1, 10, 50, 500)):
    x = x - x.mean()
    n = min(4096, len(x) // 2)
    win = np.hanning(n)
    segs = [x[i:i + n] * win for i in range(0, len(x) - n, n // 2)]
    P = np.mean([np.abs(np.fft.rfft(s)) ** 2 for s in segs], 0)
    f = np.fft.rfftfreq(n, 1 / FS)
    return [P[(f >= a) & (f < b)].sum() / P.sum() * 100 for a, b in zip(edges[:-1], edges[1:])]


def wrap(a):
    return (a + 180) % 360 - 180


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv")
    ap.add_argument("--fc", type=float, default=10.0, help="低通截止 Hz")
    ap.add_argument("--kp", type=float, default=1.0, help="Mahony 修正增益 1/s")
    args = ap.parse_args()

    d, gyr_raw, acc_raw = load(args.csv)
    t = d["host_t"] - d["host_t"][0]
    segs = static_segments(gyr_raw[:, 2], acc_raw)
    if not segs:
        print("没找到 ≥8s 的静止段，没法标定")
        return 1
    st = np.zeros(len(t), bool)
    for a, b in segs:
        st[a:b] = True
    print(f"共 {t[-1]:.0f}s，静止段 {len(segs)} 个共 {st.sum() / FS:.0f}s，其余当运动")

    # 1. 去尖峰
    gyr_d = np.empty_like(gyr_raw)
    spikes = []
    for j in range(3):
        gyr_d[:, j], ns = deglitch(gyr_raw[:, j], 3.0)
        spikes.append(ns)

    # 2. 标定：零偏用第一段静止；重力方向用所有静止段
    a0, b0 = segs[0]
    bias = gyr_d[a0:b0].mean(0)
    g_vec = acc_raw[st].mean(0)
    g = float(np.linalg.norm(g_vec))
    q_lvl = level_quat(g_vec)
    tx, ty = tilt_xy(g_vec)
    print(f"零偏（第 1 段静止 {t[a0]:.0f}-{t[b0]:.0f}s）({bias[0]:+.3f},{bias[1]:+.3f},{bias[2]:+.3f})°/s；"
          f"|g|={g:.4f}；倾角 绕x {tx:+.2f}° 绕y {ty:+.2f}°")

    # 3. 低通
    b, a = butter2(args.fc)
    gyr_f = np.c_[[biquad(gyr_d[:, j] - bias[j], b, a) for j in range(3)]].T
    acc_f = np.c_[[biquad(acc_raw[:, j], b, a) for j in range(3)]].T

    # 每段静止：真实倾角（加速度计均值）vs 固件 pitch/roll；固件 Yaw 静止时还在不在走
    print(f"\n== 各静止段：倾角（加速度计）与固件姿态 ==")
    print(f"{'时间 s':>11s} {'固件Yaw°':>9s} | {'倾角x°':>7s} {'倾角y°':>7s} | {'固件pitch':>9s} {'固件roll':>8s} | "
          f"{'固件Yaw 走了°':>12s} {'∫陀螺°':>7s}")
    for a_, b_ in segs:
        gx_, gy_ = tilt_xy(acc_raw[a_:b_].mean(0))
        print(f"{t[a_]:5.0f}-{t[b_ - 1]:5.0f} {d['yaw'][a_:b_].mean():+9.1f} | {gx_:+7.2f} {gy_:+7.2f} | "
              f"{d['pitch'][a_:b_].mean():+9.2f} {d['roll'][a_:b_].mean():+8.2f} | "
              f"{d['yaw'][b_ - 1] - d['yaw'][a_]:+12.2f} {-(gyr_f[a_:b_, 2]).sum() / FS:+7.2f}")

    # 去噪前后：噪声只在静止段比（运动段没有真值）；运动段看低通有没有把转角吃掉
    names = ["gx °/s", "gy °/s", "gz °/s", "ax m/s²", "ay m/s²", "az m/s²"]
    print(f"\n== 去噪前后（静止段；单点尖峰 gx/gy/gz = {spikes}，低通 {args.fc:g}Hz）==")
    print(f"{'通道':8s} {'前 std':>8s} {'前 峰峰':>8s} | {'后 std':>8s} {'后 峰峰':>8s} | {'std 降':>6s} | "
          f"前 能量 0-1/1-10/10-50/50+ Hz")
    for j, nm in enumerate(names):
        raw = (gyr_raw if j < 3 else acc_raw)[:, j % 3]
        flt = (gyr_f + bias if j < 3 else acc_f)[:, j % 3]
        x0 = np.concatenate([raw[a_:b_] - raw[a_:b_].mean() for a_, b_ in segs])
        x1 = np.concatenate([flt[a_:b_] - flt[a_:b_].mean() for a_, b_ in segs])
        bd = "/".join(f"{v:.0f}" for v in bands(raw[segs[0][0]:segs[0][1]]))
        print(f"{nm:8s} {x0.std():8.4f} {np.ptp(x0):8.4f} | {x1.std():8.4f} {np.ptp(x1):8.4f} | "
              f"{x0.std() / max(x1.std(), 1e-12):5.1f}x | {bd}%")
    mv = ~st
    if mv.any():
        print(f"运动段 gz：原始 峰值 {np.abs(gyr_raw[mv, 2]).max():.1f}°/s，去噪后 {np.abs(gyr_f[mv, 2]).max():.1f}°/s；"
              f"运动段积分转角 原始 {-(gyr_raw[mv, 2] - bias[2]).sum() / FS:+.2f}° 去噪后 {-gyr_f[mv, 2].sum() / FS:+.2f}°")

    # 4/5. 惯性积分，逐级加处理；静止段的真值：倾角 = 加速度计、速度 = 0
    ident = np.array([1.0, 0, 0, 0])
    runs = [
        ("原始（当水平、g=9.81）", gyr_raw, acc_raw, ident, 9.81, 0.0, False),
        ("+调水平", gyr_raw, acc_raw, q_lvl, g, 0.0, False),
        ("+减零偏", gyr_raw - bias, acc_raw, q_lvl, g, 0.0, False),
        ("+去尖峰+低通", gyr_f, acc_f, q_lvl, g, 0.0, False),
        ("+Mahony 倾角修正", gyr_f, acc_f, q_lvl, g, args.kp, False),
        ("+ZUPT", gyr_f, acc_f, q_lvl, g, args.kp, True),
    ]
    print(f"\n== 惯性积分（每段静止的末尾比：倾角误差 = 算出的重力方向 vs 加速度计；位置 = 水平漂移）==")
    print(f"{'方案':18s} {'倾角误差 最大°':>13s} | {'Yaw 首末°':>9s} | 位置 m @ " +
          " ".join(f"{t[b_ - 1]:.0f}s" for _, b_ in segs))
    res = {}
    for name, gy, ac, q0, gg, kp, zu in runs:
        eul, pos, gbs = integrate(gy, ac, q0, gg, kp=kp, zupt=zu)
        res[name] = (eul, pos)
        errs = []
        for a_, b_ in segs:
            gb = gbs[b_ - 1]
            gt = acc_raw[a_:b_].mean(0)
            errs.append(math.degrees(math.acos(min(1.0, float(gb @ (gt / np.linalg.norm(gt)))))))
        print(f"{name:18s} {max(errs):13.2f} | {wrap(eul[-1, 2] - eul[0, 2]):+9.2f} | " +
              " ".join(f"{np.hypot(*pos[b_ - 1, :2]):.3g}" for _, b_ in segs))
    print(f"{'固件 Yaw（对照）':18s} {'':13s} | {d['yaw'][-1] - d['yaw'][0]:+9.2f} |  （积分 yaw 是 ROS 逆时针为正，固件顺时针为正）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
