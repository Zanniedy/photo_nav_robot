#!/usr/bin/env python3
"""几路 odom 的 xy 是否对齐（冒烟测试）

同时录 /lio_ekf_odom（参考）、/lio_odom、/fg_odom、/imu_odom、/fusion_odom，Ctrl+C（或 --duration 到时）后：
  - 每一路按参考的时间插值，起点都挪到 0
  - 拟合 2D 相似变换 参考 ≈ s·R(θ)·源 + t，正常和镜像（某个轴反了）各拟合一次，取残差小的
  - 打印：θ（源系相对参考系转了多少）、是否镜像、尺度 s、残差 RMS / 最大、路程，以及 yaw 变化的对比
对齐良好：θ≈0、不镜像、s≈1、残差几厘米。θ 是常数偏差说明只是起始朝向不同，镜像或 s 偏很多才是真问题

用法（机器人上，base 在跑；录的时候遥控走一段，最好有直线 + 转弯，路程 ≥2m）：
  python3 odom_align.py --duration 60 --csv /tmp/odom_align.csv
  python3 odom_align.py --load /tmp/odom_align.csv      # 离线重算
注意：
  - VIO 模组不在车体中心时，原地转会让它走一个小圈，xy 残差里会带这一项（杆臂）
  - imu_odom 位置是加速度二次积分，几十秒就漂几米，只看前十几秒有没有方向对得上
"""
import argparse
import csv
import math
import sys
import time

import numpy as np

REF = '/lio_ekf_odom'
TOPICS = [REF, '/lio_odom', '/fg_odom', '/imu_odom', '/fusion_odom']


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def record(duration):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry

    rclpy.init()
    node = Node('odom_align')
    data = {t: [] for t in TOPICS}

    def make_cb(topic):
        def cb(m):
            p = m.pose.pose.position
            data[topic].append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                                time.time(), p.x, p.y, yaw_of(m.pose.pose.orientation)))
        return cb

    for t in TOPICS:
        node.create_subscription(Odometry, t, make_cb(t), qos_profile_sensor_data)
    t0 = time.time()
    last = t0
    print(f'录 {", ".join(TOPICS)}，Ctrl+C 结束', file=sys.stderr)
    try:
        while rclpy.ok() and (duration <= 0 or time.time() - t0 < duration):
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.time() - last >= 2:
                last = time.time()
                parts = []
                for t in TOPICS:
                    d = data[t]
                    if d:
                        dx, dy = d[-1][2] - d[0][2], d[-1][3] - d[0][3]
                        parts.append(f'{t} n={len(d)} Δ=({dx:+.2f},{dy:+.2f})')
                    else:
                        parts.append(f'{t} 无数据')
                print(f'[{time.time() - t0:5.1f}s] ' + ' | '.join(parts), file=sys.stderr)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    return data


def save_csv(path, data):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['topic', 'stamp', 'recv', 'x', 'y', 'yaw'])
        for t, rows in data.items():
            for r in rows:
                w.writerow([t, *r])


def load_csv(path):
    data = {t: [] for t in TOPICS}
    with open(path) as f:
        for r in csv.DictReader(f):
            data.setdefault(r['topic'], []).append(
                tuple(float(r[k]) for k in ('stamp', 'recv', 'x', 'y', 'yaw')))
    return data


def fit_sim2(src, ref, mirror):
    """ref ≈ s·R·M·src + t（M = diag(1,-1) 时是镜像）。返回 θ, s, 残差"""
    a = src.copy()
    if mirror:
        a[:, 1] = -a[:, 1]
    ma, mb = a.mean(0), ref.mean(0)
    A, B = a - ma, ref - mb
    H = A.T @ B
    th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    var = (A ** 2).sum()
    s = ((A @ R.T) * B).sum() / var if var > 1e-9 else 1.0
    res = B - s * (A @ R.T)
    return th, s, np.linalg.norm(res, axis=1)


def analyze(data, tcol):
    ref = np.array(data.get(REF, []))
    if len(ref) < 10:
        print(f'参考 {REF} 数据太少（{len(ref)}），没法比')
        return
    rt = ref[:, tcol]
    rpath = np.sum(np.linalg.norm(np.diff(ref[:, 2:4], axis=0), axis=1))
    print(f'参考 {REF}: {len(ref)} 帧, {rt[-1] - rt[0]:.1f}s, 路程 {rpath:.2f}m, '
          f'yaw 变化 {math.degrees(np.unwrap(ref[:, 4])[-1] - ref[0, 4]):+.1f}°')
    if rpath < 0.5:
        print('  ⚠ 参考只走了不到 0.5m，xy 对齐的结果不可信（θ、尺度都定不住），要遥控走一段')
    for topic in TOPICS[1:]:
        d = np.array(data.get(topic, []))
        print(f'\n== {topic}')
        if len(d) < 10:
            print(f'  数据太少（{len(d)}），跳过')
            continue
        st = d[:, tcol]
        lo, hi = max(rt[0], st[0]), min(rt[-1], st[-1])
        if hi - lo < 2:
            print(f'  和参考重叠时间只有 {hi - lo:.1f}s（时间戳对不上？试 --recv-time）')
            continue
        tt = rt[(rt >= lo) & (rt <= hi)]
        sx = np.interp(tt, st, d[:, 2])
        sy = np.interp(tt, st, d[:, 3])
        syaw = np.interp(tt, st, np.unwrap(d[:, 4]))
        rx = np.interp(tt, rt, ref[:, 2])
        ry = np.interp(tt, rt, ref[:, 3])
        ryaw = np.interp(tt, rt, np.unwrap(ref[:, 4]))
        src = np.c_[sx - sx[0], sy - sy[0]]
        dst = np.c_[rx - rx[0], ry - ry[0]]
        spath = np.sum(np.linalg.norm(np.diff(src, axis=0), axis=1))
        fits = [(m, *fit_sim2(src, dst, m)) for m in (False, True)]
        m, th, s, res = min(fits, key=lambda f: np.sqrt(np.mean(f[3] ** 2)))
        other = [f for f in fits if f[0] != m][0]
        dyaw_s, dyaw_r = syaw[-1] - syaw[0], ryaw[-1] - ryaw[0]
        print(f'  重叠 {hi - lo:.1f}s, 源路程 {spath:.2f}m（参考 {np.sum(np.linalg.norm(np.diff(dst, axis=0), axis=1)):.2f}m）')
        print(f'  拟合: θ={math.degrees(th):+.1f}°  镜像={"是" if m else "否"}  尺度 s={s:.3f}  '
              f'残差 RMS {np.sqrt(np.mean(res ** 2)):.3f}m 最大 {res.max():.3f}m '
              f'（另一种{"镜像" if other[0] else "不镜像"}: RMS {np.sqrt(np.mean(other[3] ** 2)):.3f}m）')
        print(f'  不做任何变换直接比: 终点差 {np.linalg.norm(src[-1] - dst[-1]):.3f}m，'
              f'源终点 ({src[-1, 0]:+.2f},{src[-1, 1]:+.2f}) 参考终点 ({dst[-1, 0]:+.2f},{dst[-1, 1]:+.2f})')
        print(f'  yaw 变化: 源 {math.degrees(dyaw_s):+.1f}° 参考 {math.degrees(dyaw_r):+.1f}°'
              + ('  ⚠ 正负号相反' if abs(dyaw_r) > math.radians(20) and dyaw_s * dyaw_r < 0 else ''))
        ok = (not m and abs(math.degrees(th)) < 10 and 0.8 < s < 1.25)
        if rpath >= 0.5:
            print('  结论: ' + ('对齐（同轴向、同尺度）' if ok else
                  '没对齐：' + '；'.join(x for x in [
                      '有一个轴反了（镜像）' if m else '',
                      f'坐标系差 {math.degrees(th):+.0f}°（起始朝向/安装方向不同）' if abs(math.degrees(th)) >= 10 else '',
                      f'尺度 {s:.2f}' if not 0.8 < s < 1.25 else ''] if x)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--duration', type=float, default=0, help='录多少秒，0 = 到 Ctrl+C')
    ap.add_argument('--csv', help='把录的数据存下来')
    ap.add_argument('--load', help='不录，读之前存的 csv')
    ap.add_argument('--recv-time', action='store_true', help='用收到的时刻对齐，不用 header.stamp')
    args = ap.parse_args()
    data = load_csv(args.load) if args.load else record(args.duration)
    if args.csv and not args.load:
        save_csv(args.csv, data)
        print(f'存到 {args.csv}', file=sys.stderr)
    analyze(data, 1 if args.recv_time else 0)


if __name__ == '__main__':
    main()
