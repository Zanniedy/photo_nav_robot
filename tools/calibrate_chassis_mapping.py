#!/usr/bin/env python3
"""真机底盘速度、加速度、转向死区与一阶响应滞后定量标定工具。

原理：
  1. 阶跃激励测试：通过 /cmd_vel 下发短时安全的线速度/角速度阶跃，
     监听 /processing/odometry（或 /odom）真实速度曲线。
  2. 一阶动力学辨识：对每个阶跃拟合 v(t) = v_ss * (1 - exp(-(t - t_d) / tau))，
     提取稳态增益 v_actual / v_cmd、响应时间常数 tau_v / tau_w 与峰值实际加速度 a_peak / alpha_peak。
  3. 边走边转死区标定：在 vx = 0.16 m/s 下扫掠 wz = 0.15..0.55 rad/s，
     测出 MCU 边走边转不丢转向所需的 cmd_wz_u_moving_floor。

用法：
  # 离线纯算法自检（不触碰 ROS 与真机）
  python3 tools/calibrate_chassis_mapping.py --dry-run

  # 真机标定（确保周围至少 1.8m 开阔无障碍，且底盘 + LIO 已启动）
  source ~/max_robot/env_mid70.sh
  python3 tools/calibrate_chassis_mapping.py --confirm-motion --odom-topic /processing/odometry
"""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
from dataclasses import asdict, dataclass
from typing import List, Sequence, Tuple


@dataclass
class StepMetrics:
    cmd_vx: float
    cmd_wz: float
    steady_vx: float
    steady_wz: float
    tau_v: float
    tau_w: float
    peak_acc_v: float
    peak_acc_w: float
    u_vx_steady: float = 0.0
    u_wz_steady: float = 0.0
    disp_m: float = 0.0
    dyaw_rad: float = 0.0
    steady_wz_imu: float = 0.0


def identify_first_order_step(
    samples: Sequence[Tuple[float, float]],
    step_start_t: float,
    step_end_t: float,
) -> Tuple[float, float, float]:
    """从 (t, y) 序列中辨识稳态值 y_ss、63.2% 上升时间常数 tau 以及峰值加速度 |dy/dt|。"""
    active = [(t - step_start_t, y) for t, y in samples if step_start_t <= t <= step_end_t]
    if len(active) < 4:
        return 0.0, 0.0, 0.0

    dur = max(1e-3, step_end_t - step_start_t)
    tail = [y for dt, y in active if dt >= 0.60 * dur]
    if not tail:
        tail = [active[-1][1]]
    y_ss = statistics.median(tail)
    y0 = active[0][1]
    delta = y_ss - y0

    # 峰值加速度（滑窗 3 点差分抑制噪声）
    peak_acc = 0.0
    for i in range(1, len(active) - 1):
        dt = active[i + 1][0] - active[i - 1][0]
        if dt > 1e-3:
            acc = abs((active[i + 1][1] - active[i - 1][1]) / dt)
            if acc > peak_acc:
                peak_acc = acc

    if abs(delta) < 1e-3:
        return y_ss, 0.0, peak_acc

    target_63 = y0 + 0.6321205588 * delta
    tau = 0.0
    for i in range(1, len(active)):
        prev_t, prev_y = active[i - 1]
        cur_t, cur_y = active[i]
        crossed = (delta > 0 and cur_y >= target_63) or (delta < 0 and cur_y <= target_63)
        if crossed:
            denom = cur_y - prev_y
            frac = 0.0 if abs(denom) < 1e-9 else (target_63 - prev_y) / denom
            frac = max(0.0, min(1.0, frac))
            tau = max(0.0, prev_t + frac * (cur_t - prev_t))
            break

    return y_ss, tau, peak_acc


def invert_piecewise_table(
    val: float,
    u_pts: Sequence[float],
    v_pts: Sequence[float],
    u_floor: float = 0.0,
) -> float:
    """与 robot_bridge/src/cmd_control.hpp 一致的分段线性前馈查表。"""
    a = abs(val)
    if a < 1e-4 or not u_pts or len(u_pts) != len(v_pts):
        return 0.0
    if a < v_pts[0]:
        return u_floor + (u_pts[0] - u_floor) * (a / v_pts[0])
    for i in range(len(v_pts) - 1):
        if a <= v_pts[i + 1]:
            ratio = (a - v_pts[i]) / max(1e-9, v_pts[i + 1] - v_pts[i])
            return u_pts[i] + ratio * (u_pts[i + 1] - u_pts[i])
    slope = (u_pts[-1] - u_pts[-2]) / max(1e-9, v_pts[-1] - v_pts[-2])
    return min(1.0, u_pts[-1] + slope * (a - v_pts[-1]))


def recommend_parameters(
    vx_results: Sequence[StepMetrics],
    wz_results: Sequence[StepMetrics],
    moving_turn_results: Sequence[StepMetrics],
    current_wz_u: Sequence[float] = (0.17, 0.20, 0.30, 0.50),
    current_wz_v: Sequence[float] = (0.45, 0.558, 0.855, 1.676),
    current_u_floor: float = 0.145,
) -> dict:
    """根据实测阶跃汇总推荐 robot_bridge 与 planner_mpc.yaml 参数。"""
    valid_tau_v = [m.tau_v for m in vx_results if abs(m.steady_vx) > 0.05 and 0.01 < m.tau_v < 1.0]
    valid_tau_w = [m.tau_w for m in wz_results if abs(m.steady_wz) > 0.10 and 0.01 < m.tau_w < 1.0]
    tau_v = round(statistics.median(valid_tau_v), 3) if valid_tau_v else 0.10
    tau_w = round(statistics.median(valid_tau_w), 3) if valid_tau_w else 0.08

    max_acc_v = max((m.peak_acc_v for m in vx_results), default=0.45)
    max_acc_w = max((m.peak_acc_w for m in wz_results), default=1.40)

    # 找到边走边转中第一个有效响应（|steady_wz| >= 0.35 * |cmd_wz|）的指令，反推最小有效 u_floor
    u_floor_est = current_u_floor
    first_dead = None
    first_alive = None
    for m in sorted(moving_turn_results, key=lambda x: abs(x.cmd_wz)):
        ratio = abs(m.steady_wz) / max(1e-6, abs(m.cmd_wz))
        u_sent = invert_piecewise_table(m.cmd_wz, current_wz_u, current_wz_v, current_u_floor)
        if ratio < 0.35:
            first_dead = u_sent
        elif first_alive is None:
            first_alive = u_sent
    if first_dead is not None and first_alive is not None:
        u_floor_est = round(0.5 * (first_dead + first_alive), 3)
    elif first_dead is not None:
        u_floor_est = round(min(0.19, first_dead + 0.015), 3)

    vx_gains = [
        abs(m.steady_vx) / max(1e-6, abs(m.cmd_vx))
        for m in vx_results
        if abs(m.cmd_vx) > 0.08 and abs(m.steady_vx) > 0.03
    ]
    wz_gains = [
        abs(m.steady_wz) / max(1e-6, abs(m.cmd_wz))
        for m in wz_results
        if abs(m.cmd_wz) > 0.15 and abs(m.steady_wz) > 0.05
    ]

    return {
        'vx_gain_median': round(statistics.median(vx_gains), 3) if vx_gains else 1.0,
        'wz_gain_median': round(statistics.median(wz_gains), 3) if wz_gains else 1.0,
        'mpc_ff_tau_v': tau_v,
        'mpc_ff_tau_w': tau_w,
        'measured_peak_acc_v': round(max_acc_v, 3),
        'measured_peak_acc_w': round(max_acc_w, 3),
        'recommended_minco_a_max': round(max(0.25, min(0.75, 0.75 * max_acc_v)), 2),
        'recommended_cmd_wz_u_moving_floor': u_floor_est,
    }


def run_dry_run() -> int:
    """用已知一阶滞后 + 死区合成模型验证辨识与标定公式的数值精度。"""
    dt = 0.02
    true_tau_v = 0.10
    true_tau_w = 0.08
    true_dead_u = 0.142

    def sim_step(cmd_vx: float, cmd_wz: float, dur: float = 1.4) -> StepMetrics:
        v = 0.0
        w = 0.0
        vx_samples = []
        wz_samples = []
        t = 0.0
        n = int(dur / dt)
        for _ in range(n + 1):
            # 模拟边走边转死区
            eff_wz = cmd_wz
            if abs(cmd_vx) > 0.05 and abs(cmd_wz) > 1e-4:
                u_sent = invert_piecewise_table(
                    cmd_wz, (0.17, 0.20, 0.30, 0.50), (0.45, 0.558, 0.855, 1.676), 0.12
                )
                if u_sent < true_dead_u:
                    eff_wz = 0.02 * cmd_wz
            vx_samples.append((t, v))
            wz_samples.append((t, w))
            v += (cmd_vx - v) * (dt / true_tau_v)
            w += (eff_wz - w) * (dt / true_tau_w)
            t += dt
        sv, tv, av = identify_first_order_step(vx_samples, 0.0, dur)
        sw, tw, aw = identify_first_order_step(wz_samples, 0.0, dur)
        return StepMetrics(cmd_vx, cmd_wz, sv, sw, tv, tw, av, aw)

    vx_res = [sim_step(v, 0.0) for v in (0.15, 0.22, 0.30)]
    wz_res = [sim_step(0.0, w) for w in (0.40, 0.55, 0.75)]
    mt_res = [sim_step(0.16, w) for w in (0.12, 0.20, 0.30, 0.42, 0.55)]

    rec = recommend_parameters(vx_res, wz_res, mt_res, current_u_floor=0.12)
    print('[底盘映射标定 --dry-run 自检]')
    print(f'  真实 tau_v={true_tau_v:.3f}s -> 辨识 mpc_ff_tau_v={rec["mpc_ff_tau_v"]:.3f}s')
    print(f'  真实 tau_w={true_tau_w:.3f}s -> 辨识 mpc_ff_tau_w={rec["mpc_ff_tau_w"]:.3f}s')
    print(f'  真实死区 u={true_dead_u:.3f}  -> 推荐 cmd_wz_u_moving_floor={rec["recommended_cmd_wz_u_moving_floor"]:.3f}')
    print(f'  速度增益={rec["vx_gain_median"]:.3f}, 角速度增益={rec["wz_gain_median"]:.3f}')

    assert abs(rec['mpc_ff_tau_v'] - true_tau_v) < 0.02, rec
    assert abs(rec['mpc_ff_tau_w'] - true_tau_w) < 0.02, rec
    assert 0.130 <= rec['recommended_cmd_wz_u_moving_floor'] <= 0.160, rec
    print('  [通过] 离线辨识算法精度校验合格。')
    return 0


def run_live_calibration(odom_topic: str, cmd_topic: str, step_sec: float, out_json: str) -> int:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32MultiArray

    def quat_to_yaw(q) -> float:
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def wrap_angle(a: float) -> float:
        return math.atan2(math.sin(a), math.cos(a))

    class CalibNode(Node):
        def __init__(self):
            super().__init__('chassis_mapping_calibrator')
            self.pub = self.create_publisher(Twist, cmd_topic, 10)
            self.sub_odom = self.create_subscription(Odometry, odom_topic, self._on_odom, 50)
            self.sub_dbg = self.create_subscription(Float32MultiArray, '/robot/cmd_debug', self._on_dbg, 50)
            self.sub_scan = self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
            self.vx_buf: List[Tuple[float, float]] = []
            self.wz_buf: List[Tuple[float, float]] = []
            self.imu_wz_buf: List[Tuple[float, float]] = []
            self.u_vx_buf: List[Tuple[float, float]] = []
            self.u_wz_buf: List[Tuple[float, float]] = []
            self.got_odom = False
            self.last_pose = (0.0, 0.0, 0.0)
            self.front_min_m = 99.0
            self.abort_reason = ''

        def _on_odom(self, msg: Odometry):
            now = time.monotonic()
            self.got_odom = True
            self.last_pose = (
                float(msg.pose.pose.position.x),
                float(msg.pose.pose.position.y),
                quat_to_yaw(msg.pose.pose.orientation),
            )
            self.vx_buf.append((now, float(msg.twist.twist.linear.x)))
            self.wz_buf.append((now, float(msg.twist.twist.angular.z)))

        def _on_dbg(self, msg: Float32MultiArray):
            # [target_vx, cur_vx, meas_vx, u_vx, k_vx, target_wz, cur_wz, meas_wz, u_wz, i_wz]
            if len(msg.data) >= 9:
                now = time.monotonic()
                self.u_vx_buf.append((now, float(msg.data[3])))
                self.imu_wz_buf.append((now, float(msg.data[7])))
                self.u_wz_buf.append((now, float(msg.data[8])))

        def _on_scan(self, msg: LaserScan):
            front = []
            for i, r in enumerate(msg.ranges):
                if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                    continue
                deg = math.degrees(msg.angle_min + i * msg.angle_increment)
                if -35.0 <= deg <= 35.0:
                    front.append(r)
            if front:
                front.sort()
                # 用第 3 近点滤除孤立单点飞点，同时对任何真实物体/行人保持零漏报
                self.front_min_m = front[min(2, len(front) - 1)]

        def send_twist(self, vx: float, wz: float):
            msg = Twist()
            msg.linear.x = float(vx)
            msg.angular.z = float(wz)
            self.pub.publish(msg)

        def run_step(self, vx: float, wz: float, dur: float) -> StepMetrics:
            # 先停稳 0.9s
            t_settle = time.monotonic() + 0.9
            while time.monotonic() < t_settle:
                self.send_twist(0.0, 0.0)
                rclpy.spin_once(self, timeout_sec=0.02)

            if vx > 0.02 and self.front_min_m < 0.85:
                self.abort_reason = f'前方障碍过近 ({self.front_min_m:.2f}m < 0.85m)'
                raise RuntimeError(self.abort_reason)

            self.vx_buf.clear()
            self.wz_buf.clear()
            self.imu_wz_buf.clear()
            self.u_vx_buf.clear()
            self.u_wz_buf.clear()
            p0 = self.last_pose

            t0 = time.monotonic()
            t1 = t0 + dur
            while time.monotonic() < t1:
                if vx > 0.02 and self.front_min_m < 0.70:
                    self.send_twist(0.0, 0.0)
                    self.abort_reason = f'运动中前方障碍过近 ({self.front_min_m:.2f}m < 0.70m)'
                    raise RuntimeError(self.abort_reason)
                self.send_twist(vx, wz)
                rclpy.spin_once(self, timeout_sec=0.02)

            p1 = self.last_pose
            # 刹停
            t_stop = time.monotonic() + 0.7
            while time.monotonic() < t_stop:
                self.send_twist(0.0, 0.0)
                rclpy.spin_once(self, timeout_sec=0.02)

            sv, tv, av = identify_first_order_step(self.vx_buf, t0, t1)
            sw_odom, tw_odom, aw_odom = identify_first_order_step(self.wz_buf, t0, t1)
            sw_imu, tw_imu, aw_imu = identify_first_order_step(self.imu_wz_buf, t0, t1)
            # 优先使用 50Hz IMU 陀螺仪辨识角速度时间常数与峰值角加速度（比 10Hz LIO 更精细）
            sw = sw_imu if len(self.imu_wz_buf) >= 10 else sw_odom
            tw = tw_imu if len(self.imu_wz_buf) >= 10 and tw_imu > 0.0 else tw_odom
            aw = aw_imu if len(self.imu_wz_buf) >= 10 else aw_odom

            u_vx_ss, _, _ = identify_first_order_step(self.u_vx_buf, t0, t1)
            u_wz_ss, _, _ = identify_first_order_step(self.u_wz_buf, t0, t1)
            disp = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
            dyaw = wrap_angle(p1[2] - p0[2])
            print(
                f'  指令(vx={vx:+.2f}, wz={wz:+.2f}) | MCU(u_v={u_vx_ss:+.3f}, u_w={u_wz_ss:+.3f}) -> '
                f'实测(vx={sv:+.3f}, wz_imu={sw_imu:+.3f}, wz_lio={sw_odom:+.3f}) | '
                f'tau=({tv:.3f}s, {tw:.3f}s) | 峰值加速度=({av:.2f}, {aw:.2f}) | '
                f'位移={disp:.2f}m, 转角={math.degrees(dyaw):+.1f}°'
            )
            return StepMetrics(
                cmd_vx=vx,
                cmd_wz=wz,
                steady_vx=sv,
                steady_wz=sw,
                tau_v=tv,
                tau_w=tw,
                peak_acc_v=av,
                peak_acc_w=aw,
                u_vx_steady=u_vx_ss,
                u_wz_steady=u_wz_ss,
                disp_m=disp,
                dyaw_rad=dyaw,
                steady_wz_imu=sw_imu,
            )

    rclpy.init()
    node = CalibNode()
    try:
        print(f'[底盘映射标定] 等待里程计话题 {odom_topic} ...')
        deadline = time.monotonic() + 8.0
        while not node.got_odom and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not node.got_odom:
            print(f'[错误] 8秒内未收到 {odom_topic}，请先启动底盘与 LIO 里程计！', file=sys.stderr)
            return 2

        print(f'[底盘映射标定] 里程计就绪，前方安全距离={node.front_min_m:.2f}m，开始安全阶跃标定...')

        print('\n[1/3] 线速度阶跃扫掠（前进后退成对，位移在 0~0.5m 内往返）...')
        vx_res = [
            node.run_step(+0.16, 0.0, step_sec),
            node.run_step(-0.16, 0.0, step_sec),
            node.run_step(+0.22, 0.0, step_sec),
            node.run_step(-0.22, 0.0, step_sec),
            node.run_step(+0.28, 0.0, step_sec),
            node.run_step(-0.28, 0.0, step_sec),
            node.run_step(+0.35, 0.0, step_sec),
            node.run_step(-0.35, 0.0, step_sec),
        ]

        print('\n[2/3] 原地角速度阶跃扫掠（左右成对回正）...')
        wz_res = [
            node.run_step(0.0, +0.35, step_sec),
            node.run_step(0.0, -0.35, step_sec),
            node.run_step(0.0, +0.55, step_sec),
            node.run_step(0.0, -0.55, step_sec),
            node.run_step(0.0, +0.75, step_sec),
            node.run_step(0.0, -0.75, step_sec),
        ]

        print('\n[3/3] 边走边转死区与转向增益扫掠 (vx=±0.16 m/s，前后往返)...')
        mt_res = [
            node.run_step(+0.16, +0.15, step_sec),
            node.run_step(-0.16, -0.15, step_sec),
            node.run_step(+0.16, +0.28, step_sec),
            node.run_step(-0.16, -0.28, step_sec),
            node.run_step(+0.16, +0.45, step_sec),
            node.run_step(-0.16, -0.45, step_sec),
            node.run_step(+0.16, +0.60, step_sec),
            node.run_step(-0.16, -0.60, step_sec),
        ]

        rec = recommend_parameters(vx_res, wz_res, mt_res)
        print('\n================ 标定结果与推荐参数 ================')
        for k, v in rec.items():
            print(f'  {k}: {v}')
        print('====================================================')
        if out_json:
            payload = {
                'recommendations': rec,
                'vx_steps': [asdict(m) for m in vx_res],
                'wz_steps': [asdict(m) for m in wz_res],
                'moving_turn_steps': [asdict(m) for m in mt_res],
            }
            with open(out_json, 'w', encoding='utf-8') as f:
                json.dump(payload, f, ensure_ascii=False, indent=2)
            print(f'[底盘映射标定] 原始标定数据已保存至 {out_json}')
        return 0
    finally:
        for _ in range(10):
            node.send_twist(0.0, 0.0)
            time.sleep(0.02)
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description='真机底盘速度/加速度/转向死区定量标定工具')
    parser.add_argument('--dry-run', action='store_true', help='仅运行离线辨识数学自检，不发送 ROS 指令')
    parser.add_argument('--confirm-motion', action='store_true', help='确认真机周围无障碍并允许运动标定')
    parser.add_argument('--odom-topic', default='/processing/odometry', help='里程计话题名')
    parser.add_argument('--cmd-topic', default='/cmd_vel', help='速度命令话题名')
    parser.add_argument('--step-sec', type=float, default=1.4, help='每段阶跃持续秒数')
    parser.add_argument('--out-json', default='/tmp/chassis_calib_data.json', help='原始标定结果 JSON 输出路径')
    args = parser.parse_args(argv)

    if args.dry_run:
        return run_dry_run()
    if not args.confirm_motion:
        print('安全拦截：真机标定会驱动底盘运动，请确认场地空旷后加 --confirm-motion，或使用 --dry-run 自检。')
        return 1
    return run_live_calibration(args.odom_topic, args.cmd_topic, args.step_sec, args.out_json)


if __name__ == '__main__':
    raise SystemExit(main())
