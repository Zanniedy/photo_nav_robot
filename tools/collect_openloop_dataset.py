#!/usr/bin/env python3
"""底盘开环 [-1, 1] 摇杆映射与动力学辨识数据集采集工具。

功能模式：
  1. --mode sweep（自动开环激励扫掠，需 --confirm-motion）：
     直接向 /robot/cmd_raw_u 发布原始摇杆量 (u_vy, u_wz) ∈ [-1, 1]（绕过 SpeedTable / SmoothAxis / PI），
     按预设协议自动完成：
       - 1d_full : 前后/左右双向递增+递减准静态扫掠（抓起步死区、正反不对称与静/动摩擦滞回环）
       - 2d_grid : 固定多档 u_vy × 扫掠 u_wz（画出完整 2D 耦合曲面，量化“边走边转”耦合）
       - dynamic : 多幅值阶跃 + PRBS 伪随机方波（测纯延迟 t_d 与一阶时间常数 tau）
       - all     : 依次执行以上全部三组
     内置位移护栏（--max-travel-m）与 Ctrl+C 立即连发零指令保护。
  2. --mode passive（被动记录模式，不主动发控制指令）：
     配合 max_robot_root 手机调试 App（开环直控/放开限速模式）或自定义脚本，
     同步记录 /robot/cmd_debug（实际下发给 MCU 的 u_vx, u_wz）+ /processing/odometry + /robot/imu。

重要物理保证：
  自动加载 vehicle_geometry.yaml，将 /processing/odometry（imu_link 速度）按
    v_base = R_base_imu * v_imu - omega_base x r_base_to_imu
  换算到真实旋转中心 base_link，彻底消除 IMU 偏心导致的转弯虚假线速度污染。

用法示例：
  # 离线算法自检（不触碰 ROS 与真机）
  python3 tools/collect_openloop_dataset.py --dry-run

  # 板端自动扫掠采集（需开阔场地 >= 2.5m，且 mid70_hardware + zhao_lio 已启动）
  source ~/max_robot/env_mid70.sh
  python3 tools/collect_openloop_dataset.py --mode sweep --profile 1d_full --confirm-motion --u-vy-max 0.70 --u-wz-max 0.70

  # 被动记录模式（用 max_robot_root 手机开环手控录数据集）
  python3 tools/collect_openloop_dataset.py --mode passive --tag phone_openloop
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import signal
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional, Tuple

import yaml


@dataclass(frozen=True)
class CommandSegment:
    phase: str
    u_vy: float
    u_wz: float
    duration_s: float
    allow_travel_guard: bool = True


def quat_xyzw_to_rot(q: List[float]) -> List[List[float]]:
    qx, qy, qz, qw = q
    return [
        [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
        [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
        [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
    ]


def load_imu_lever_arm(geometry_path: Optional[str]) -> Tuple[List[List[float]], Tuple[float, float]]:
    """读取 base_link -> imu_link 的旋转矩阵与水平杆臂 (r_x, r_y)。"""
    candidates = []
    if geometry_path:
        candidates.append(os.path.expanduser(geometry_path))
    candidates.extend([
        os.path.expanduser('~/max_robot/config/vehicle_geometry.yaml'),
        str(Path(__file__).resolve().parents[1] / 'ros_ws/src/bringup/robot_bringup/config/vehicle_geometry.yaml'),
    ])
    for cand in candidates:
        if cand and os.path.isfile(cand):
            doc = yaml.safe_load(Path(cand).read_text(encoding='utf-8')) or {}
            vg = doc.get('vehicle_geometry') or {}
            if vg.get('enabled', True) is True and isinstance(vg.get('imu_in_base'), dict):
                t = vg['imu_in_base'].get('translation_m') or [0.0, 0.0, 0.0]
                q = vg['imu_in_base'].get('quaternion_xyzw') or [0.0, 0.0, 0.0, 1.0]
                return quat_xyzw_to_rot([float(x) for x in q]), (float(t[0]), float(t[1]))
    return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], (0.0, 0.0)


def imu_twist_to_base_planar(
    v_imu: Tuple[float, float, float],
    w_imu: Tuple[float, float, float],
    R_base_imu: List[List[float]],
    r_base_imu_xy: Tuple[float, float],
) -> Tuple[float, float, float]:
    """将 imu_link 速度按刚体公式换算到旋转中心 base_link 平面速度 (vx, vy, wz)。"""
    vb = [
        R_base_imu[0][0] * v_imu[0] + R_base_imu[0][1] * v_imu[1] + R_base_imu[0][2] * v_imu[2],
        R_base_imu[1][0] * v_imu[0] + R_base_imu[1][1] * v_imu[1] + R_base_imu[1][2] * v_imu[2],
        R_base_imu[2][0] * v_imu[0] + R_base_imu[2][1] * v_imu[1] + R_base_imu[2][2] * v_imu[2],
    ]
    wb = [
        R_base_imu[0][0] * w_imu[0] + R_base_imu[0][1] * w_imu[1] + R_base_imu[0][2] * w_imu[2],
        R_base_imu[1][0] * w_imu[0] + R_base_imu[1][1] * w_imu[1] + R_base_imu[1][2] * w_imu[2],
        R_base_imu[2][0] * w_imu[0] + R_base_imu[2][1] * w_imu[1] + R_base_imu[2][2] * w_imu[2],
    ]
    rx, ry = r_base_imu_xy
    wz = wb[2]
    # v_base = v_imu - omega x r => vx_base = vx_imu + wz * ry, vy_base = vy_imu - wz * rx
    return vb[0] + wz * ry, vb[1] - wz * rx, wz


def build_sweep_plan(
    profile: str,
    u_vy_max: float = 0.70,
    u_wz_max: float = 0.70,
    step_hold_s: float = 1.6,
    rest_s: float = 0.8,
) -> List[CommandSegment]:
    """生成开环 [-1, 1] 激励序列（正反往返自动归位，兼顾死区、滞回、2D 耦合与动态滞后）。"""
    u_vy_max = max(0.10, min(1.0, float(u_vy_max)))
    u_wz_max = max(0.10, min(1.0, float(u_wz_max)))
    segs: List[CommandSegment] = [CommandSegment('static_init', 0.0, 0.0, 1.5, False)]

    def scaled_levels(base_levels: List[float], cap: float) -> List[float]:
        pts = [round(v, 3) for v in base_levels if v <= cap + 1e-6]
        if not pts or abs(pts[-1] - cap) > 0.04:
            pts.append(round(cap, 3))
        return pts

    if profile in ('1d_full', 'all'):
        # 1) 转向 1D 往返扫掠（不占前进场地，先测全量程左右正反+滞回）
        wz_levels = scaled_levels([0.08, 0.12, 0.16, 0.20, 0.28, 0.38, 0.50, 0.65, 0.85, 1.0], u_wz_max)
        for sign_name, sgn in (('wz_ccw', 1.0), ('wz_cw', -1.0)):
            # 上行（测起步静摩擦死区）+ 下行（测动摩擦滞回）
            for u in wz_levels:
                segs.append(CommandSegment(f'{sign_name}_up_{u:.2f}', 0.0, sgn * u, step_hold_s, False))
            for u in reversed(wz_levels[:-1]):
                segs.append(CommandSegment(f'{sign_name}_dn_{u:.2f}', 0.0, sgn * u, step_hold_s * 0.8, False))
            segs.append(CommandSegment(f'{sign_name}_rest', 0.0, 0.0, rest_s, False))

        # 2) 前进/后退 1D 配对往返（每次前进一段后紧接等幅后退回原位，省场地防撞墙）
        vy_levels = scaled_levels([0.12, 0.18, 0.24, 0.30, 0.40, 0.55, 0.70, 0.85, 1.0], u_vy_max)
        for u in vy_levels:
            hold = max(1.0, min(step_hold_s, 1.35 / max(0.35, u)))
            segs.append(CommandSegment(f'vy_fwd_{u:.2f}', +u, 0.0, hold, True))
            segs.append(CommandSegment(f'vy_rest_f_{u:.2f}', 0.0, 0.0, rest_s, False))
            segs.append(CommandSegment(f'vy_rev_{u:.2f}', -u, 0.0, hold, True))
            segs.append(CommandSegment(f'vy_rest_r_{u:.2f}', 0.0, 0.0, rest_s, False))

    if profile in ('2d_grid', 'all'):
        # 3) 2D 耦合网格：固定多档 u_vy × 扫掠 u_wz（正反对称尽量绕回原区域）
        vy_grid = scaled_levels([0.25, 0.40, 0.60], u_vy_max)
        wz_grid = scaled_levels([0.10, 0.18, 0.28, 0.45, 0.65], u_wz_max)
        for uv in vy_grid:
            for uw in wz_grid:
                hold = max(1.0, min(1.5, 1.2 / max(0.35, uv)))
                segs.append(CommandSegment(f'grid_v{uv:.2f}_w+{uw:.2f}', +uv, +uw, hold, True))
                segs.append(CommandSegment(f'grid_rest1', 0.0, 0.0, 0.5, False))
                segs.append(CommandSegment(f'grid_v-{uv:.2f}_w-{uw:.2f}', -uv, -uw, hold, True))
                segs.append(CommandSegment(f'grid_rest2', 0.0, 0.0, 0.6, False))

    if profile in ('dynamic', 'all'):
        # 4) 动态阶跃 + 伪随机多幅值激励（测纯延迟 t_d 与上升/下降时间常数 tau）
        prbs_pairs = [
            (0.0, +min(0.45, u_wz_max), 1.2),
            (0.0, 0.0, 0.8),
            (0.0, -min(0.45, u_wz_max), 1.2),
            (0.0, +min(0.25, u_wz_max), 0.9),
            (0.0, -min(0.60, u_wz_max), 1.0),
            (0.0, 0.0, 0.9),
            (+min(0.45, u_vy_max), 0.0, 1.2),
            (0.0, 0.0, 0.8),
            (-min(0.45, u_vy_max), 0.0, 1.2),
            (+min(0.35, u_vy_max), +min(0.30, u_wz_max), 1.0),
            (-min(0.35, u_vy_max), -min(0.30, u_wz_max), 1.0),
            (0.0, 0.0, 1.0),
        ]
        for idx, (uv, uw, dur) in enumerate(prbs_pairs, 1):
            segs.append(CommandSegment(f'dyn_{idx:02d}', uv, uw, dur, abs(uv) > 1e-3))

    segs.append(CommandSegment('final_stop', 0.0, 0.0, 1.0, False))
    return segs


def run_dry_run() -> int:
    R_bi, r_xy = load_imu_lever_arm(None)
    # 纯左转 1 rad/s 时，IMU 在 r_xy 处的假线速度应被精确归零
    rx, ry = r_xy
    vx_imu_fake = -1.0 * ry
    vy_imu_fake = +1.0 * rx
    # 旋转到 imu_link 坐标系
    v_imu = (
        R_bi[0][0] * vx_imu_fake + R_bi[1][0] * vy_imu_fake,
        R_bi[0][1] * vx_imu_fake + R_bi[1][1] * vy_imu_fake,
        R_bi[0][2] * vx_imu_fake + R_bi[1][2] * vy_imu_fake,
    )
    w_imu = (R_bi[2][0], R_bi[2][1], R_bi[2][2])
    vb_x, vb_y, wb_z = imu_twist_to_base_planar(v_imu, w_imu, R_bi, r_xy)
    assert abs(vb_x) < 1e-9 and abs(vb_y) < 1e-9 and abs(wb_z - 1.0) < 1e-9, (vb_x, vb_y, wb_z)

    for prof in ('1d_full', '2d_grid', 'dynamic', 'all'):
        plan = build_sweep_plan(prof, u_vy_max=0.70, u_wz_max=0.70)
        total_s = sum(s.duration_s for s in plan)
        print(f'[dry-run] profile={prof:8s}: segments={len(plan):3d}, est_duration={total_s:6.1f}s')
    print(f'[dry-run] 杆臂速度换算自检通过 (r_base_imu_xy={r_xy})')
    return 0


def run_ros_collect(args: argparse.Namespace) -> int:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    from std_msgs.msg import Float32MultiArray

    if args.mode == 'sweep' and not args.confirm_motion:
        print('[安全拦截] --mode sweep 会直接驱动真实底盘！请确认场地安全后显式添加 --confirm-motion', file=sys.stderr)
        return 2

    R_bi, r_xy = load_imu_lever_arm(args.geometry_file)
    stamp = time.strftime('%Y%m%d_%H%M%S')
    safe_tag = ''.join(c if (c.isalnum() or c in '._-') else '_' for c in args.tag)
    out_dir = Path(os.path.expanduser(args.out_dir)) / f'openloop_{safe_tag}_{stamp}'
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / 'dataset.csv'
    meta_path = out_dir / 'meta.json'

    rclpy.init()

    class CollectorNode(Node):
        def __init__(self) -> None:
            super().__init__('openloop_dataset_collector')
            self.raw_pub = self.create_publisher(Twist, '/robot/cmd_raw_u', 10)
            self.latest_odom: Optional[Tuple[float, float, float, float, float, float, float]] = None
            self.latest_imu: Optional[Tuple[float, float, float, float]] = None
            self.latest_dbg_u: Tuple[float, float] = (0.0, 0.0)
            self.odom_count = 0
            self.imu_count = 0

            self.create_subscription(Odometry, args.odom_topic, self._on_odom, 20)
            self.create_subscription(Imu, args.imu_topic, self._on_imu, qos_profile_sensor_data)
            self.create_subscription(Float32MultiArray, '/robot/cmd_debug', self._on_dbg, 20)

        def _on_odom(self, msg: Odometry) -> None:
            now = time.monotonic()
            v_i = (msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.linear.z)
            w_i = (msg.twist.twist.angular.x, msg.twist.twist.angular.y, msg.twist.twist.angular.z)
            if (msg.child_frame_id or 'imu_link') != 'base_link' and (msg.child_frame_id or 'imu_link') != 'base_footprint':
                vx, vy, wz = imu_twist_to_base_planar(v_i, w_i, R_bi, r_xy)
            else:
                vx, vy, wz = v_i[0], v_i[1], w_i[2]
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.latest_odom = (now, vx, vy, wz, p.x, p.y, yaw)
            self.odom_count += 1

        def _on_imu(self, msg: Imu) -> None:
            now = time.monotonic()
            self.latest_imu = (
                now,
                float(msg.angular_velocity.z),
                float(msg.linear_acceleration.x),
                float(msg.linear_acceleration.y),
            )
            self.imu_count += 1

        def _on_dbg(self, msg: Float32MultiArray) -> None:
            # /robot/cmd_debug: [target_vx, cur_vx, meas_vx, u_vx, k_vx, target_wz, cur_wz, meas_wz, u_wz, i_wz]
            if len(msg.data) >= 9:
                self.latest_dbg_u = (float(msg.data[3]), float(msg.data[8]))

        def send_raw_u(self, u_vy: float, u_wz: float) -> None:
            tw = Twist()
            tw.linear.x = max(-1.0, min(1.0, float(u_vy)))
            tw.angular.z = max(-1.0, min(1.0, float(u_wz)))
            self.raw_pub.publish(tw)

    node = CollectorNode()
    stop_flag = {'stop': False}

    def _handle_sig(_signum, _frame):
        stop_flag['stop'] = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    # 先 spin 1.5s 检查传感器状态
    t_wait = time.monotonic()
    while time.monotonic() - t_wait < 1.5 and not stop_flag['stop']:
        rclpy.spin_once(node, timeout_sec=0.05)

    print(f'[体检] imu_msgs={node.imu_count}, odom_msgs={node.odom_count}, 杆臂补偿 r_base_imu_xy=({r_xy[0]:+.4f}, {r_xy[1]:+.4f})m')
    if node.odom_count == 0:
        print(f'[提示] 未收到 {args.odom_topic}（如果还没起 zhao_lio，仅会录到 IMU 角速度，无法录线速度 vx）')

    plan = build_sweep_plan(args.profile, args.u_vy_max, args.u_wz_max, args.step_hold_s) if args.mode == 'sweep' else []
    meta = {
        'mode': args.mode,
        'profile': args.profile if args.mode == 'sweep' else 'passive',
        'tag': safe_tag,
        'started_at': stamp,
        'surface': args.surface,
        'battery_note': args.battery_note,
        'u_vy_max': args.u_vy_max,
        'u_wz_max': args.u_wz_max,
        'max_travel_m': args.max_travel_m,
        'odom_topic': args.odom_topic,
        'imu_topic': args.imu_topic,
        'lever_arm_r_base_imu_xy': list(r_xy),
        'rate_hz': args.rate_hz,
    }
    meta_path.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding='utf-8')

    dt = 1.0 / max(10.0, float(args.rate_hz))
    rows_written = 0
    t_start = time.monotonic()

    with csv_path.open('w', newline='', encoding='utf-8') as fh:
        writer = csv.writer(fh)
        writer.writerow([
            't_rel', 'phase', 'u_vy', 'u_wz',
            'base_vx', 'base_vy', 'base_wz',
            'imu_wz', 'imu_ax', 'imu_ay',
            'pose_x', 'pose_y', 'pose_yaw',
        ])

        def log_sample(phase: str, u_vy: float, u_wz: float) -> None:
            nonlocal rows_written
            now = time.monotonic()
            od = node.latest_odom
            im = node.latest_imu
            vx, vy, wz, px, py, yaw = (od[1], od[2], od[3], od[4], od[5], od[6]) if (od and now - od[0] < 0.5) else (math.nan,) * 6
            iwz, iax, iay = (im[1], im[2], im[3]) if (im and now - im[0] < 0.5) else (math.nan,) * 3
            writer.writerow([
                f'{now - t_start:.4f}', phase, f'{u_vy:.4f}', f'{u_wz:.4f}',
                f'{vx:.5f}', f'{vy:.5f}', f'{wz:.5f}',
                f'{iwz:.5f}', f'{iax:.5f}', f'{iay:.5f}',
                f'{px:.4f}', f'{py:.4f}', f'{yaw:.5f}',
            ])
            rows_written += 1

        try:
            if args.mode == 'sweep':
                print(f'[开环扫掠] 共 {len(plan)} 段，预计 {sum(s.duration_s for s in plan):.0f}s，随时按 Ctrl+C 急停...')
                for idx, seg in enumerate(plan, 1):
                    if stop_flag['stop']:
                        break
                    seg_t0 = time.monotonic()
                    start_xy = (node.latest_odom[4], node.latest_odom[5]) if node.latest_odom else None
                    print(f'  [{idx:02d}/{len(plan):02d}] {seg.phase:22s} u_vy={seg.u_vy:+.3f} u_wz={seg.u_wz:+.3f} ({seg.duration_s:.1f}s)')
                    while not stop_flag['stop'] and (time.monotonic() - seg_t0) < seg.duration_s:
                        # 位移安全护栏
                        if seg.allow_travel_guard and start_xy is not None and node.latest_odom is not None:
                            dist = math.hypot(node.latest_odom[4] - start_xy[0], node.latest_odom[5] - start_xy[1])
                            if dist >= args.max_travel_m:
                                print(f'    [护栏] 本段位移达到 {dist:.2f}m >= {args.max_travel_m:.2f}m，提前切下一段')
                                break
                        node.send_raw_u(seg.u_vy, seg.u_wz)
                        rclpy.spin_once(node, timeout_sec=0.005)
                        log_sample(seg.phase, seg.u_vy, seg.u_wz)
                        time.sleep(dt)
            else:
                print(f'[被动录制] 正在以 {args.rate_hz:.0f}Hz 记录 /robot/cmd_debug + odom + imu，按 Ctrl+C 结束...')
                while not stop_flag['stop']:
                    if args.duration > 0 and (time.monotonic() - t_start) >= args.duration:
                        break
                    rclpy.spin_once(node, timeout_sec=0.005)
                    u_vy, u_wz = node.latest_dbg_u
                    log_sample('passive', u_vy, u_wz)
                    time.sleep(dt)
        finally:
            if args.mode == 'sweep':
                for _ in range(10):
                    node.send_raw_u(0.0, 0.0)
                    time.sleep(0.02)

    node.destroy_node()
    rclpy.shutdown()
    print(f'[完成] 共写入 {rows_written} 行 -> {csv_path}')
    print(f'下一步分析曲线: python3 tools/analyze_openloop_dataset.py {csv_path}')
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description='底盘开环 [-1, 1] 控制映射数据集采集工具')
    parser.add_argument('--dry-run', action='store_true', help='仅做离线自检（不连 ROS/真机）')
    parser.add_argument('--mode', choices=['sweep', 'passive'], default='sweep', help='sweep=自动扫掠, passive=被动记录')
    parser.add_argument('--profile', choices=['1d_full', '2d_grid', 'dynamic', 'all'], default='1d_full', help='扫掠协议')
    parser.add_argument('--confirm-motion', action='store_true', help='sweep 模式必须显式确认允许真机运动')
    parser.add_argument('--u-vy-max', type=float, default=0.70, help='前进/后退最大开环摇杆量 (0~1)')
    parser.add_argument('--u-wz-max', type=float, default=0.70, help='转向最大开环摇杆量 (0~1)')
    parser.add_argument('--step-hold-s', type=float, default=1.6, help='单档阶跃保持时长 (s)')
    parser.add_argument('--max-travel-m', type=float, default=2.0, help='单段最大位移护栏 (m)')
    parser.add_argument('--duration', type=float, default=0.0, help='passive 模式最长录制秒数 (0=不限)')
    parser.add_argument('--rate-hz', type=float, default=50.0, help='采样与下发频率 (Hz)')
    parser.add_argument('--odom-topic', default='/processing/odometry', help='速度真值里程计话题')
    parser.add_argument('--imu-topic', default='/robot/imu', help='IMU 话题')
    parser.add_argument('--geometry-file', default='', help='vehicle_geometry.yaml 路径（留空自动查找）')
    parser.add_argument('--out-dir', default='~/max_robot/openloop_datasets', help='输出根目录')
    parser.add_argument('--tag', default='run', help='数据集标签')
    parser.add_argument('--surface', default='tile', help='地面材质备注（如 tile / carpet / concrete）')
    parser.add_argument('--battery-note', default='', help='当前电池电压/电量备注')
    args = parser.parse_args()

    if args.dry_run:
        return run_dry_run()
    return run_ros_collect(args)


if __name__ == '__main__':
    raise SystemExit(main())
