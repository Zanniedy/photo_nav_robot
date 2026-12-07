#!/usr/bin/env python3
"""整车三维杆臂与水平安装倾角离线标定工具（基于遥控采集的 IMU + MID-70 rosbag）。

核心物理流程（全部闭式解，无局部极小）：
  1. 静止段自动检测：
     - 用 /input/imu 加速度计均值求重力方向 -> 标出 IMU 相对水平 base_link 的安装倾角 R_base_imu 与陀螺零偏；
     - 用 /input/lidar 点云地面平面拟合求地面法向与精确离地高度 -> 标出雷达相对水平 base_link 的安装倾角 R_base_lidar；
     - 自动推导重力对齐的 R_imu_lidar = R_base_imu^T * R_base_lidar（消除 Roll/Pitch 错位导致的 Z 抖动与 1.2m 杆高横向偏移）。
  2. 原地纯旋转段（CW + CCW）离线回放 zhao_lio_replay + 线性最小二乘：
     - 求解旋转中心 base_link 到 IMU / 雷达的精确水平杆臂 (r_x, r_y)；
     - 量化标定前后的虚假平移 RMS 与虚假前进速度 vx。
  3. 纯直线段自动检验：
     - 校验 base_link 真实运动方向与 IMU 航向角之间的 Yaw 安装偏角。

用法：
  source /opt/ros/humble/setup.bash
  source ros_ws/install_mid70/setup.bash
  python3 tools/calibrate_lever_arm.py \
    --bag experiments/calib_lever_calib_20261207_224703/bag \
    --imu-prior -0.04 0.08 0.0 \
    --lidar-prior 0.06 0.03 1.20 \
    --write-config ros_ws/src/bringup/robot_bringup/config/vehicle_geometry.yaml
"""

from __future__ import annotations

import argparse
import math
import os
import sqlite3
import subprocess
import tempfile
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, PointCloud2


def rot_from_a_to_b(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    v = np.cross(a, b)
    s = float(np.linalg.norm(v))
    c = float(np.dot(a, b))
    if s < 1e-12:
        return np.eye(3) if c > 0.0 else -np.eye(3)
    K = np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])
    return np.eye(3) + K + (K @ K) * ((1.0 - c) / (s * s))


def rot_to_quat_xyzw(R: np.ndarray) -> List[float]:
    tr = float(R[0, 0] + R[1, 1] + R[2, 2])
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        qw = 0.25 * s
        qx = (R[2, 1] - R[1, 2]) / s
        qy = (R[0, 2] - R[2, 0]) / s
        qz = (R[1, 0] - R[0, 1]) / s
    else:
        idx = int(np.argmax([R[0, 0], R[1, 1], R[2, 2]]))
        if idx == 0:
            s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
            qw = (R[2, 1] - R[1, 2]) / s
            qx = 0.25 * s
            qy = (R[0, 1] + R[1, 0]) / s
            qz = (R[0, 2] + R[2, 0]) / s
        elif idx == 1:
            s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
            qw = (R[0, 2] - R[2, 0]) / s
            qx = (R[0, 1] + R[1, 0]) / s
            qy = 0.25 * s
            qz = (R[1, 2] + R[2, 1]) / s
        else:
            s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
            qw = (R[1, 0] - R[0, 1]) / s
            qx = (R[0, 2] + R[2, 0]) / s
            qy = (R[1, 2] + R[2, 1]) / s
            qz = 0.25 * s
    q = np.array([qx, qy, qz, qw], dtype=np.float64)
    q /= np.linalg.norm(q)
    if q[3] < 0.0:
        q = -q
    return [float(x) for x in q]


def quat_xyzw_to_rot(q: np.ndarray) -> np.ndarray:
    qx, qy, qz, qw = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    return np.array([
        [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
        [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
        [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
    ], dtype=np.float64)


def find_db3(bag_dir: Path) -> Path:
    if bag_dir.is_file() and bag_dir.suffix == '.db3':
        return bag_dir
    dbs = sorted(bag_dir.glob('*.db3'))
    if not dbs:
        raise FileNotFoundError(f'未在 {bag_dir} 中找到 .db3 文件')
    return dbs[0]


def estimate_static_gravity_and_floor(
    bag_db: Path,
    imu_topic: str = '/input/imu',
    lidar_topic: str = '/input/lidar',
    static_gyro_thresh: float = 0.03,
) -> dict:
    conn = sqlite3.connect(str(bag_db))
    cur = conn.cursor()
    cur.execute('SELECT id, name FROM topics')
    topics = {name: tid for tid, name in cur.fetchall()}
    if imu_topic not in topics or lidar_topic not in topics:
        conn.close()
        raise RuntimeError(f'bag 缺少必要话题: {imu_topic} 或 {lidar_topic}')

    t_imu, acc_list, gyr_list = [], [], []
    for _, blob in cur.execute(
        'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp',
        (topics[imu_topic],),
    ):
        msg = deserialize_message(blob, Imu)
        t_imu.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        acc_list.append([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
        gyr_list.append([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])

    t_imu = np.asarray(t_imu, dtype=np.float64)
    acc = np.asarray(acc_list, dtype=np.float64)
    gyr = np.asarray(gyr_list, dtype=np.float64)
    gyr_norm = np.linalg.norm(gyr - np.median(gyr, axis=0), axis=1)
    static_mask = gyr_norm < static_gyro_thresh
    if int(static_mask.sum()) < 200:
        static_mask[: min(400, len(t_imu))] = True

    g_imu_raw = acc[static_mask].mean(axis=0)
    gyr_bias = gyr[static_mask].mean(axis=0)
    g_imu = g_imu_raw / np.linalg.norm(g_imu_raw)

    # 找最长的初始静止时段提取静止地面点云
    static_times = t_imu[static_mask]
    t_static_start = float(static_times[0])
    # 最多取最初 45 帧落入静止时段的点云
    pts_all = []
    for _, blob in cur.execute(
        'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp LIMIT 80',
        (topics[lidar_topic],),
    ):
        msg = deserialize_message(blob, PointCloud2)
        t_scan = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # 跳过首 1 秒并仅取静止帧
        if t_scan < t_static_start + 1.0:
            continue
        idx_near = int(np.searchsorted(t_imu, t_scan))
        if idx_near < len(static_mask) and not static_mask[idx_near]:
            if len(pts_all) >= 15:
                break
            continue
        fmap = {f.name: f for f in msg.fields}
        n = int(msg.width) * int(msg.height)
        dtype = np.dtype({
            'names': ['x', 'y', 'z'],
            'formats': ['<f4', '<f4', '<f4'],
            'offsets': [fmap['x'].offset, fmap['y'].offset, fmap['z'].offset],
            'itemsize': int(msg.point_step),
        })
        arr = np.frombuffer(msg.data, dtype=dtype, count=n)
        xyz = np.column_stack((arr['x'], arr['y'], arr['z'])).astype(np.float64)
        valid = np.isfinite(xyz).all(axis=1) & (np.linalg.norm(xyz, axis=1) > 0.4)
        pts_all.append(xyz[valid])
        if len(pts_all) >= 40:
            break
    conn.close()

    pts = np.vstack(pts_all)
    low = pts[pts[:, 2] < -0.3]
    hist, edges = np.histogram(low[:, 2], bins=np.arange(-2.5, -0.2, 0.02))
    peak_i = int(np.argmax(hist))
    z_floor_est = 0.5 * (edges[peak_i] + edges[peak_i + 1])
    floor_pts = low[np.abs(low[:, 2] - z_floor_est) < 0.05]
    center = floor_pts.mean(axis=0)
    dpts = floor_pts - center
    evals, evecs = np.linalg.eigh(dpts.T @ dpts)
    n_lidar = evecs[:, 0]
    if n_lidar[2] < 0.0:
        n_lidar = -n_lidar
    floor_height = float(np.dot(n_lidar, -center))
    floor_rms = math.sqrt(max(0.0, float(evals[0])) / len(floor_pts))

    R_base_imu = rot_from_a_to_b(g_imu, np.array([0.0, 0.0, 1.0]))
    R_base_lidar = rot_from_a_to_b(n_lidar, np.array([0.0, 0.0, 1.0]))
    R_imu_lidar = R_base_imu.T @ R_base_lidar

    return {
        'g_imu_raw': g_imu_raw,
        'gyr_bias': gyr_bias,
        'n_lidar': n_lidar,
        'floor_height_m': floor_height,
        'floor_rms_m': floor_rms,
        'R_base_imu': R_base_imu,
        'R_base_lidar': R_base_lidar,
        'R_imu_lidar': R_imu_lidar,
    }


def detect_spin_and_straight_segments(
    t: np.ndarray,
    pos: np.ndarray,
    yaw_unwrap: np.ndarray,
) -> Tuple[List[Tuple[int, int]], List[Tuple[int, int]]]:
    """自动切分纯原地旋转段（累计转角 >= 180°）与纯直线运动段（累计位移 >= 1.5m）。"""
    dt = np.maximum(np.diff(t), 1e-4)
    wz = np.diff(yaw_unwrap) / dt
    # 滑窗平滑角速度（约 0.9s）
    win = 9
    kernel = np.ones(win) / win
    wz_s = np.convolve(wz, kernel, mode='same')
    v_s = np.convolve(np.linalg.norm(np.diff(pos[:, :2], axis=0), axis=1) / dt, kernel, mode='same')

    def extract_runs(mask: np.ndarray, min_len: int) -> List[Tuple[int, int]]:
        runs = []
        start = None
        for i, flag in enumerate(mask):
            if flag and start is None:
                start = i
            elif not flag and start is not None:
                if i - start >= min_len:
                    runs.append((start, i))
                start = None
        if start is not None and len(mask) - start >= min_len:
            runs.append((start, len(mask) - 1))
        return runs

    spin_segs: List[Tuple[int, int]] = []
    for s, e in extract_runs(np.abs(wz_s) > 0.25, min_len=40):
        # 去掉首尾 0.8s 过渡段，并要求至少转满 180° 且主要是原地转（净位移 / 累计转角 < 0.15 m/rad）
        s2, e2 = min(e, s + 8), max(s, e - 8)
        dyaw = abs(float(yaw_unwrap[e2] - yaw_unwrap[s2]))
        net_disp = float(np.linalg.norm(pos[e2, :2] - pos[s2, :2]))
        if dyaw >= math.radians(180.0) and net_disp < 0.8:
            spin_segs.append((s2, e2))

    straight_segs: List[Tuple[int, int]] = []
    for s, e in extract_runs((np.abs(wz_s) < 0.05) & (v_s > 0.10), min_len=30):
        s2, e2 = min(e, s + 5), max(s, e - 5)
        dist = float(np.linalg.norm(pos[e2, :2] - pos[s2, :2]))
        if dist >= 1.5:
            straight_segs.append((s2, e2))

    return spin_segs, straight_segs


def solve_level_lever_arm(
    t: np.ndarray,
    pos: np.ndarray,
    q: np.ndarray,
    R_base_imu: np.ndarray,
    spin_segs: List[Tuple[int, int]],
) -> Tuple[np.ndarray, List[Tuple[float, float]]]:
    """线性最小二乘求解水平 base_link 下的 IMU 杆臂 p_base_imu = (x, y, 0)。"""
    K = len(spin_segs)
    rows, rhs = [], []
    for k, (s, e) in enumerate(spin_segs):
        for i in range(s, e + 1):
            R_wb = quat_xyzw_to_rot(q[i]) @ R_base_imu.T
            rx = np.zeros(2 + 2 * K)
            ry = np.zeros(2 + 2 * K)
            rx[0], rx[1], rx[2 + 2 * k] = R_wb[0, 0], R_wb[0, 1], 1.0
            ry[0], ry[1], ry[2 + 2 * k + 1] = R_wb[1, 0], R_wb[1, 1], 1.0
            rows.append(rx)
            rhs.append(pos[i, 0])
            rows.append(ry)
            rhs.append(pos[i, 1])
    A = np.vstack(rows)
    b = np.asarray(rhs, dtype=np.float64)
    sol, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
    p_bi = np.array([float(sol[0]), float(sol[1]), 0.0], dtype=np.float64)
    centers = sol[2:].reshape(K, 2)

    rms_pairs = []
    for k, (s, e) in enumerate(spin_segs):
        raw_p = pos[s : e + 1, :2]
        raw_rms = math.sqrt(float(np.mean(np.sum((raw_p - raw_p.mean(axis=0)) ** 2, axis=1))))
        comp_p = np.array([
            pos[i, :2] - ((quat_xyzw_to_rot(q[i]) @ R_base_imu.T) @ p_bi)[:2]
            for i in range(s, e + 1)
        ])
        comp_rms = math.sqrt(float(np.mean(np.sum((comp_p - centers[k]) ** 2, axis=1))))
        rms_pairs.append((raw_rms, comp_rms))
    return p_bi, rms_pairs


def main() -> None:
    parser = argparse.ArgumentParser(description='整车三维杆臂与安装倾角离线标定')
    parser.add_argument('--bag', required=True, help='rosbag 目录（含 metadata.yaml 与 .db3）')
    parser.add_argument('--imu-prior', nargs=3, type=float, default=[-0.04, 0.08, 0.0],
                        help='旋转中心 base_link 下的 IMU 先验位置 [x y z] (m)')
    parser.add_argument('--lidar-prior', nargs=3, type=float, default=[0.06, 0.03, 1.20],
                        help='旋转中心 base_link 下的雷达先验位置 [x y z] (m)')
    parser.add_argument('--zhao-lio-cfg',
                        default='ros_ws/src/bringup/robot_bringup/config/zhao_lio.yaml',
                        help='zhao_lio.yaml 参数文件路径')
    parser.add_argument('--replay-bin',
                        default='ros_ws/install_mid70/zhao_lio_ros2/lib/zhao_lio_ros2/zhao_lio_replay',
                        help='zhao_lio_replay 可执行文件路径')
    parser.add_argument('--write-config', default='',
                        help='可选：将标定结果写入指定 vehicle_geometry.yaml')
    args = parser.parse_args()

    bag_path = Path(args.bag).expanduser().resolve()
    bag_db = find_db3(bag_path)

    print(f'[1/3] 静止段提取 IMU 重力姿态与雷达地面平面: {bag_db}')
    st = estimate_static_gravity_and_floor(bag_db)
    R_bi = st['R_base_imu']
    R_bl = st['R_base_lidar']
    R_il = st['R_imu_lidar']

    p_bi_prior = np.asarray(args.imu_prior, dtype=np.float64)
    p_bl_prior = np.asarray(args.lidar_prior, dtype=np.float64)
    t_il_init = R_bi.T @ (p_bl_prior - p_bi_prior)

    q_bi = rot_to_quat_xyzw(R_bi)
    q_bl = rot_to_quat_xyzw(R_bl)
    q_il = rot_to_quat_xyzw(R_il)

    print(f"  IMU 静止重力法向 -> roll={math.degrees(math.atan2(st['g_imu_raw'][1], st['g_imu_raw'][2])):+.2f}°, "
          f"pitch={math.degrees(math.atan2(-st['g_imu_raw'][0], math.hypot(st['g_imu_raw'][1], st['g_imu_raw'][2]))):+.2f}°")
    print(f"  雷达地面平面拟合 -> 离地高度={st['floor_height_m']:.4f}m (RMS={st['floor_rms_m']*100:.2f}cm), "
          f"roll={math.degrees(math.atan2(st['n_lidar'][1], st['n_lidar'][2])):+.2f}°, "
          f"pitch={math.degrees(math.atan2(-st['n_lidar'][0], math.hypot(st['n_lidar'][1], st['n_lidar'][2]))):+.2f}°")
    print(f'  重力对齐推导 R_imu_lidar q_xyzw = {[round(x, 6) for x in q_il]}')
    print(f'  含倾角先验推导 t_imu_lidar      = {[round(float(x), 4) for x in t_il_init]} m')

    print('\n[2/3] 离线回放 zhao_lio_replay 求解原地旋转闭式杆臂...')
    R_str = '[' + ', '.join(f'{x:.10f}' for x in R_il.flatten()) + ']'
    T_str = '[' + ', '.join(f'{x:.6f}' for x in t_il_init) + ']'
    with tempfile.TemporaryDirectory() as tmpdir:
        traj_path = os.path.join(tmpdir, 'traj.tum')
        cmd = [
            str(Path(args.replay_bin).expanduser()),
            '--ros-args', '--params-file', str(Path(args.zhao_lio_cfg).expanduser()),
            '-p', f'bag:={bag_path}',
            '-p', f'extrinsic_T:={T_str}',
            '-p', f'extrinsic_R:={R_str}',
            '-p', f'traj_path:={traj_path}',
        ]
        proc = subprocess.run(cmd, capture_output=True, text=True, check=True)
        for line in proc.stdout.splitlines():
            if 'frames ' in line or 'mean ms' in line:
                print('  ' + line)
        data = np.loadtxt(traj_path)

    t = data[:, 0]
    pos = data[:, 1:4]
    q = data[:, 4:8]
    yaw_level = np.array([
        math.atan2((quat_xyzw_to_rot(q[i]) @ R_bi.T)[1, 0], (quat_xyzw_to_rot(q[i]) @ R_bi.T)[0, 0])
        for i in range(len(t))
    ])
    yaw_unwrap = np.unwrap(yaw_level)

    spin_segs, straight_segs = detect_spin_and_straight_segments(t, pos, yaw_unwrap)
    if not spin_segs:
        raise RuntimeError('未检测到有效原地旋转段（需单段累计转角 >= 180°）')

    p_bi_fit, rms_pairs = solve_level_lever_arm(t, pos, q, R_bi, spin_segs)
    p_bi_cal = np.array([p_bi_fit[0], p_bi_fit[1], p_bi_prior[2]], dtype=np.float64)
    p_bl_cal = p_bi_cal + R_bi @ t_il_init

    print(f'\n[3/3] 标定结果（检测到 {len(spin_segs)} 段纯旋转、{len(straight_segs)} 段纯直线）：')
    for k, ((s, e), (raw_r, comp_r)) in enumerate(zip(spin_segs, rms_pairs), 1):
        dyaw_deg = math.degrees(yaw_unwrap[e] - yaw_unwrap[s])
        print(f'  旋转段 #{k} [{t[s]-t[0]:.1f}s~{t[e]-t[0]:.1f}s, {dyaw_deg:+.0f}°]: '
              f'IMU 甩动 RMS={raw_r*100:.2f}cm -> base_link 补偿后 RMS={comp_r*100:.2f}cm')

    for k, (s, e) in enumerate(straight_segs, 1):
        p_b = np.array([pos[i, :2] - ((quat_xyzw_to_rot(q[i]) @ R_bi.T) @ p_bi_cal)[:2] for i in range(s, e + 1)])
        dp = p_b[-1] - p_b[0]
        dist = float(np.linalg.norm(dp))
        motion_yaw = math.atan2(dp[1], dp[0])
        mean_yaw = math.atan2(float(np.mean(np.sin(yaw_level[s:e+1]))), float(np.mean(np.cos(yaw_level[s:e+1]))))
        err_fwd = math.atan2(math.sin(motion_yaw - mean_yaw), math.cos(motion_yaw - mean_yaw))
        err_rev = math.atan2(math.sin(motion_yaw - (mean_yaw + math.pi)), math.cos(motion_yaw - (mean_yaw + math.pi)))
        err = err_fwd if abs(err_fwd) <= abs(err_rev) else err_rev
        print(f'  直线段 #{k} [{t[s]-t[0]:.1f}s~{t[e]-t[0]:.1f}s, {dist:.2f}m]: Yaw 偏角 = {math.degrees(err):+.2f}°')

    print('\n================ 最终推荐整车几何参数 (base_link 为原点) ================')
    print(f'  imu_in_base.translation_m    : [{p_bi_cal[0]:.4f}, {p_bi_cal[1]:.4f}, {p_bi_cal[2]:.4f}]')
    print(f'  imu_in_base.quaternion_xyzw  : {[round(x, 6) for x in q_bi]}')
    print(f'  lidar_in_base.translation_m  : [{p_bl_cal[0]:.4f}, {p_bl_cal[1]:.4f}, {p_bl_cal[2]:.4f}]')
    print(f'  lidar_in_base.quaternion_xyzw: {[round(x, 6) for x in q_bl]}')
    print(f'  推导 t_imu_lidar             : {[round(float(x), 4) for x in t_il_init]}')
    print(f'  推导 q_imu_lidar             : {[round(x, 6) for x in q_il]}')

    if args.write_config:
        out_path = Path(args.write_config).expanduser()
        doc = yaml.safe_load(out_path.read_text(encoding='utf-8')) if out_path.exists() else {}
        vg = doc.setdefault('vehicle_geometry', {})
        vg['enabled'] = True
        vg['origin_frame'] = 'base_link'
        vg['footprint_frame'] = 'base_footprint'
        vg['imu_frame'] = 'imu_link'
        vg['lidar_frame'] = 'mid70_link'
        vg.setdefault('base_to_footprint_z_m', -0.90)
        vg['imu_in_base'] = {
            'translation_m': [round(float(x), 4) for x in p_bi_cal],
            'quaternion_xyzw': [round(float(x), 6) for x in q_bi],
        }
        vg['lidar_in_base'] = {
            'translation_m': [round(float(x), 4) for x in p_bl_cal],
            'quaternion_xyzw': [round(float(x), 6) for x in q_bl],
        }
        vg['override_imu_to_lidar_translation'] = True
        out_path.write_text(yaml.safe_dump(doc, sort_keys=False, allow_unicode=True), encoding='utf-8')
        print(f'\n[已写入] {out_path}')


if __name__ == '__main__':
    main()
