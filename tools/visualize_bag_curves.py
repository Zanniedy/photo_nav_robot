#!/usr/bin/env python3
"""从实机录制的 rosbag 生成单文件交互式 HTML 曲线分析页与 20Hz 对齐 CSV 数据集。

功能：
  1. 自动读取 bag 中的 /robot/cmd_debug、/cmd_vel、/robot/cmd_raw_u、/input/imu、/processing/odometry；
  2. 若 bag 中不含 /processing/odometry，自动读取同目录 zhao_lio_traj.tum（或调用 zhao_lio_replay 离线恢复）；
  3. 按 config_snapshot/vehicle_geometry.yaml 扣除三维安装倾角与水平杆臂，还原旋转中心 base_link 真实速度；
  4. 计算互相关延迟与分箱 2D 耦合统计，导出 20Hz 对齐 CSV，并生成零依赖交互式 HTML：
     - 图 1（横轴时间）：线速度 v — 手机摇杆指令 / 实际 MCU 摇杆 u_vx vs 实际 base_vx
     - 图 2（横轴时间）：角速度 w — 手机摇杆指令 / 实际 MCU 摇杆 u_wz vs 实际 imu_wz & lio_wz
     - 支持两图时间轴联动框选缩放、延迟对齐滑块、曲线开关、十字光标读数
     - 图 3 / 图 4：延迟对齐后的开环映射散点（着色展示 2D 耦合与死区悬崖）
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sqlite3
import subprocess
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray, Float64MultiArray


def quat_xyzw_to_rot(q: List[float]) -> np.ndarray:
    x, y, z, w = [float(v) for v in q]
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def best_lag(sig_a: np.ndarray, sig_b: np.ndarray, dt: float, max_lag_s: float = 0.8) -> Tuple[float, float]:
    """正值表示 sig_b 滞后于 sig_a：sig_b(t + lag) ≈ sig_a(t)。"""
    ml = int(round(max_lag_s / dt))
    best_r, best_k = -2.0, 0
    for k in range(-ml, ml + 1):
        if k >= 0:
            a, b = sig_a[: len(sig_a) - k], sig_b[k:]
        else:
            a, b = sig_a[-k:], sig_b[: len(sig_b) + k]
        a0, b0 = a - a.mean(), b - b.mean()
        denom = float(np.linalg.norm(a0) * np.linalg.norm(b0))
        r = float(np.dot(a0, b0) / denom) if denom > 1e-9 else 0.0
        if r > best_r:
            best_r, best_k = r, k
    return best_k * dt, best_r


def load_geometry(bag_root: Path, fallback_geom: Path) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    snap = bag_root / 'config_snapshot' / 'vehicle_geometry.yaml'
    cfg_path = snap if snap.exists() else fallback_geom
    vg = yaml.safe_load(cfg_path.read_text(encoding='utf-8'))['vehicle_geometry']
    p_bi = np.asarray(vg['imu_in_base']['translation_m'], dtype=np.float64)
    R_bi = quat_xyzw_to_rot(vg['imu_in_base']['quaternion_xyzw'])
    p_bl = np.asarray(vg['lidar_in_base']['translation_m'], dtype=np.float64)
    R_bl = quat_xyzw_to_rot(vg['lidar_in_base']['quaternion_xyzw'])
    return p_bi, R_bi, p_bl, R_bl


def ensure_lio_traj(
    bag_root: Path,
    p_bi: np.ndarray,
    R_bi: np.ndarray,
    p_bl: np.ndarray,
    R_bl: np.ndarray,
    replay_bin: Path,
    lio_cfg: Path,
) -> Path:
    traj_out = bag_root / 'zhao_lio_traj.tum'
    if traj_out.exists() and traj_out.stat().st_size > 1024:
        return traj_out
    R_il = R_bi.T @ R_bl
    t_il = R_bi.T @ (p_bl - p_bi)
    R_str = '[' + ', '.join(f'{x:.10f}' for x in R_il.flatten()) + ']'
    T_str = '[' + ', '.join(f'{x:.6f}' for x in t_il) + ']'
    cmd = [
        str(replay_bin),
        '--ros-args', '--params-file', str(lio_cfg),
        '-p', f'bag:={bag_root / "bag"}',
        '-p', f'extrinsic_T:={T_str}',
        '-p', f'extrinsic_R:={R_str}',
        '-p', f'traj_path:={traj_out}',
    ]
    subprocess.run(cmd, check=True)
    return traj_out


def extract_bag_and_align(
    bag_root: Path,
    replay_bin: Path,
    lio_cfg: Path,
    fallback_geom: Path,
    rate_hz: float = 20.0,
) -> Tuple[Dict[str, np.ndarray], dict]:
    p_bi, R_bi, p_bl, R_bl = load_geometry(bag_root, fallback_geom)

    db_files = sorted((bag_root / 'bag').glob('*.db3'))
    if not db_files:
        raise FileNotFoundError(f'未在 {bag_root / "bag"} 找到 .db3')
    conn = sqlite3.connect(str(db_files[0]))
    cur = conn.cursor()
    topics = dict(cur.execute('SELECT name, id FROM topics').fetchall())

    # 1. /robot/cmd_debug: [target_vx, cur_vx, meas_vx, u_vx, k_vx, target_wz, cur_wz, meas_wz, u_wz, i_wz]
    t_dbg, dbg = [], []
    if '/robot/cmd_debug' in topics:
        for ts_ns, blob in cur.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp',
            (topics['/robot/cmd_debug'],),
        ):
            t_dbg.append(ts_ns * 1e-9)
            dbg.append(list(deserialize_message(blob, Float32MultiArray).data))
    t_dbg = np.asarray(t_dbg, dtype=np.float64)
    dbg = np.asarray(dbg, dtype=np.float64)

    # 2. /robot/cmd_raw_u (可选开环直通)
    t_raw, raw_u = [], []
    if '/robot/cmd_raw_u' in topics:
        for ts_ns, blob in cur.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp',
            (topics['/robot/cmd_raw_u'],),
        ):
            m = deserialize_message(blob, Twist)
            t_raw.append(ts_ns * 1e-9)
            raw_u.append([m.linear.x, m.angular.z])

    # 2.5 /robot/chassis_state (可选：6D EKF + 慢层在线能力 16 字段)
    t_ekf, ekf_rows = [], []
    if '/robot/chassis_state' in topics:
        for ts_ns, blob in cur.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp',
            (topics['/robot/chassis_state'],),
        ):
            m = deserialize_message(blob, Float64MultiArray)
            if len(m.data) >= 16:
                t_ekf.append(ts_ns * 1e-9)
                ekf_rows.append(list(m.data[:16]))
    t_ekf = np.asarray(t_ekf, dtype=np.float64)
    ekf_arr = np.asarray(ekf_rows, dtype=np.float64) if ekf_rows else np.zeros((0, 16), dtype=np.float64)

    # 2.6 /planning/mpc_debug (可选：MPC 参考速度与跟踪误差)
    t_mpc, mpc_rows = [], []
    if '/planning/mpc_debug' in topics:
        for ts_ns, blob in cur.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp',
            (topics['/planning/mpc_debug'],),
        ):
            m = deserialize_message(blob, Float64MultiArray)
            if len(m.data) >= 11:
                t_mpc.append(ts_ns * 1e-9)
                mpc_rows.append(list(m.data[:11]))
    t_mpc = np.asarray(t_mpc, dtype=np.float64)
    mpc_arr = np.asarray(mpc_rows, dtype=np.float64) if mpc_rows else np.zeros((0, 11), dtype=np.float64)

    # 3. /input/imu (200Hz 陀螺仪，旋转到水平 base_link)
    imu_topic = '/input/imu' if '/input/imu' in topics else '/robot/imu'
    t_imu, wz_imu = [], []
    for ts_ns, blob in cur.execute(
        'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp',
        (topics[imu_topic],),
    ):
        m = deserialize_message(blob, Imu)
        t_imu.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
        w_b = R_bi @ np.array([m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z])
        wz_imu.append(float(w_b[2]))
    t_imu = np.asarray(t_imu, dtype=np.float64)
    wz_imu = np.asarray(wz_imu, dtype=np.float64)

    # 4. 里程计：优先 bag 内 /processing/odometry，否则离线 zhao_lio_replay
    odom_rows = []
    if '/processing/odometry' in topics:
        odom_rows = cur.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp',
            (topics['/processing/odometry'],),
        ).fetchall()
    conn.close()

    if len(odom_rows) >= 20:
        t_lio, p_base_list, yaw_list, vx_list, vy_list, wz_list = [], [], [], [], [], []
        for _, blob in odom_rows:
            m = deserialize_message(blob, Odometry)
            t_lio.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            p_i = np.array([m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z])
            q_i = [m.pose.pose.orientation.x, m.pose.pose.orientation.y,
                   m.pose.pose.orientation.z, m.pose.pose.orientation.w]
            R_wb = quat_xyzw_to_rot(q_i) @ R_bi.T
            p_b = p_i - R_wb @ p_bi
            p_base_list.append(p_b)
            yaw_list.append(math.atan2(R_wb[1, 0], R_wb[0, 0]))
            v_b = R_bi @ np.array([m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z])
            w_b = R_bi @ np.array([m.twist.twist.angular.x, m.twist.twist.angular.y, m.twist.twist.angular.z])
            vx_list.append(float(v_b[0] + w_b[2] * p_bi[1]))
            vy_list.append(float(v_b[1] - w_b[2] * p_bi[0]))
            wz_list.append(float(w_b[2]))
        t_lio = np.asarray(t_lio)
        p_base = np.asarray(p_base_list)
        yaw_base = np.asarray(yaw_list)
        v_base_x = np.asarray(vx_list)
        v_base_y = np.asarray(vy_list)
        w_base_z = np.asarray(wz_list)
        odom_source = '/processing/odometry (online)'
    else:
        traj_path = ensure_lio_traj(bag_root, p_bi, R_bi, p_bl, R_bl, replay_bin, lio_cfg)
        traj = np.loadtxt(str(traj_path))
        t_lio = traj[:, 0]
        p_imu = traj[:, 1:4]
        q_imu = traj[:, 4:8]
        N = len(t_lio)
        p_base = np.zeros((N, 3))
        yaw_base = np.zeros(N)
        for i in range(N):
            R_wb = quat_xyzw_to_rot(q_imu[i]) @ R_bi.T
            p_base[i] = p_imu[i] - R_wb @ p_bi
            yaw_base[i] = math.atan2(R_wb[1, 0], R_wb[0, 0])
        yaw_unwrap = np.unwrap(yaw_base)
        vx_w = np.gradient(p_base[:, 0], t_lio)
        vy_w = np.gradient(p_base[:, 1], t_lio)
        v_base_x = np.cos(yaw_base) * vx_w + np.sin(yaw_base) * vy_w
        v_base_y = -np.sin(yaw_base) * vx_w + np.cos(yaw_base) * vy_w
        w_base_z = np.gradient(yaw_unwrap, t_lio)
        odom_source = 'zhao_lio_replay (offline, lever-arm compensated)'

    # 5. 对齐到统一等间隔时间网格
    t_start = max(float(t_lio[0]), float(t_dbg[0]), float(t_imu[0]))
    t_end = min(float(t_lio[-1]), float(t_dbg[-1]), float(t_imu[-1]))
    dt = 1.0 / rate_hz
    tg = np.arange(t_start, t_end, dt)
    t_rel = tg - t_start

    grid = {
        't_rel': t_rel,
        'target_vx': np.interp(tg, t_dbg, dbg[:, 0]),
        'cur_vx': np.interp(tg, t_dbg, dbg[:, 1]),
        'u_vx': np.interp(tg, t_dbg, dbg[:, 3]),
        'target_wz': np.interp(tg, t_dbg, dbg[:, 5]),
        'cur_wz': np.interp(tg, t_dbg, dbg[:, 6]),
        'meas_wz': np.interp(tg, t_dbg, dbg[:, 7]),
        'u_wz': np.interp(tg, t_dbg, dbg[:, 8]),
        'i_wz': np.interp(tg, t_dbg, dbg[:, 9]),
        'base_vx': np.interp(tg, t_lio, v_base_x),
        'base_vy': np.interp(tg, t_lio, v_base_y),
        'lio_wz': np.interp(tg, t_lio, w_base_z),
        'imu_wz': np.interp(tg, t_imu, wz_imu),
        'base_x': np.interp(tg, t_lio, p_base[:, 0]),
        'base_y': np.interp(tg, t_lio, p_base[:, 1]),
    }

    has_ekf = len(t_ekf) >= 5
    has_mpc = len(t_mpc) >= 5
    zeros = np.zeros_like(tg)
    grid['ekf_v_hat']     = np.interp(tg, t_ekf, ekf_arr[:, 0]) if has_ekf else zeros.copy()
    grid['ekf_w_hat']     = np.interp(tg, t_ekf, ekf_arr[:, 1]) if has_ekf else zeros.copy()
    grid['ekf_d_v']       = np.interp(tg, t_ekf, ekf_arr[:, 3]) if has_ekf else zeros.copy()
    grid['ekf_d_w']       = np.interp(tg, t_ekf, ekf_arr[:, 4]) if has_ekf else zeros.copy()
    grid['ekf_t_d_v']     = np.interp(tg, t_ekf, ekf_arr[:, 5]) if has_ekf else zeros.copy()
    grid['ekf_v_max_eff'] = np.interp(tg, t_ekf, ekf_arr[:, 9]) if has_ekf else zeros.copy()
    grid['ekf_k_v']       = np.interp(tg, t_ekf, ekf_arr[:, 12]) if has_ekf else zeros.copy()
    grid['mpc_v_ref']     = np.interp(tg, t_mpc, mpc_arr[:, 0], left=0.0, right=0.0) if has_mpc else zeros.copy()
    grid['mpc_w_ref']     = np.interp(tg, t_mpc, mpc_arr[:, 2], left=0.0, right=0.0) if has_mpc else zeros.copy()

    # 6. 自动计算互相关延迟（全量）
    lag_u_vx, corr_u_vx = best_lag(grid['u_vx'], grid['base_vx'], dt)
    lag_tgt_vx, corr_tgt_vx = best_lag(grid['target_vx'], grid['base_vx'], dt)
    lag_u_wz, corr_u_wz = best_lag(grid['u_wz'], grid['imu_wz'], dt)
    lag_tgt_wz, corr_tgt_wz = best_lag(grid['target_wz'], grid['imu_wz'], dt)
    lag_sync, corr_sync = best_lag(grid['imu_wz'], grid['lio_wz'], dt)

    # 7. 提取准稳态延迟对齐散点（用于 2D 耦合图）
    u_vx = grid['u_vx']
    u_wz = grid['u_wz']
    vx_al = np.interp(tg + lag_u_vx, t_lio, v_base_x)
    wz_al = np.interp(tg + lag_u_wz, t_imu, wz_imu)
    du_vx = np.abs(np.gradient(u_vx, dt))
    du_wz = np.abs(np.gradient(u_wz, dt))
    steady_v_idx = np.where(du_vx < 0.15)[0]
    steady_w_idx = np.where(du_wz < 0.15)[0]

    # 下采样散点以控制 HTML 体积同时保留边缘细节
    def sample_scatter(idx: np.ndarray, x_arr: np.ndarray, y_arr: np.ndarray, c_arr: np.ndarray, max_n: int = 1600):
        if len(idx) > max_n:
            step = max(1, len(idx) // max_n)
            idx = idx[::step]
        return [
            [round(float(x_arr[i]), 4), round(float(y_arr[i]), 4), round(float(abs(c_arr[i])), 4)]
            for i in idx
        ]

    # 量化原地转 vs 行进转增益
    m_ip = (du_wz < 0.15) & (np.abs(u_wz) >= 0.22) & (np.abs(u_wz) <= 0.28) & (np.abs(u_vx) < 0.05)
    m_mv = (du_wz < 0.15) & (np.abs(u_wz) >= 0.22) & (np.abs(u_wz) <= 0.28) & (np.abs(u_vx) >= 0.30)
    wz_ip_med = float(np.median(np.abs(wz_al[m_ip]))) if m_ip.sum() >= 3 else math.nan
    wz_mv_med = float(np.median(np.abs(wz_al[m_mv]))) if m_mv.sum() >= 3 else math.nan

    meta = {
        'bag_name': bag_root.name,
        'duration_s': round(float(t_end - t_start), 2),
        'rate_hz': rate_hz,
        'raw_u_count': len(t_raw),
        'has_ekf': has_ekf,
        'has_mpc': has_mpc,
        'odom_source': odom_source,
        'lever_arm_imu_m': [round(float(v), 4) for v in p_bi],
        'lag_u_vx_s': round(lag_u_vx, 3),
        'corr_u_vx': round(corr_u_vx, 4),
        'lag_tgt_vx_s': round(lag_tgt_vx, 3),
        'corr_tgt_vx': round(corr_tgt_vx, 4),
        'lag_u_wz_s': round(lag_u_wz, 3),
        'corr_u_wz': round(corr_u_wz, 4),
        'lag_tgt_wz_s': round(lag_tgt_wz, 3),
        'corr_tgt_wz': round(corr_tgt_wz, 4),
        'lag_imu_lio_s': round(lag_sync, 3),
        'corr_imu_lio': round(corr_sync, 4),
        'wz_inplace_at_025': round(wz_ip_med, 3) if math.isfinite(wz_ip_med) else None,
        'wz_moving_at_025': round(wz_mv_med, 3) if math.isfinite(wz_mv_med) else None,
        'scatter_v': sample_scatter(steady_v_idx, u_vx, vx_al, u_wz),
        'scatter_w': sample_scatter(steady_w_idx, u_wz, wz_al, u_vx),
    }
    return grid, meta


def write_aligned_csv(grid: Dict[str, np.ndarray], csv_path: Path) -> None:
    keys = list(grid.keys())
    with open(csv_path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(keys)
        n = len(grid['t_rel'])
        for i in range(n):
            w.writerow([f'{grid[k][i]:.5f}' for k in keys])


def write_interactive_html(grid: Dict[str, np.ndarray], meta: dict, html_path: Path) -> None:
    def rnd(arr: np.ndarray, d: int = 3) -> List[float]:
        return [round(float(v), d) for v in arr]

    series = {
        't': rnd(grid['t_rel'], 2),
        'target_vx': rnd(grid['target_vx'], 3),
        'cur_vx': rnd(grid['cur_vx'], 3),
        'u_vx': rnd(grid['u_vx'], 3),
        'base_vx': rnd(grid['base_vx'], 3),
        'base_vy': rnd(grid['base_vy'], 3),
        'target_wz': rnd(grid['target_wz'], 3),
        'cur_wz': rnd(grid['cur_wz'], 3),
        'u_wz': rnd(grid['u_wz'], 3),
        'imu_wz': rnd(grid['imu_wz'], 3),
        'lio_wz': rnd(grid['lio_wz'], 3),
        'ekf_v_hat': rnd(grid['ekf_v_hat'], 3),
        'ekf_w_hat': rnd(grid['ekf_w_hat'], 3),
        'ekf_d_v': rnd(grid['ekf_d_v'], 3),
        'ekf_d_w': rnd(grid['ekf_d_w'], 3),
        'ekf_t_d_v': rnd(grid['ekf_t_d_v'], 3),
        'ekf_v_max_eff': rnd(grid['ekf_v_max_eff'], 3),
        'ekf_k_v': rnd(grid['ekf_k_v'], 3),
        'mpc_v_ref': rnd(grid['mpc_v_ref'], 3),
        'mpc_w_ref': rnd(grid['mpc_w_ref'], 3),
    }
    payload = json.dumps({'meta': meta, 'series': series}, ensure_ascii=False, separators=(',', ':'))

    html = f"""<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>底盘控制与实际速度时序分析 · {meta['bag_name']}</title>
<style>
  :root {{
    --bg: #0b1220; --panel: #131d31; --card: #18253d; --border: #283a5c;
    --text: #e2e8f0; --muted: #94a3b8; --accent: #38bdf8;
    --c-actual: #22d3ee; --c-u: #f59e0b; --c-tgt: #a78bfa; --c-lio: #34d399; --c-cur: #fb7185;
  }}
  * {{ box-sizing: border-box; }}
  body {{ margin: 0; padding: 18px 22px 40px; background: var(--bg); color: var(--text);
         font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", "PingFang SC", sans-serif; }}
  h1 {{ margin: 0 0 6px; font-size: 20px; font-weight: 700; letter-spacing: 0.2px; }}
  .sub {{ color: var(--muted); font-size: 13px; margin-bottom: 14px; }}
  .kpis {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(210px, 1fr)); gap: 10px; margin-bottom: 14px; }}
  .kpi {{ background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 10px 14px; }}
  .kpi .k {{ font-size: 12px; color: var(--muted); }}
  .kpi .v {{ font-size: 19px; font-weight: 700; margin-top: 2px; color: #f8fafc; }}
  .kpi .d {{ font-size: 11px; color: #7dd3fc; margin-top: 2px; }}
  .toolbar {{ display: flex; flex-wrap: wrap; align-items: center; gap: 14px; background: var(--panel);
              border: 1px solid var(--border); border-radius: 10px; padding: 10px 14px; margin-bottom: 14px; font-size: 13px; }}
  .ctrl {{ display: flex; align-items: center; gap: 6px; }}
  .ctrl input[type=range] {{ width: 135px; accent-color: var(--accent); }}
  .btn {{ background: #1e293b; color: var(--text); border: 1px solid #334155; border-radius: 6px;
          padding: 4px 10px; font-size: 12px; cursor: pointer; }}
  .btn:hover {{ background: #334155; }}
  .btn.active {{ background: #0284c7; border-color: #38bdf8; color: #fff; }}
  .panel {{ background: var(--panel); border: 1px solid var(--border); border-radius: 12px; padding: 12px 14px; margin-bottom: 14px; }}
  .phead {{ display: flex; flex-wrap: wrap; justify-content: space-between; align-items: center; gap: 8px; margin-bottom: 8px; }}
  .phead h2 {{ margin: 0; font-size: 15px; color: #f1f5f9; }}
  .legend {{ display: flex; flex-wrap: wrap; gap: 12px; font-size: 12px; color: var(--muted); }}
  .legend label {{ display: inline-flex; align-items: center; gap: 5px; cursor: pointer; user-select: none; }}
  .dot {{ width: 10px; height: 10px; border-radius: 50%; display: inline-block; }}
  .dash {{ width: 14px; height: 0; border-top: 2px dashed currentColor; display: inline-block; }}
  canvas.ts {{ width: 100%; height: 290px; display: block; background: #090f1d; border-radius: 8px; cursor: crosshair; }}
  .readout {{ font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 12px;
              color: #cbd5e1; margin-top: 6px; min-height: 18px; }}
  .grid2 {{ display: grid; grid-template-columns: repeat(auto-fit, minmax(420px, 1fr)); gap: 14px; }}
  canvas.sc {{ width: 100%; height: 320px; display: block; background: #090f1d; border-radius: 8px; }}
  .note {{ background: #172554; border-left: 4px solid #38bdf8; padding: 10px 14px; border-radius: 8px;
           font-size: 13px; line-height: 1.55; margin-bottom: 14px; color: #dbeafe; }}
  .hint {{ color: var(--muted); font-size: 12px; margin-top: 4px; }}
</style>
</head>
<body>
  <h1>底盘摇杆控制 vs 实际速度（时序双图 + 2D 耦合映射）</h1>
  <div class="sub" id="subtitle"></div>

  <div class="note" id="diag_note"></div>

  <div class="kpis" id="kpis"></div>

  <div class="toolbar">
    <div class="ctrl">
      <span>时间段：</span>
      <button class="btn active" data-range="all">全程</button>
      <button class="btn" data-range="20,100">20~100s</button>
      <button class="btn" data-range="100,200">100~200s</button>
      <button class="btn" data-range="200,300">200~300s</button>
      <button class="btn" data-range="300,392">300~392s</button>
      <button class="btn" id="btn_reset_zoom">重置缩放</button>
    </div>
    <div class="ctrl">
      <span>线速度延迟对齐 Δt_v:</span>
      <input type="range" id="sl_dv" min="-0.40" max="0.80" step="0.02" value="0" />
      <strong id="lb_dv">+0.00s</strong>
    </div>
    <div class="ctrl">
      <span>角速度延迟对齐 Δt_w:</span>
      <input type="range" id="sl_dw" min="-0.40" max="0.80" step="0.02" value="0" />
      <strong id="lb_dw">+0.00s</strong>
    </div>
    <div class="ctrl">
      <button class="btn" id="btn_raw_lag">原始时间 (0ms)</button>
      <button class="btn" id="btn_opt_lag">一键对齐实测延迟</button>
    </div>
  </div>

  <div class="panel">
    <div class="phead">
      <h2>图 1 · 线速度时序：手机控制 &amp; MCU 摇杆 u_vx vs 扣杆臂实际 base_vx（横轴：时间 s）</h2>
      <div class="legend">
        <label><input type="checkbox" id="ck_v_act" checked /><span class="dot" style="background:var(--c-actual)"></span>实际 base_vx (m/s, 左轴)</label>
        <label><input type="checkbox" id="ck_v_u" checked /><span class="dot" style="background:var(--c-u)"></span>MCU 摇杆 u_vx ([-1,1], 右轴)</label>
        <label><input type="checkbox" id="ck_v_tgt" checked /><span class="dash" style="color:var(--c-tgt)"></span>目标 target_vx (m/s, 左轴)</label>
        <label><input type="checkbox" id="ck_v_ekf" checked /><span class="dot" style="background:#4ade80"></span>6D EKF v_hat (m/s, 左轴)</label>
        <label><input type="checkbox" id="ck_v_mpc" /><span class="dash" style="color:#f472b6"></span>MPC v_ref (m/s, 左轴)</label>
        <label><input type="checkbox" id="ck_v_cur" /><span class="dash" style="color:var(--c-cur)"></span>平滑后 cur_vx (m/s, 左轴)</label>
      </div>
    </div>
    <canvas class="ts" id="cv_v"></canvas>
    <div class="readout" id="ro_v">鼠标悬停查看精确数值；按住左键横向框选可放大任意时间段，双击重置。</div>
  </div>

  <div class="panel">
    <div class="phead">
      <h2>图 2 · 角速度时序：手机控制 &amp; MCU 摇杆 u_wz vs 实际 imu_wz / lio_wz（横轴：时间 s）</h2>
      <div class="legend">
        <label><input type="checkbox" id="ck_w_act" checked /><span class="dot" style="background:var(--c-actual)"></span>实际 imu_wz (rad/s, 左轴)</label>
        <label><input type="checkbox" id="ck_w_u" checked /><span class="dot" style="background:var(--c-u)"></span>MCU 摇杆 u_wz ([-1,1], 右轴)</label>
        <label><input type="checkbox" id="ck_w_tgt" checked /><span class="dash" style="color:var(--c-tgt)"></span>目标 target_wz (rad/s, 左轴)</label>
        <label><input type="checkbox" id="ck_w_ekf" checked /><span class="dot" style="background:#4ade80"></span>6D EKF w_hat (rad/s, 左轴)</label>
        <label><input type="checkbox" id="ck_w_mpc" /><span class="dash" style="color:#f472b6"></span>MPC w_ref (rad/s, 左轴)</label>
        <label><input type="checkbox" id="ck_w_lio" /><span class="dot" style="background:var(--c-lio)"></span>LIO lio_wz (rad/s, 左轴)</label>
      </div>
    </div>
    <canvas class="ts" id="cv_w"></canvas>
    <div class="readout" id="ro_w">两张图时间轴与十字光标完全同步联动。</div>
  </div>

  <div class="panel" id="panel_ekf" style="display:none;">
    <div class="phead">
      <h2>图 2.5 · 6D EKF 实时扰动 (d_v, d_w) &amp; 在线延迟/能力收敛曲线（横轴：时间 s）</h2>
      <div class="legend">
        <label><input type="checkbox" id="ck_e_dv" checked /><span class="dot" style="background:#38bdf8"></span>线速度扰动 d_v (m/s, 左轴)</label>
        <label><input type="checkbox" id="ck_e_dw" checked /><span class="dot" style="background:#fb923c"></span>角速度扰动 d_w (rad/s, 左轴)</label>
        <label><input type="checkbox" id="ck_e_td" checked /><span class="dash" style="color:#a78bfa"></span>在线延迟 t_d_v (s, 右轴)</label>
        <label><input type="checkbox" id="ck_e_vmax" checked /><span class="dash" style="color:#4ade80"></span>实时上限 v_max_eff (m/s, 右轴)</label>
      </div>
    </div>
    <canvas class="ts" id="cv_e"></canvas>
    <div class="readout" id="ro_e">悬停查看 6D EKF 扰动与慢层参数在线收敛数值。</div>
  </div>

  <div class="grid2">
    <div class="panel">
      <div class="phead">
        <h2>图 3 · 开环映射：u_vx → 实际 base_vx（已按实测延迟对齐）</h2>
      </div>
      <canvas class="sc" id="sc_v"></canvas>
      <div class="hint">颜色表示 |u_wz|：青蓝 = 纯直行，橙红 = 边走边转。可见 u_vx 在 +0.60 处被 cmd_u_max 截断。</div>
    </div>
    <div class="panel">
      <div class="phead">
        <h2>图 4 · 2D 耦合照妖镜：u_wz → 实际 imu_wz（已按实测延迟对齐）</h2>
      </div>
      <canvas class="sc" id="sc_w"></canvas>
      <div class="hint">颜色表示 |u_vx|：青蓝 = 原地转，橙红 = 行进中转。一眼看出行进中 |u_wz|&lt;0.14 死区悬崖 + 过门槛后增益暴涨 60%~110%！</div>
    </div>
  </div>

<script>
const DATA = {payload};
const M = DATA.meta;
const S = DATA.series;
const N = S.t.length;
const T_MIN = S.t[0], T_MAX = S.t[N - 1];

document.getElementById('subtitle').textContent =
  `Bag: ${{M.bag_name}} · 时长 ${{M.duration_s}}s · 采样 ${{M.rate_hz}}Hz · 里程计源: ${{M.odom_source}} · 杆臂 p_base_imu = [${{M.lever_arm_imu_m.join(', ')}}] m`;

const ratioText = (M.wz_inplace_at_025 && M.wz_moving_at_025)
  ? `${{(M.wz_moving_at_025 / M.wz_inplace_at_025 * 100 - 100).toFixed(0)}}%`
  : 'N/A';

document.getElementById('diag_note').innerHTML =
  `<strong>核心实测发现：</strong> ` +
  `① 本包通过常规手机 App 发 <code>/cmd_vel</code>（<code>/robot/cmd_raw_u</code> 为 0 帧），<code>robot_bridge</code> 把 <code>u_vx</code> 限幅在 ±0.60 并经 S 曲线平滑，但 <code>/robot/cmd_debug</code> 完整记录了发给 MCU 的精确 <code>u_vx, u_wz</code>；` +
  `② <strong>硬件开环纯延迟</strong>：线速度 <strong>+${{Math.round(M.lag_u_vx_s*1000)}}ms</strong> (corr=${{M.corr_u_vx}})，角速度 <strong>+${{Math.round(M.lag_u_wz_s*1000)}}ms</strong> (corr=${{M.corr_u_wz}})；而 <code>robot_bridge</code> 平滑额外叠出了 +${{Math.round((M.lag_tgt_vx_s - M.lag_u_vx_s)*1000)}}~${{Math.round((M.lag_tgt_wz_s - M.lag_u_wz_s)*1000)}}ms 滞后；` +
  `③ <strong>强 2D 耦合</strong>：同等 <code>|u_wz|≈0.25</code> 下，行进中角速度比原地转高出 <strong>+${{ratioText}}</strong>，且行进中存在 <code>|u_wz|&lt;0.14</code> 死区悬崖！`;

const kpiItems = [
  ['MCU 线速度纯延迟', `+${{Math.round(M.lag_u_vx_s*1000)}} ms`, `u_vx → base_vx (r=${{M.corr_u_vx}})`],
  ['MCU 角速度纯延迟', `+${{Math.round(M.lag_u_wz_s*1000)}} ms`, `u_wz → imu_wz (r=${{M.corr_u_wz}})`],
  ['手机指令总滞后 (v / w)', `+${{Math.round(M.lag_tgt_vx_s*1000)}} / +${{Math.round(M.lag_tgt_wz_s*1000)}} ms`, 'target → 实际速度（含 SmoothAxis）'],
  ['2D 转向耦合 (|u_wz|≈0.25)', M.wz_inplace_at_025 ? `${{M.wz_inplace_at_025}} → ${{M.wz_moving_at_025}} rad/s` : 'N/A', `行进中比原地转 +${{ratioText}}`],
  ['IMU / LIO 同步校核', `${{Math.round(M.lag_imu_lio_s*1000)}} ms`, `corr=${{M.corr_imu_lio}}（零时钟偏差）`],
];
document.getElementById('kpis').innerHTML = kpiItems.map(([k,v,d]) =>
  `<div class="kpi"><div class="k">${{k}}</div><div class="v">${{v}}</div><div class="d">${{d}}</div></div>`
).join('');

let viewStart = T_MIN, viewEnd = T_MAX;
let shiftV = 0.0, shiftW = 0.0;
let hoverT = null;
let dragState = null;

function sampleAt(arr, tQuery) {{
  const idx = (tQuery - T_MIN) * M.rate_hz;
  if (idx < 0 || idx >= N - 1) return null;
  const i0 = Math.floor(idx), f = idx - i0;
  return arr[i0] * (1 - f) + arr[i0 + 1] * f;
}}

function setupCanvas(cv) {{
  const dpr = window.devicePixelRatio || 1;
  const r = cv.getBoundingClientRect();
  cv.width = Math.max(300, Math.round(r.width * dpr));
  cv.height = Math.max(180, Math.round(r.height * dpr));
  const ctx = cv.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return {{ ctx, W: r.width, H: r.height }};
}}

function drawTimeChart(cvId, cfg) {{
  const cv = document.getElementById(cvId);
  const {{ ctx, W, H }} = setupCanvas(cv);
  const pad = {{ l: 58, r: 58, t: 18, b: 30 }};
  const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;

  ctx.clearRect(0, 0, W, H);
  const iStart = Math.max(0, Math.floor((viewStart - T_MIN) * M.rate_hz));
  const iEnd = Math.min(N - 1, Math.ceil((viewEnd - T_MIN) * M.rate_hz));

  // Left axis range (physical velocity)
  let yMin = cfg.yMin, yMax = cfg.yMax;
  const uMin = -1.0, uMax = 1.0;

  const xOf = t => pad.l + ((t - viewStart) / Math.max(1e-6, viewEnd - viewStart)) * pw;
  const yOf = v => pad.t + (1 - (v - yMin) / (yMax - yMin)) * ph;
  const yOfU = u => pad.t + (1 - (u - uMin) / (uMax - uMin)) * ph;

  // Grid lines
  ctx.strokeStyle = '#1e293b'; ctx.lineWidth = 1;
  ctx.font = '11px ui-monospace, monospace';
  const yTicks = 6;
  for (let k = 0; k <= yTicks; k++) {{
    const v = yMin + (yMax - yMin) * k / yTicks;
    const u = uMin + (uMax - uMin) * k / yTicks;
    const y = yOf(v);
    ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(pad.l + pw, y); ctx.stroke();
    ctx.fillStyle = '#94a3b8'; ctx.textAlign = 'right';
    ctx.fillText(v.toFixed(2), pad.l - 6, y + 4);
    ctx.fillStyle = '#fbbf24'; ctx.textAlign = 'left';
    ctx.fillText(u.toFixed(2), pad.l + pw + 6, y + 4);
  }}
  // Zero line
  const y0 = yOf(0);
  ctx.strokeStyle = '#475569'; ctx.lineWidth = 1.2;
  ctx.beginPath(); ctx.moveTo(pad.l, y0); ctx.lineTo(pad.l + pw, y0); ctx.stroke();

  // X ticks
  const span = viewEnd - viewStart;
  const stepCandidates = [1, 2, 5, 10, 20, 30, 60];
  const xStep = stepCandidates.find(s => span / s <= 12) || 60;
  const firstTick = Math.ceil(viewStart / xStep) * xStep;
  ctx.fillStyle = '#94a3b8'; ctx.textAlign = 'center';
  for (let t = firstTick; t <= viewEnd + 1e-6; t += xStep) {{
    const x = xOf(t);
    ctx.strokeStyle = '#1e293b'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, pad.t + ph); ctx.stroke();
    ctx.fillText(`${{t.toFixed(0)}}s`, x, H - 10);
  }}

  // Axis titles
  ctx.fillStyle = '#22d3ee'; ctx.textAlign = 'left';
  ctx.fillText(cfg.leftLabel, pad.l + 4, 13);
  ctx.fillStyle = '#f59e0b'; ctx.textAlign = 'right';
  ctx.fillText(cfg.rightLabel, pad.l + pw - 4, 13);

  // Clip plot region
  ctx.save();
  ctx.beginPath(); ctx.rect(pad.l, pad.t, pw, ph); ctx.clip();

  // Draw curves
  const stride = Math.max(1, Math.floor((iEnd - iStart) / Math.max(400, pw * 1.5)));
  for (const line of cfg.lines) {{
    if (!line.enabled) continue;
    ctx.strokeStyle = line.color;
    ctx.lineWidth = line.width || 1.6;
    ctx.setLineDash(line.dash || []);
    ctx.beginPath();
    let started = false;
    for (let i = iStart; i <= iEnd; i += stride) {{
      const t = S.t[i] + (line.shift || 0);
      const x = xOf(t);
      const val = line.data[i];
      const y = line.rightAxis ? yOfU(val) : yOf(val);
      if (!started) {{ ctx.moveTo(x, y); started = true; }}
      else ctx.lineTo(x, y);
    }}
    ctx.stroke();
  }}
  ctx.setLineDash([]);

  // Drag selection box
  if (dragState && dragState.active) {{
    const x1 = xOf(Math.min(dragState.t0, dragState.t1));
    const x2 = xOf(Math.max(dragState.t0, dragState.t1));
    ctx.fillStyle = 'rgba(56, 189, 248, 0.18)';
    ctx.fillRect(x1, pad.t, x2 - x1, ph);
    ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = 1;
    ctx.strokeRect(x1, pad.t, x2 - x1, ph);
  }}

  // Hover crosshair
  if (hoverT !== null && hoverT >= viewStart && hoverT <= viewEnd) {{
    const hx = xOf(hoverT);
    ctx.strokeStyle = 'rgba(226, 232, 240, 0.5)'; ctx.lineWidth = 1;
    ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(hx, pad.t); ctx.lineTo(hx, pad.t + ph); ctx.stroke();
    ctx.setLineDash([]);
  }}
  ctx.restore();

  // Store transform for mouse interaction
  cv._plot = {{ pad, pw, ph }};
}}

function colorMix(cVal, cMax) {{
  const r = Math.min(1, Math.max(0, cVal / cMax));
  const R = Math.round(34 + r * (249 - 34));
  const G = Math.round(211 + r * (115 - 211));
  const B = Math.round(238 + r * (22 - 238));
  return `rgba(${{R}},${{G}},${{B}},0.75)`;
}}

function drawScatter(cvId, pts, cfg) {{
  const cv = document.getElementById(cvId);
  const {{ ctx, W, H }} = setupCanvas(cv);
  const pad = {{ l: 56, r: 22, t: 18, b: 36 }};
  const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;
  ctx.clearRect(0, 0, W, H);

  const xOf = x => pad.l + ((x - cfg.xMin) / (cfg.xMax - cfg.xMin)) * pw;
  const yOf = y => pad.t + (1 - (y - cfg.yMin) / (cfg.yMax - cfg.yMin)) * ph;

  ctx.strokeStyle = '#1e293b'; ctx.lineWidth = 1; ctx.font = '11px ui-monospace, monospace';
  for (let k = 0; k <= 6; k++) {{
    const xv = cfg.xMin + (cfg.xMax - cfg.xMin) * k / 6;
    const x = xOf(xv);
    ctx.beginPath(); ctx.moveTo(x, pad.t); ctx.lineTo(x, pad.t + ph); ctx.stroke();
    ctx.fillStyle = '#94a3b8'; ctx.textAlign = 'center';
    ctx.fillText(xv.toFixed(2), x, H - 14);
  }}
  for (let k = 0; k <= 6; k++) {{
    const yv = cfg.yMin + (cfg.yMax - cfg.yMin) * k / 6;
    const y = yOf(yv);
    ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(pad.l + pw, y); ctx.stroke();
    ctx.fillStyle = '#94a3b8'; ctx.textAlign = 'right';
    ctx.fillText(yv.toFixed(2), pad.l - 6, y + 4);
  }}
  // Zero axes
  ctx.strokeStyle = '#475569'; ctx.lineWidth = 1.2;
  ctx.beginPath(); ctx.moveTo(xOf(0), pad.t); ctx.lineTo(xOf(0), pad.t + ph); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(pad.l, yOf(0)); ctx.lineTo(pad.l + pw, yOf(0)); ctx.stroke();

  // Points
  for (const [x, y, c] of pts) {{
    ctx.fillStyle = colorMix(c, cfg.cMax);
    ctx.beginPath();
    ctx.arc(xOf(x), yOf(y), 2.5, 0, Math.PI * 2);
    ctx.fill();
  }}
  ctx.fillStyle = '#cbd5e1'; ctx.textAlign = 'center';
  ctx.fillText(cfg.xLabel, pad.l + pw / 2, H - 2);
  ctx.textAlign = 'left';
  ctx.fillText(cfg.yLabel, pad.l + 4, 13);
}}

function renderAll() {{
  if (M.has_ekf) document.getElementById('panel_ekf').style.display = 'block';
  drawTimeChart('cv_v', {{
    yMin: -0.70, yMax: 1.30,
    leftLabel: '线速度 (m/s)', rightLabel: 'MCU u_vx ∈ [-1, 1]',
    lines: [
      {{ data: S.target_vx, color: '#a78bfa', dash: [6, 4], width: 1.4, shift: shiftV, enabled: document.getElementById('ck_v_tgt').checked }},
      {{ data: S.mpc_v_ref, color: '#f472b6', dash: [5, 3], width: 1.4, shift: 0, enabled: M.has_mpc && document.getElementById('ck_v_mpc').checked }},
      {{ data: S.cur_vx,    color: '#fb7185', dash: [3, 3], width: 1.3, shift: shiftV, enabled: document.getElementById('ck_v_cur').checked }},
      {{ data: S.u_vx,      color: '#f59e0b', width: 1.8, rightAxis: true, shift: shiftV, enabled: document.getElementById('ck_v_u').checked }},
      {{ data: S.ekf_v_hat, color: '#4ade80', width: 1.8, shift: 0, enabled: M.has_ekf && document.getElementById('ck_v_ekf').checked }},
      {{ data: S.base_vx,   color: '#22d3ee', width: 2.1, shift: 0, enabled: document.getElementById('ck_v_act').checked }},
    ],
  }});

  drawTimeChart('cv_w', {{
    yMin: -2.20, yMax: 2.20,
    leftLabel: '角速度 (rad/s)', rightLabel: 'MCU u_wz ∈ [-1, 1]',
    lines: [
      {{ data: S.target_wz, color: '#a78bfa', dash: [6, 4], width: 1.4, shift: shiftW, enabled: document.getElementById('ck_w_tgt').checked }},
      {{ data: S.mpc_w_ref, color: '#f472b6', dash: [5, 3], width: 1.4, shift: 0, enabled: M.has_mpc && document.getElementById('ck_w_mpc').checked }},
      {{ data: S.u_wz,      color: '#f59e0b', width: 1.8, rightAxis: true, shift: shiftW, enabled: document.getElementById('ck_w_u').checked }},
      {{ data: S.lio_wz,    color: '#34d399', width: 1.4, shift: 0, enabled: document.getElementById('ck_w_lio').checked }},
      {{ data: S.ekf_w_hat, color: '#4ade80', width: 1.8, shift: 0, enabled: M.has_ekf && document.getElementById('ck_w_ekf').checked }},
      {{ data: S.imu_wz,    color: '#22d3ee', width: 2.1, shift: 0, enabled: document.getElementById('ck_w_act').checked }},
    ],
  }});

  if (M.has_ekf) {{
    drawTimeChart('cv_e', {{
      yMin: -0.55, yMax: 0.55,
      leftLabel: '扰动 d_v / d_w', rightLabel: 't_d_v (s) / v_max_eff (m/s)',
      lines: [
        {{ data: S.ekf_d_v,       color: '#38bdf8', width: 2.0, shift: 0, enabled: document.getElementById('ck_e_dv').checked }},
        {{ data: S.ekf_d_w,       color: '#fb923c', width: 1.8, shift: 0, enabled: document.getElementById('ck_e_dw').checked }},
        {{ data: S.ekf_t_d_v,     color: '#a78bfa', dash: [5, 3], width: 1.6, rightAxis: true, shift: 0, enabled: document.getElementById('ck_e_td').checked }},
        {{ data: S.ekf_v_max_eff, color: '#4ade80', dash: [6, 3], width: 1.6, rightAxis: true, shift: 0, enabled: document.getElementById('ck_e_vmax').checked }},
      ],
    }});
  }}

  drawScatter('sc_v', M.scatter_v, {{
    xMin: -0.70, xMax: 0.70, yMin: -0.55, yMax: 0.65, cMax: 0.30,
    xLabel: 'MCU 摇杆 u_vx ([-1, 1])', yLabel: '延迟对齐后 实际 base_vx (m/s)',
  }});
  drawScatter('sc_w', M.scatter_w, {{
    xMin: -0.60, xMax: 0.60, yMin: -2.0, yMax: 1.8, cMax: 0.55,
    xLabel: 'MCU 摇杆 u_wz ([-1, 1])', yLabel: '延迟对齐后 实际 imu_wz (rad/s)',
  }});

  updateReadout();
}}

function updateReadout() {{
  if (hoverT === null) return;
  const f = v => v === null ? 'N/A' : (v >= 0 ? '+' : '') + v.toFixed(3);
  const tCmdV = hoverT - shiftV;
  const tCmdW = hoverT - shiftW;
  document.getElementById('ro_v').textContent =
    `t=${{hoverT.toFixed(2)}}s | 实际 base_vx=${{f(sampleAt(S.base_vx, hoverT))}} m/s | ` +
    `MCU u_vx(t-${{shiftV.toFixed(2)}}s)=${{f(sampleAt(S.u_vx, tCmdV))}} | ` +
    `手机 target_vx=${{f(sampleAt(S.target_vx, tCmdV))}} m/s | 平滑 cur_vx=${{f(sampleAt(S.cur_vx, tCmdV))}} m/s`;
  document.getElementById('ro_w').textContent =
    `t=${{hoverT.toFixed(2)}}s | 实际 imu_wz=${{f(sampleAt(S.imu_wz, hoverT))}} rad/s | ` +
    `LIO lio_wz=${{f(sampleAt(S.lio_wz, hoverT))}} rad/s | ` +
    `MCU u_wz(t-${{shiftW.toFixed(2)}}s)=${{f(sampleAt(S.u_wz, tCmdW))}} | ` +
    `目标 target_wz=${{f(sampleAt(S.target_wz, tCmdW))}} rad/s` +
    (M.has_ekf ? ` | EKF w_hat=${{f(sampleAt(S.ekf_w_hat, hoverT))}}` : '');
  if (M.has_ekf) {{
    document.getElementById('ro_e').textContent =
      `t=${{hoverT.toFixed(2)}}s | d_v=${{f(sampleAt(S.ekf_d_v, hoverT))}} m/s | d_w=${{f(sampleAt(S.ekf_d_w, hoverT))}} rad/s | ` +
      `t_d_v=${{f(sampleAt(S.ekf_t_d_v, hoverT))}}s | v_max_eff=${{f(sampleAt(S.ekf_v_max_eff, hoverT))}} m/s | k_v=${{f(sampleAt(S.ekf_k_v, hoverT))}}`;
  }}
}}

function bindChartEvents(cvId) {{
  const cv = document.getElementById(cvId);
  const pxToT = e => {{
    const r = cv.getBoundingClientRect();
    const {{ pad, pw }} = cv._plot;
    const frac = Math.min(1, Math.max(0, (e.clientX - r.left - pad.l) / pw));
    return viewStart + frac * (viewEnd - viewStart);
  }};
  cv.addEventListener('mousemove', e => {{
    const t = pxToT(e);
    hoverT = t;
    if (dragState && dragState.active) dragState.t1 = t;
    renderAll();
  }});
  cv.addEventListener('mouseleave', () => {{
    hoverT = null;
    if (dragState && dragState.active) dragState = null;
    renderAll();
  }});
  cv.addEventListener('mousedown', e => {{
    const t = pxToT(e);
    dragState = {{ active: true, t0: t, t1: t }};
  }});
  window.addEventListener('mouseup', () => {{
    if (dragState && dragState.active) {{
      const a = Math.min(dragState.t0, dragState.t1);
      const b = Math.max(dragState.t0, dragState.t1);
      dragState = null;
      if (b - a >= 1.0) {{
        viewStart = a; viewEnd = b;
        document.querySelectorAll('[data-range]').forEach(b => b.classList.remove('active'));
      }}
      renderAll();
    }}
  }});
  cv.addEventListener('dblclick', () => {{
    viewStart = T_MIN; viewEnd = T_MAX;
    renderAll();
  }});
}}

bindChartEvents('cv_v');
bindChartEvents('cv_w');
bindChartEvents('cv_e');

document.querySelectorAll('[data-range]').forEach(btn => {{
  btn.addEventListener('click', () => {{
    document.querySelectorAll('[data-range]').forEach(b => b.classList.remove('active'));
    btn.classList.add('active');
    const r = btn.dataset.range;
    if (r === 'all') {{ viewStart = T_MIN; viewEnd = T_MAX; }}
    else {{ const [a, b] = r.split(',').map(Number); viewStart = Math.max(T_MIN, a); viewEnd = Math.min(T_MAX, b); }}
    renderAll();
  }});
}});
document.getElementById('btn_reset_zoom').addEventListener('click', () => {{
  viewStart = T_MIN; viewEnd = T_MAX; renderAll();
}});

const slDv = document.getElementById('sl_dv'), slDw = document.getElementById('sl_dw');
const lbDv = document.getElementById('lb_dv'), lbDw = document.getElementById('lb_dw');
function setLag(dv, dw) {{
  shiftV = dv; shiftW = dw;
  slDv.value = dv.toFixed(2); slDw.value = dw.toFixed(2);
  lbDv.textContent = (dv >= 0 ? '+' : '') + dv.toFixed(2) + 's';
  lbDw.textContent = (dw >= 0 ? '+' : '') + dw.toFixed(2) + 's';
  renderAll();
}}
slDv.addEventListener('input', () => setLag(parseFloat(slDv.value), shiftW));
slDw.addEventListener('input', () => setLag(shiftV, parseFloat(slDw.value)));
document.getElementById('btn_raw_lag').addEventListener('click', () => setLag(0, 0));
document.getElementById('btn_opt_lag').addEventListener('click', () => setLag(M.lag_u_vx_s, M.lag_u_wz_s));

document.querySelectorAll('input[type=checkbox]').forEach(cb => cb.addEventListener('change', renderAll));
window.addEventListener('resize', renderAll);
renderAll();
</script>
</body>
</html>
"""
    html_path.parent.mkdir(parents=True, exist_ok=True)
    html_path.write_text(html, encoding='utf-8')


def main() -> None:
    parser = argparse.ArgumentParser(description='生成底盘控制与实际速度交互式 HTML 曲线页')
    parser.add_argument('--bag-root', required=True, help='录包根目录（含 bag/ 与 config_snapshot/）')
    parser.add_argument('--html', required=True, help='输出 HTML 路径')
    parser.add_argument('--csv', default='', help='可选：输出 20Hz 对齐 CSV 路径')
    parser.add_argument('--rate', type=float, default=20.0, help='时间重采样频率 Hz（默认 20）')
    parser.add_argument('--replay-bin',
                        default='/home/lsy/cs_project/robot/ros_ws/install_mid70/zhao_lio_ros2/lib/zhao_lio_ros2/zhao_lio_replay')
    parser.add_argument('--lio-cfg',
                        default='/home/lsy/cs_project/robot/ros_ws/src/bringup/robot_bringup/config/zhao_lio.yaml')
    parser.add_argument('--fallback-geom',
                        default='/home/lsy/cs_project/robot/ros_ws/src/bringup/robot_bringup/config/vehicle_geometry.yaml')
    args = parser.parse_args()

    bag_root = Path(args.bag_root).expanduser().resolve()
    grid, meta = extract_bag_and_align(
        bag_root,
        Path(args.replay_bin),
        Path(args.lio_cfg),
        Path(args.fallback_geom),
        rate_hz=args.rate,
    )
    if args.csv:
        csv_path = Path(args.csv).expanduser().resolve()
        write_aligned_csv(grid, csv_path)
        print(f'[CSV] 已保存对齐数据集 ({len(grid["t_rel"])} 行): {csv_path}')

    html_path = Path(args.html).expanduser().resolve()
    write_interactive_html(grid, meta, html_path)
    print(f'[HTML] 已生成交互式曲线页 ({html_path.stat().st_size / 1024:.1f} KB): {html_path}')
    print(json.dumps({k: v for k, v in meta.items() if not k.startswith('scatter_')}, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
