#!/usr/bin/env python3
"""外参 / 时间差几何检查：拿 ekf 位姿当真值，KLT 跟踪一段，三角化后看重投影误差，在 (cam yaw, 时间差) 上网格搜索
不经过 VIO 估计器，用来分清「外参 / 时间差不对」还是「估计器的问题」
  python3 extrinsic_check.py ~/max_robot/vio_data/run2 --t0 4.5 --t1 12 [--roll -3.2 --pitch -3.2] [--xyz 0.25,0,0.62]
"""
import argparse
import math
import os

import cv2
import numpy as np
import yaml


def rpy_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('--t0', type=float, default=4.5)
    ap.add_argument('--t1', type=float, default=12.0)
    ap.add_argument('--roll', type=float, default=-3.2)
    ap.add_argument('--pitch', type=float, default=-3.2)
    ap.add_argument('--xyz', default='0.25,0,0.62')
    ap.add_argument('--calib', default='~/max_robot/calib/vio_camera_info.yaml')
    ap.add_argument('--yaw', type=float, help='固定相机 yaw，改搜相机 xy 位置和时间差')
    a = ap.parse_args()
    d = os.path.expanduser(a.dir)
    with open(os.path.expanduser(a.calib)) as f:
        c = yaml.safe_load(f)
    K = np.array(c['camera_matrix']['data']).reshape(3, 3)
    D = np.array(c['distortion_coefficients']['data'])
    F = np.loadtxt(os.path.join(d, 'frames.csv'), delimiter=',', skiprows=1)
    E = np.loadtxt(os.path.join(d, 'lio_ekf_odom.csv'), delimiter=',', skiprows=1)
    tF = F[:, 1] - F[0, 1]
    sel = np.flatnonzero((tF >= a.t0) & (tF <= a.t1))
    # KLT 跟踪（每帧），记录每条轨迹在每帧的去畸变归一化坐标
    tracks = {}
    prev, pts, ids, nid = None, None, None, 0
    for fi in sel:
        g = cv2.imread(os.path.join(d, 'frames', f'{int(F[fi, 0]):06d}.jpg'), cv2.IMREAD_GRAYSCALE)
        if prev is not None and pts is not None and len(pts):
            p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, g, pts, None, winSize=(21, 21), maxLevel=3)
            p0r, st2, _ = cv2.calcOpticalFlowPyrLK(g, prev, p1, None, winSize=(21, 21), maxLevel=3)
            ok = (st.ravel() == 1) & (st2.ravel() == 1) & (np.linalg.norm(pts - p0r, axis=2).ravel() < 1.0)
            pts, ids = p1[ok], ids[ok]
        if pts is None or len(pts) < 100:
            mask = np.full(g.shape, 255, np.uint8)
            if pts is not None:
                for p in pts.reshape(-1, 2):
                    cv2.circle(mask, (int(p[0]), int(p[1])), 15, 0, -1)
            new = cv2.goodFeaturesToTrack(g, 150, 0.01, 15, mask=mask)
            if new is not None:
                pts = new if pts is None or not len(pts) else np.vstack([pts, new])
                ids = np.concatenate([ids if ids is not None else np.empty(0, int), np.arange(nid, nid + len(new))])
                nid += len(new)
        un = cv2.undistortPoints(pts, K, D).reshape(-1, 2)
        for i, u in zip(ids, un):
            tracks.setdefault(int(i), []).append((fi, u))
        prev = g
    tracks = {k: v for k, v in tracks.items() if len(v) >= 8}
    print(f'{len(sel)} 帧，{len(tracks)} 条 ≥8 帧的轨迹')
    xyz = np.array([float(x) for x in a.xyz.split(',')])
    yaw_unw = np.unwrap(E[:, 3])

    def imu_pose(t):
        x = np.interp(t, E[:, 0], E[:, 1])
        y = np.interp(t, E[:, 0], E[:, 2])
        yw = np.interp(t, E[:, 0], yaw_unw)
        return rpy_R(0, 0, yw), np.array([x, y, 0.0])

    def score(cam_yaw_deg, lat, xyz=xyz):
        R_ic = rpy_R(math.radians(a.roll), math.radians(a.pitch), math.radians(cam_yaw_deg))
        errs = []
        for tr in list(tracks.values())[:120]:
            Ps, us = [], []
            for fi, u in tr[::2]:
                Rw, tw = imu_pose(F[fi, 1] - lat)
                Rc = Rw @ R_ic
                tc = tw + Rw @ xyz
                Rcw = Rc.T
                Ps.append(np.hstack([Rcw, (-Rcw @ tc)[:, None]]))
                us.append(u)
            A = []
            for P, u in zip(Ps, us):
                A.append(u[0] * P[2] - P[0])
                A.append(u[1] * P[2] - P[1])
            _, _, Vt = np.linalg.svd(np.array(A))
            X = Vt[-1]
            if abs(X[3]) < 1e-9:
                continue
            X = X[:3] / X[3]
            e = []
            for P, u in zip(Ps, us):
                pc = P @ np.append(X, 1)
                if pc[2] <= 0.1:
                    e.append(1e3)
                    break
                e.append(np.linalg.norm(pc[:2] / pc[2] - u) * K[0, 0])
            errs.append(np.sqrt(np.mean(np.square(e))))
        return np.median(errs) if errs else 1e9

    if a.yaw is not None:
        res = []
        for x in np.arange(0.2, 0.81, 0.05):
            for y in np.arange(-0.2, 0.11, 0.05):
                for lat in (0.05, 0.1, 0.15):
                    res.append((score(a.yaw, lat, np.array([x, y, xyz[2]])), x, y, lat))
        res.sort()
        print('固定 yaw %.1f，最好的 5 组 (px, x, y, lat):' % a.yaw)
        for r in res[:5]:
            print(f'  {r[0]:6.2f}px  x {r[1]:+.2f} y {r[2]:+.2f} lat {r[3]:.2f}')
        print(f'当前 xyz {a.xyz} lat 0.10：{score(a.yaw, 0.10):.2f}px')
        return
    best = []
    for yw in range(0, 360, 10):
        for lat in (0.0, 0.05, 0.1, 0.15, 0.2):
            best.append((score(yw, lat), yw, lat))
    best.sort()
    print('粗搜索最好的 5 组 (重投影中位数 px, cam yaw°, 时间差 s):')
    for b in best[:5]:
        print(f'  {b[0]:7.2f}px  yaw {b[1]:5.1f}  lat {b[2]:.2f}')
    _, y0, l0 = best[0]
    fine = []
    for yw in np.arange(y0 - 10, y0 + 10.1, 1.0):
        for lat in np.arange(max(0, l0 - 0.05), l0 + 0.051, 0.01):
            fine.append((score(yw, lat), yw, lat))
    fine.sort()
    print(f'细搜索：{fine[0][0]:.2f}px  cam yaw {fine[0][1]:.1f}°  时间差 {fine[0][2]:.2f}s')
    print(f'当前配置 yaw 76.6、lat 0.10：{score(76.6, 0.10):.2f}px')


if __name__ == '__main__':
    main()
