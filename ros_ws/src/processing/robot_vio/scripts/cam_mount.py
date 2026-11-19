#!/usr/bin/env python3
"""朝天相机安装方向：车直走一小段 + 原地左转一下，看天花板特征在画面里怎么动，算 cam_rpy_deg
（要独占相机：先停 fusion_odom_node（pidof fusion_odom_node））

原理（假设镜头朝正上方，光学 z = 车体 +z）：
  直走：相机往车头方向平移，天花板上的点在画面里往反方向流 → 车头在画面里的方向 = −(平均光流方向)
  左转（逆时针）：镜头朝上时光学 z 朝上，相机绕自己 z 转 +ω，天花板的点在相机系里转 −ω，
               按 r×d（图像 x 右 y 下）算出来是负的、大小≈车转的角度；是正的说明镜头其实朝下或图像被镜像
用法（机器人上，base 在跑，遥控器关掉）：
  python3 cam_mount.py --drive                 # 自己调 smoke_drive 的直走、左转
  python3 cam_mount.py                         # 只看相机，车你自己开：前 6s 直走，之后左转
"""
import argparse
import math
import os
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
import yaml

DEV = '/dev/v4l/by-id/usb-RYS_USB_Camera_200901010001-video-index0'


def load_K(path):
    with open(os.path.expanduser(path)) as f:
        c = yaml.safe_load(f)
    return (np.array(c['camera_matrix']['data']).reshape(3, 3),
            np.array(c['distortion_coefficients']['data']))


def drive(seq):
    """seq: [('fwd', m) | ('turn', deg)]，调 smoke_drive 的 Driver"""
    sys.path.insert(0, os.path.expanduser('~/max_robot/ros_ws/src/input/robot_bridge/scripts'))
    import rclpy
    from smoke_drive import Driver
    rclpy.init()
    a = argparse.Namespace(v=0.12, w=0.4, stop_dist=0.7)
    n = Driver(a)
    t0 = time.time()
    while (n.pose is None or n.front is None) and time.time() - t0 < 5:
        n.spin_for(0.1)
    if n.pose is None:
        print('收不到 /lio_ekf_odom，不开车')
        return
    try:
        for kind, val in seq:
            n.stop(1.5)
            ok = n.forward(val) if kind == 'fwd' else n.turn(val)
            n.stop(1.0)
            if not ok:
                break
        n.stop(1.0)
    finally:
        n.stop(0.5)
        n.destroy_node()
        rclpy.try_shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--device', default=DEV)
    ap.add_argument('--calib', default='~/max_robot/calib/vio_camera_info.yaml')
    ap.add_argument('--drive', action='store_true')
    ap.add_argument('--fwd', type=float, default=0.6)
    ap.add_argument('--turn', type=float, default=45.0)
    a = ap.parse_args()
    K, D = load_K(a.calib)
    cap = cv2.VideoCapture(a.device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, 30)
    subprocess.run(['v4l2-ctl', '-d', a.device, '-c', 'auto_exposure=3', '-c', 'exposure_dynamic_framerate=0'],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for _ in range(10):
        cap.read()

    phase = {'name': 'still'}
    if a.drive:
        def run():
            time.sleep(2)
            phase['name'] = 'fwd'
            drive([('fwd', a.fwd)])
            phase['name'] = 'gap'
            time.sleep(1)
            phase['name'] = 'turn'
            drive([('turn', a.turn)])
            phase['name'] = 'done'
        th = threading.Thread(target=run, daemon=True)
        th.start()
    else:
        t_start = time.time()

    cx, cy = K[0, 2], K[1, 2]
    prev = None
    flow = {'fwd': [], 'turn': []}
    rot = {'fwd': [], 'turn': []}
    t_end = time.time() + 60
    while time.time() < t_end:
        ok, f = cap.read()
        if not ok:
            continue
        g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        if not a.drive:
            el = time.time() - t_start
            phase['name'] = 'fwd' if 2 < el < 8 else 'turn' if 9 < el < 16 else 'done' if el >= 16 else 'still'
        name = phase['name']   # 开车线程会改它：这一帧只读一次
        if name == 'done':
            break
        if prev is not None and name in flow:
            p0 = cv2.goodFeaturesToTrack(prev, 200, 0.01, 12)
            if p0 is not None:
                p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, g, p0, None, winSize=(21, 21), maxLevel=3)
                ok = st.ravel() == 1
                u0 = cv2.undistortPoints(p0[ok], K, D, P=K).reshape(-1, 2)
                u1 = cv2.undistortPoints(p1[ok], K, D, P=K).reshape(-1, 2)
                if len(u0) > 10:
                    d = u1 - u0
                    flow[name].append(np.median(d, axis=0))
                    r = u0 - [cx, cy]
                    # 绕主点的角速度（rad/帧）：(r × d) / |r|²，只用离中心远的点
                    far = np.linalg.norm(r, axis=1) > 80
                    if far.sum() > 5:
                        rot[name].append(np.median((r[far, 0] * d[far, 1] - r[far, 1] * d[far, 0]) /
                                                            np.sum(r[far] ** 2, axis=1)))
        prev = g
    cap.release()

    F = np.sum(flow['fwd'], axis=0) if flow['fwd'] else np.zeros(2)
    Rf = np.sum(rot['fwd']) if rot['fwd'] else 0.0
    Rt = np.sum(rot['turn']) if rot['turn'] else 0.0
    print(f"直走：光流累计 ({F[0]:+.1f}, {F[1]:+.1f}) px，{len(flow['fwd'])} 帧；顺带的旋转 {math.degrees(Rf):+.1f}°")
    print(f"左转：画面绕主点转了 {math.degrees(Rt):+.1f}°（镜头朝上应为负、大小接近车转的 {a.turn:.0f}°）")
    if np.linalg.norm(F) < 20:
        print('直走光流太小（<20px），没法定方向：车没动起来？')
        return
    # 车头在相机系（光学 x 右、y 下）里的方向 = −光流方向
    fx_c, fy_c = -F / np.linalg.norm(F)
    # R_cam_base 的列：车 x、车 y、车 z 在相机系的坐标；镜头朝上 → 车 z = 相机 z
    xb = np.array([fx_c, fy_c, 0.0])
    zb = np.array([0.0, 0.0, 1.0])
    yb = np.cross(zb, xb)
    R_cam_base = np.column_stack([xb, yb, zb])
    R_base_cam = R_cam_base.T
    yaw = math.degrees(math.atan2(R_base_cam[1, 0], R_base_cam[0, 0]))
    up = {(0, -1): '画面上方', (0, 1): '画面下方', (1, 0): '画面右边', (-1, 0): '画面左边'}
    near = min(up, key=lambda k: (k[0] - fx_c) ** 2 + (k[1] - fy_c) ** 2)
    print(f"车头在画面里的方向 ({fx_c:+.2f}, {fy_c:+.2f})，最接近{up[near]}")
    print(f"→ cam_rpy_deg: [0.0, 0.0, {yaw:.1f}]（假设镜头正朝上）")
    if Rt > 0:
        print('⚠ 左转时画面转的方向反了：镜头可能不是朝上，或者图像被镜像了，先别用这个结果')


if __name__ == '__main__':
    main()
