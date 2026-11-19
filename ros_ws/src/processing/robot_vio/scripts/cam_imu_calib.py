#!/usr/bin/env python3
"""相机-IMU 时间差 + 相对朝向（倾角）标定：车原地左右转几次，同时录画面和 /robot/imu 陀螺
（要独占相机：先停 fusion_odom_node（pidof fusion_odom_node）；遥控器关掉）

每帧：KLT 跟踪 → 去畸变 → 只用旋转模型拟合相机角速度 ω_c（小角度：x' ≈ x + (−ω_z·y + ω_y)·dt …）
时间差：|ω_c(t)| 和 |ω_imu(t + δ)| 互相关，取最大的 δ（相机时间戳 = 收到帧的时刻，不减延迟）
朝向：对齐后的 ω_c 和 ω_imu 做 Kabsch，得到 R_imu_cam；原地转只绕竖直轴，只能定「相机光轴相对 IMU z 偏了多少」，
     绕竖直轴那一个角（yaw）定不了，用 cam_mount.py 的结果
  python3 cam_imu_calib.py            # 自动转：左 90、右 90、左 90、右 90
  python3 cam_imu_calib.py --no-drive # 车你自己转，录 25s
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
    return np.array(c['camera_matrix']['data']).reshape(3, 3), np.array(c['distortion_coefficients']['data'])


def rot_rate(u0, u1, dt):
    """归一化坐标 u0 → u1，只按旋转拟合相机系角速度（rad/s）。点在相机系的方向 p，转了 θ 后 p' ≈ p − θ×p"""
    A, b = [], []
    for (x, y), (x1, y1) in zip(u0, u1):
        # p = (x, y, 1)，p' = p + w×p·dt 的投影近似：
        # dx ≈ (w_y − w_z·y − w_x·x·y + w_y·x²)·dt ；dy ≈ (−w_x + w_z·x − w_x·y² + w_y·x·y)·dt
        A.append([-x * y, 1 + x * x, -y])
        b.append((x1 - x) / dt)
        A.append([-(1 + y * y), x * y, x])
        b.append((y1 - y) / dt)
    A, b = np.array(A), np.array(b)
    w, *_ = np.linalg.lstsq(A, b, rcond=None)
    res = np.abs(A @ w - b)
    keep = res < np.median(res) * 3 + 1e-6
    w, *_ = np.linalg.lstsq(A[keep], b[keep], rcond=None)
    return -w   # 点相对相机的转动是相机转动的反方向


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--device', default=DEV)
    ap.add_argument('--calib', default='~/max_robot/calib/vio_camera_info.yaml')
    ap.add_argument('--no-drive', action='store_true')
    ap.add_argument('--fps', type=int, default=30)
    a = ap.parse_args()
    K, D = load_K(a.calib)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    rclpy.init()
    node = Node('cam_imu_calib')
    gyro = []
    node.create_subscription(Imu, '/robot/imu', lambda m: gyro.append(
        (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.angular_velocity.x, m.angular_velocity.y,
         m.angular_velocity.z)), qos_profile_sensor_data)
    # 单独的执行器：开车的 Driver 在另一个线程里用全局执行器 spin，共用会互相抢、丢 IMU
    from rclpy.executors import SingleThreadedExecutor
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin_run = {'on': True}

    def spin():
        while spin_run['on']:
            ex.spin_once(timeout_sec=0.05)
    threading.Thread(target=spin, daemon=True).start()

    done = {'v': False}
    if not a.no_drive:
        def run():
            sys.path.insert(0, os.path.expanduser('~/max_robot/ros_ws/src/input/robot_bridge/scripts'))
            from smoke_drive import Driver
            d = Driver(argparse.Namespace(v=0.1, w=0.5, stop_dist=0.3))
            t0 = time.time()
            while d.pose is None and time.time() - t0 < 5:
                d.spin_for(0.1)
            d.stop(2.0)
            for ang in (90, -90, 90, -90):
                d.turn(ang)
                d.stop(1.0)
            d.stop(1.0)
            d.destroy_node()
            done['v'] = True
        threading.Thread(target=run, daemon=True).start()
    else:
        threading.Timer(25, lambda: done.__setitem__('v', True)).start()

    cap = cv2.VideoCapture(a.device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, a.fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    subprocess.run(['v4l2-ctl', '-d', a.device, '-c', 'auto_exposure=3', '-c', 'exposure_dynamic_framerate=0'],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for _ in range(10):
        cap.read()
    prev, prev_t = None, None
    cam = []   # (t_mid, wx, wy, wz) 相机系
    t_end = time.time() + 90
    while not done['v'] and time.time() < t_end:
        ok, f = cap.read()
        t = node.get_clock().now().nanoseconds * 1e-9
        if not ok:
            continue
        g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        if prev is not None:
            p0 = cv2.goodFeaturesToTrack(prev, 300, 0.01, 10)
            if p0 is not None and len(p0) > 30:
                p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, g, p0, None, winSize=(21, 21), maxLevel=3)
                ok = st.ravel() == 1
                if ok.sum() > 30:
                    u0 = cv2.undistortPoints(p0[ok], K, D).reshape(-1, 2)
                    u1 = cv2.undistortPoints(p1[ok], K, D).reshape(-1, 2)
                    w = rot_rate(u0, u1, t - prev_t)
                    cam.append((0.5 * (t + prev_t), *w))
        prev, prev_t = g, t
    cap.release()
    spin_run['on'] = False
    time.sleep(0.2)
    cam = np.array(cam)
    G = np.array(gyro)
    print(f'相机 {len(cam)} 帧（{len(cam) / max(cam[-1, 0] - cam[0, 0], 1e-6):.1f}Hz），IMU {len(G)} 个')
    # 陀螺零偏：开头 1.5s 静止
    still = np.linalg.norm(G[:, 1:], axis=1) < 0.05
    G[:, 1:] -= G[still, 1:].mean(axis=0) if still.sum() > 20 else 0.0
    # 时间差：|ω| 互相关
    best = None
    for d in np.arange(-0.25, 0.25001, 0.002):
        gi = np.array([np.interp(cam[:, 0] + d, G[:, 0], G[:, k]) for k in (1, 2, 3)]).T
        a_ = np.linalg.norm(cam[:, 1:], axis=1)
        b_ = np.linalg.norm(gi, axis=1)
        c = np.corrcoef(a_, b_)[0, 1]
        if best is None or c > best[1]:
            best = (d, c, gi)
    d, c, gi = best
    print(f'时间差：IMU 时间 = 相机时间 {d * 1000:+.0f}ms 时最吻合（相关 {c:.3f}）'
          f' → cam_latency ≈ {-d * 1000:.0f}ms（fusion_odom_node 里相机时间戳 = 收到时刻 − cam_latency）')
    # 朝向：动的那些帧 Kabsch
    m = np.linalg.norm(gi, axis=1) > 0.15
    A, B = cam[m, 1:], gi[m]
    H = A.T @ B
    U, S, Vt = np.linalg.svd(H)
    Dm = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ Dm @ U.T      # ω_imu ≈ R · ω_cam  → R = R_imu_cam
    scale = np.sum(np.linalg.norm(B, axis=1)) / np.sum(np.linalg.norm(A, axis=1))
    resid = np.linalg.norm(B - (R @ A.T).T, axis=1)
    zc = R[:, 2]   # 相机光轴在 IMU 系的方向
    tilt = math.degrees(math.acos(np.clip(zc[2], -1, 1)))
    print(f'动的帧 {m.sum()} 个：|ω_imu|/|ω_cam| = {scale:.3f}，拟合残差中位数 {np.median(resid):.3f} rad/s')
    print(f'相机光轴在 IMU 系 = ({zc[0]:+.3f}, {zc[1]:+.3f}, {zc[2]:+.3f})，偏离竖直 {tilt:.1f}°'
          f'（朝 {math.degrees(math.atan2(zc[1], zc[0])):+.0f}° 方向倒）')
    print('（原地转只绕竖直轴：R 里绕竖直轴的那一个角定不了，看光轴倾角就行）')
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
