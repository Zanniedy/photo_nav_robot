#!/usr/bin/env python3
"""录 VIO 离线调试数据：相机原始 MJPG 帧（不解码，直接存 .jpg）+ ros2 bag（IMU、激光、lio、ekf、静止标志）
（要独占相机：先停 fusion_odom_node（pidof fusion_odom_node）；开车时遥控器关掉）

输出目录：
  frames/000000.jpg ...   每帧原始 jpeg
  frames.csv              index, t（收到帧的 ROS 时间，不减延迟）
  bag/                    ros2 bag（/robot/imu /scan /lio_odom /lio_ekf_odom /fg_odom /imu_odom/still）
  python3 record_vio_data.py --out ~/max_robot/vio_data/run1 --drive      # 静止 3s → 直走 1.0m → 停 → 左转 90° → 停
  python3 record_vio_data.py --out ... --seconds 60                        # 不开车，车你自己开
"""
import argparse
import os
import signal
import subprocess
import sys
import threading
import time

import cv2

DEV = '/dev/v4l/by-id/usb-RYS_USB_Camera_200901010001-video-index0'
TOPICS = ['/robot/imu', '/scan', '/lio_odom', '/lio_ekf_odom', '/fg_odom', '/imu_odom/still', '/robot/yaw']


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', required=True)
    ap.add_argument('--device', default=DEV)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--drive', action='store_true')
    ap.add_argument('--fwd', type=float, default=1.0)
    ap.add_argument('--turn', type=float, default=90.0)
    ap.add_argument('--turns', type=int, default=1, help='连续转几次 --turn（转一整圈：--turn 90 --turns 4）')
    ap.add_argument('--pause', type=float, default=3.0, help='直走停下后等多久再转（给人量距离）')
    ap.add_argument('--seconds', type=float, default=60.0, help='不开车时录多久')
    a = ap.parse_args()
    out = os.path.expanduser(a.out)
    os.makedirs(os.path.join(out, 'frames'), exist_ok=False)

    import rclpy
    from rclpy.node import Node
    rclpy.init()
    clock_node = Node('vio_recorder_clock')

    bag = subprocess.Popen(['ros2', 'bag', 'record', '-o', os.path.join(out, 'bag')] + TOPICS,
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    time.sleep(2.0)

    cap = cv2.VideoCapture(a.device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    cap.set(cv2.CAP_PROP_FPS, a.fps)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)   # read() 直接给 jpeg 码流
    subprocess.run(['v4l2-ctl', '-d', a.device, '-c', 'auto_exposure=3', '-c', 'exposure_dynamic_framerate=0'],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    done = {'v': False}
    log = []
    if a.drive:
        def run():
            sys.path.insert(0, os.path.expanduser('~/max_robot/ros_ws/src/input/robot_bridge/scripts'))
            from smoke_drive import Driver
            d = Driver(argparse.Namespace(v=0.12, w=0.4, stop_dist=0.6))
            t0 = time.time()
            while (d.pose is None or d.front is None) and time.time() - t0 < 5:
                d.spin_for(0.1)
            if d.pose is None:
                log.append('收不到 /lio_ekf_odom，不开车')
            else:
                log.append(f'前方最近 {d.front:.2f}m')
                d.stop(3.0)
                log.append(f'直走：{"到了" if d.forward(a.fwd) else "没走完"}')
                d.stop(a.pause)
                for k in range(a.turns):
                    log.append(f'转 {a.turn:+.0f}° 第 {k + 1} 次：{"到了" if d.turn(a.turn) else "没转完"}')
                    d.stop(1.0)
                d.stop(3.0)
            d.destroy_node()
            done['v'] = True
        threading.Thread(target=run, daemon=True).start()
    else:
        threading.Timer(a.seconds, lambda: done.__setitem__('v', True)).start()

    n = 0
    with open(os.path.join(out, 'frames.csv'), 'w') as fcsv:
        fcsv.write('index,t\n')
        t_end = time.time() + 180
        while not done['v'] and time.time() < t_end:
            ok, buf = cap.read()
            t = clock_node.get_clock().now().nanoseconds * 1e-9
            if not ok or buf is None:
                continue
            with open(os.path.join(out, 'frames', f'{n:06d}.jpg'), 'wb') as f:
                f.write(buf.tobytes())
            fcsv.write(f'{n},{t:.6f}\n')
            n += 1
    cap.release()
    time.sleep(1.0)
    os.killpg(bag.pid, signal.SIGINT)
    bag.wait(timeout=15)
    for l in log:
        print(l)
    print(f'录了 {n} 帧 → {out}')
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
