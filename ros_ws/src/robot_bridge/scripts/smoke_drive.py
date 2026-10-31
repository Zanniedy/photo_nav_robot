#!/usr/bin/env python3
"""低速冒烟路线：直走 → 左转 90° → 直走 → 右转 90° → 直走（odom 对齐测试用）

安全：只前进不后退；前方 ±30° 有东西 < --stop-dist 就停并退出；转弯按 /lio_ekf_odom yaw 闭环、超时也停；
退出时连发 0。bridge 自己 0.5s 收不到 cmd_vel 也会停。遥控器要关掉（开着时 MCU 不执行 PC 指令）
  python3 smoke_drive.py [--v 0.12] [--w 0.4] [--stop-dist 0.7]
"""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

LASER_TO_BASE = math.pi / 2   # 雷达 x 轴朝车体左侧


class Driver(Node):
    def __init__(self, a):
        super().__init__('smoke_drive')
        self.a = a
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.front = None
        self.pose = None
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/lio_ekf_odom', self.on_odom, 10)

    def on_scan(self, m):
        best = 99.0
        for i, r in enumerate(m.ranges):
            if not (m.range_min < r < m.range_max):
                continue
            ang = m.angle_min + i * m.angle_increment + LASER_TO_BASE
            ang = math.atan2(math.sin(ang), math.cos(ang))
            if abs(ang) < math.radians(30) and r > 0.3:   # 0.3m 以内当车体自己
                best = min(best, r)
        self.front = best

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def send(self, vx, wz):
        t = Twist()
        t.linear.x, t.angular.z = float(vx), float(wz)
        self.pub.publish(t)

    def spin_for(self, dt):
        end = time.time() + dt
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def stop(self, sec=1.0):
        end = time.time() + sec
        while time.time() < end:
            self.send(0, 0)
            self.spin_for(0.1)

    def forward(self, dist):
        x0, y0, _ = self.pose
        t_end = time.time() + dist / self.a.v * 2.5 + 3
        while True:
            self.spin_for(0.1)
            d = math.hypot(self.pose[0] - x0, self.pose[1] - y0)
            if d >= dist:
                print(f'  直走到 {d:.2f}m')
                return True
            if self.front is not None and self.front < self.a.stop_dist:
                print(f'  ⚠ 前方 {self.front:.2f}m 有障碍，停')
                return False
            if time.time() > t_end:
                print(f'  ⚠ 超时，只走了 {d:.2f}m（遥控器还开着？）')
                return False
            self.send(self.a.v, 0)

    def turn(self, deg):
        start = self.pose[2]
        target = math.radians(deg)
        t_end = time.time() + abs(target) / self.a.w * 2.5 + 3
        while True:
            self.spin_for(0.1)
            d = math.atan2(math.sin(self.pose[2] - start), math.cos(self.pose[2] - start))
            if abs(d) >= abs(target) - math.radians(5):
                print(f'  转到 {math.degrees(d):+.1f}°')
                return True
            if time.time() > t_end:
                print(f'  ⚠ 转弯超时，只转了 {math.degrees(d):+.1f}°')
                return False
            self.send(0, math.copysign(self.a.w, target))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--v', type=float, default=0.12)
    ap.add_argument('--w', type=float, default=0.4)
    ap.add_argument('--stop-dist', type=float, default=0.7)
    ap.add_argument('--back', action='store_true', help='原地掉头，倒着走一遍默认路线，回到起点')
    a = ap.parse_args()
    a.v = min(a.v, 0.2)
    a.w = min(a.w, 0.6)
    rclpy.init()
    n = Driver(a)
    t0 = time.time()
    while (n.pose is None or n.front is None) and time.time() - t0 < 5:
        n.spin_for(0.1)
    if n.pose is None or n.front is None:
        print('收不到 /lio_ekf_odom 或 /scan，不动')
        return
    print(f'前方最近 {n.front:.2f}m')
    plan = [('静止', 3), ('直走', 1.0), ('静止', 2), ('转', 90), ('静止', 2), ('直走', 0.8),
            ('静止', 2), ('转', -90), ('静止', 2), ('直走', 0.6), ('静止', 3)]
    if a.back:
        plan = [('静止', 3), ('转', 90), ('静止', 1), ('转', 90), ('静止', 2), ('直走', 0.7), ('静止', 2),
                ('转', 90), ('静止', 2), ('直走', 0.9), ('静止', 2), ('转', -90), ('静止', 2),
                ('直走', 1.1), ('静止', 3)]
    try:
        for kind, val in plan:
            print(f'[{time.time() - t0:5.1f}s] {kind} {val}')
            if kind == '静止':
                n.stop(val)
            elif kind == '直走':
                ok = n.forward(val)
                n.stop(0.5)
                if not ok:
                    break
            else:
                ok = n.turn(val)
                n.stop(0.5)
                if not ok:
                    break
    finally:
        n.stop(1.0)
        print(f'结束，用时 {time.time() - t0:.1f}s')
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
