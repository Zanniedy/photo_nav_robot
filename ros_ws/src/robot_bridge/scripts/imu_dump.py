#!/usr/bin/env python3
"""读底盘 MCU 上行 IMU 数据（上位机通信接口文档 v1.0：下行 19B，上行 42B @1kHz，921600 8N1）。

只发 EN=0 心跳（底盘在线但输出 0，不会动），解析上行帧，每秒打印一行，Ctrl+C 结束时打印汇总。
要独占串口：先停掉 robot_bridge（网页状态页停 base）。不依赖 ROS / pyserial。

  python3 imu_dump.py                         # 默认 by-id 串口
  python3 imu_dump.py --csv /tmp/imu.csv      # 同时存每一帧
  python3 imu_dump.py --raw                   # 每帧都打印（1kHz，刷屏）
  python3 imu_dump.py --selftest              # 不接硬件，用文档第 11 节示例帧校验 CRC 和解析
"""
import argparse
import math
import os
import select
import struct
import sys
import termios
import time

DEV = "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
UP_LEN = 42
UP_FMT = "<10f"   # Yaw, Yaw_Speed, Pitch, Roll, Acc[3], Gyro[3]
FIELDS = ["yaw", "yaw_speed", "pitch", "roll", "ax", "ay", "az", "gx", "gy", "gz"]


def crc16(data):
    """DJI/RM CRC16：反射多项式 0x8408，初值 0xFFFF，无输出异或。"123456789" → 0x6F91"""
    c = 0xFFFF
    for b in data:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
    return c


def down_frame(en=0, vy=0.0, wz=0.0, m1=0.0, m2=0.0):
    d = struct.pack("<B4f", en, vy, wz, m1, m2)
    return d + struct.pack("<H", crc16(d))


def parse_up(buf):
    """buf 至少 42 字节；CRC 过返回 10 个 float，否则 None"""
    if crc16(buf[:40]) != (buf[40] | buf[41] << 8):
        return None
    v = struct.unpack(UP_FMT, bytes(buf[:40]))
    if not all(math.isfinite(x) for x in v):
        return None
    return v


class Stat:
    """在线均值/方差/极值（Welford）"""
    def __init__(self):
        self.n, self.mean, self.m2 = 0, 0.0, 0.0
        self.lo, self.hi = math.inf, -math.inf

    def add(self, x):
        self.n += 1
        d = x - self.mean
        self.mean += d / self.n
        self.m2 += d * (x - self.mean)
        self.lo, self.hi = min(self.lo, x), max(self.hi, x)

    @property
    def std(self):
        return math.sqrt(self.m2 / (self.n - 1)) if self.n > 1 else 0.0


def open_serial(dev, baud):
    fd = os.open(dev, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    speed = getattr(termios, f"B{baud}")
    a = termios.tcgetattr(fd)
    a[0] = 0                                                   # iflag
    a[1] = 0                                                   # oflag
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL        # 8N1，无流控
    a[3] = 0                                                   # lflag：raw
    a[4] = a[5] = speed
    a[6][termios.VMIN], a[6][termios.VTIME] = 0, 0
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def selftest():
    frames = {   # 文档 11.2
        "静止水平": "00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 "
                    "C3 F5 1C 41 00 00 00 00 00 00 00 00 00 00 00 00 0F 34",
        "Yaw=90": "00 00 B4 42 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 "
                  "C3 F5 1C 41 00 00 00 00 00 00 00 00 00 00 00 00 F5 CB",
        "混合": "79 E9 F6 42 66 66 36 C2 00 00 48 C1 00 00 E8 40 8F C2 F5 3D 7B 14 AE BE "
                "E1 7A 1C 41 00 00 C0 3F 00 00 10 C0 66 66 36 42 19 FE",
    }
    ok = crc16(b"123456789") == 0x6F91
    print(f"CRC 测试向量 0x{crc16(b'123456789'):04X} {'OK' if ok else 'FAIL'}")
    for name, h in frames.items():
        v = parse_up(bytearray.fromhex(h.replace(" ", "")))
        ok &= v is not None
        print(f"{name:8s}", "CRC FAIL" if v is None else " ".join(f"{k}={x:.3f}" for k, x in zip(FIELDS, v)))
    # 下行：文档 11.1 停车帧
    stop = down_frame()
    ok &= stop.hex().upper().endswith("E337")
    print("停车帧", stop.hex(" ").upper())
    # 重同步：前面塞 3 个垃圾字节，后面两帧连着
    stream = bytearray(b"\x12\x34\x56") + bytearray.fromhex(frames["Yaw=90"]) * 2
    got = []
    while len(stream) >= UP_LEN:
        v = parse_up(stream)
        if v is None:
            del stream[0]
        else:
            got.append(v[0])
            del stream[:UP_LEN]
    ok &= got == [90.0, 90.0]
    print("重同步", got)
    print("全部通过" if ok else "有失败")
    return 0 if ok else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dev", default=DEV)
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--csv", help="每帧写一行：host_t,yaw,...,gz")
    ap.add_argument("--raw", action="store_true", help="每帧都打印")
    ap.add_argument("--duration", type=float, default=0, help="秒，0 = 一直跑到 Ctrl+C")
    ap.add_argument("--selftest", action="store_true")
    args = ap.parse_args()
    if args.selftest:
        return selftest()

    fd = open_serial(args.dev, args.baud)
    csv = open(args.csv, "w") if args.csv else None
    if csv:
        csv.write("host_t," + ",".join(FIELDS) + "\n")
    print(f"{args.dev} @ {args.baud}，发 EN=0 心跳；静止放着别动看漂移和噪声。Ctrl+C 结束")

    hb = down_frame()                     # EN=0：在线但不动
    buf = bytearray()
    t0 = time.monotonic()
    next_hb = t0
    next_print = t0 + 1.0
    total, bad_bytes, sec_frames = 0, 0, 0
    first = None                          # (t, yaw) 第一帧，算漂移
    last = None
    last_t = None
    gaps = Stat()                         # 帧间隔 ms（主机收到时刻，USB 批量到达会很抖，只看大概）
    all_st = {k: Stat() for k in FIELDS}
    sec_st = {k: Stat() for k in FIELDS}
    try:
        while True:
            now = time.monotonic()
            if args.duration and now - t0 > args.duration:
                break
            if now >= next_hb:            # 每 20ms 一帧，一次 write 写完
                os.write(fd, hb)
                next_hb += 0.02
                if next_hb < now:
                    next_hb = now + 0.02
            r, _, _ = select.select([fd], [], [], max(0.0, min(next_hb, next_print) - time.monotonic()))
            if r:
                buf += os.read(fd, 4096)
            while len(buf) >= UP_LEN:
                v = parse_up(buf)
                if v is None:
                    del buf[0]
                    bad_bytes += 1
                    continue
                del buf[:UP_LEN]
                t = time.monotonic()
                total += 1
                sec_frames += 1
                if first is None:
                    first = (t, v[0])
                last = (t, v[0])
                if last_t is not None:
                    gaps.add((t - last_t) * 1000)
                last_t = t
                for k, x in zip(FIELDS, v):
                    all_st[k].add(x)
                    sec_st[k].add(x)
                if csv:
                    csv.write(f"{t - t0:.6f}," + ",".join(f"{x:.6f}" for x in v) + "\n")
                if args.raw:
                    print(" ".join(f"{k}={x:+9.3f}" for k, x in zip(FIELDS, v)))
            if time.monotonic() >= next_print:
                next_print += 1.0
                el = time.monotonic() - t0
                if sec_frames == 0:
                    print(f"[{el:5.0f}s] 没收到合法帧（丢弃字节 {bad_bytes}）。"
                          "检查：robot_bridge 是否已停、波特率、MCU 是否新固件（旧固件 115200/10B）")
                else:
                    s = sec_st
                    acc = math.sqrt(s["ax"].mean ** 2 + s["ay"].mean ** 2 + s["az"].mean ** 2)
                    print(f"[{el:5.0f}s] {sec_frames:4d}Hz 丢弃字节 {bad_bytes} | "
                          f"yaw {s['yaw'].mean:+9.3f}° | yaw_spd {s['yaw_speed'].mean:+7.3f}±{s['yaw_speed'].std:.3f}°/s | "
                          f"pitch {s['pitch'].mean:+6.2f} roll {s['roll'].mean:+6.2f} | "
                          f"|acc| {acc:.3f} | gyro ({s['gx'].mean:+.2f},{s['gy'].mean:+.2f},{s['gz'].mean:+.2f})"
                          f"±({s['gx'].std:.2f},{s['gy'].std:.2f},{s['gz'].std:.2f})")
                sec_frames = 0
                sec_st = {k: Stat() for k in FIELDS}
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):                # 退出前再发几帧 EN=0
            os.write(fd, hb)
            time.sleep(0.02)
        os.close(fd)
        if csv:
            csv.close()

    if total < 2:
        print(f"\n共 {total} 帧，没法统计")
        return 1
    dur = last[0] - first[0]
    print(f"\n=== 汇总：{total} 帧 / {dur:.1f}s = {total / dur:.0f}Hz，丢弃字节 {bad_bytes} ===")
    print(f"主机侧帧间隔 ms：均值 {gaps.mean:.2f} 标准差 {gaps.std:.2f} 最大 {gaps.hi:.1f}")
    print(f"yaw 漂移（首尾差，静止时就是零漂）：{last[1] - first[1]:+.3f}° / {dur:.1f}s = "
          f"{(last[1] - first[1]) / dur * 60:+.2f}°/min")
    print(f"{'字段':10s} {'均值':>10s} {'标准差':>9s} {'最小':>10s} {'最大':>10s}")
    for k in FIELDS:
        s = all_st[k]
        print(f"{k:10s} {s.mean:+10.4f} {s.std:9.4f} {s.lo:+10.4f} {s.hi:+10.4f}")
    a = all_st
    print(f"|acc 均值| = {math.sqrt(a['ax'].mean**2 + a['ay'].mean**2 + a['az'].mean**2):.4f}（应≈9.81）；"
          f"yaw_speed + gz 均值 = {a['yaw_speed'].mean + a['gz'].mean:+.4f}（文档说两者反号，应≈0）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
