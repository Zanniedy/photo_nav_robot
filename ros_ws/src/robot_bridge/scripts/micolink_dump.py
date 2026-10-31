#!/usr/bin/env python3
"""MicoVIO 原始帧录制：每帧一行 csv（收到时刻、msg_id、seq、payload hex），用来离线找字段含义
  python3 micolink_dump.py --duration 60 --out /tmp/vio_raw.csv [--enable 10,00,01]
  --enable：连接后发一条 0x02 配置帧（网页连上后发过 10 00 01，之后设备多出 10Hz 的 0x5a）
"""
import argparse, csv, os, struct, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import micolink_parse as m

DEV = '/dev/serial/by-id/usb-MicoAir_MicoVIO_4fdb5d9202795825-if00'

def cfg_frame(seq, body):
    p = bytes(body) + bytes(18 - len(body))
    f = bytes([0xEF, 0x01, 0x00, 0x02, seq & 0xFF, len(p)]) + p
    return f + bytes([sum(f) & 0xFF])

ap = argparse.ArgumentParser()
ap.add_argument('--duration', type=float, default=10)
ap.add_argument('--out', default='/tmp/vio_raw.csv')
ap.add_argument('--enable', help='0x02 载荷，逗号分隔十六进制')
a = ap.parse_args()
fd = m.open_serial(DEV, 115200)
p = m.Parser(); hb = 0; nxt = 0; t0 = time.time(); cnt = {}
if a.enable:
    os.write(fd, m.host_heartbeat(hb)); hb += 1; nxt = time.monotonic() + 1
    os.write(fd, cfg_frame(0, [int(x, 16) for x in a.enable.split(',')]))
with open(a.out, 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['t', 'id', 'seq', 'hex'])
    while time.time() - t0 < a.duration:
        if time.monotonic() >= nxt:
            os.write(fd, m.host_heartbeat(hb)); hb += 1; nxt = time.monotonic() + 1
        d = os.read(fd, 4096)
        now = time.time()
        for dev, sysid, mid, seq, pl in p.feed(d):
            cnt[mid] = cnt.get(mid, 0) + 1
            w.writerow([f'{now:.4f}', mid, seq, pl.hex()])
os.close(fd)
print(' '.join(f'{k:#04x}:{v}' for k, v in sorted(cnt.items())), '校验失败', p.bad)
