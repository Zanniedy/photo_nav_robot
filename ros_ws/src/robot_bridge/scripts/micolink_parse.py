#!/usr/bin/env python3
"""MicoVIO MicoLink 实时解析

帧格式: EF | dev_id | sys_id | msg_id | seq | len | payload[len] | checksum
checksum = 帧头到 payload 末尾所有字节累加和 & 0xFF, 多字节字段小端。
0x56 中 9 个 float 的含义(位置/速度/姿态)是推测, 拿到官方文档后修改 decode_56。

用法:
  python3 micolink_parse.py /dev/ttyACM2            # 实时读串口, 默认 115200
  python3 micolink_parse.py /dev/ttyUSB0 -b 115200 --raw
  python3 micolink_parse.py --hexfile dump.txt      # 解析串口工具导出的十六进制文本
"""
import argparse
import fcntl
import os
import re
import struct
import sys
import termios
import time
import tty

HEAD = 0xEF
BAUDS = {9600: termios.B9600, 57600: termios.B57600, 115200: termios.B115200,
         230400: termios.B230400, 460800: termios.B460800, 921600: termios.B921600}


def open_serial(port, baud):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
    tty.setraw(fd)
    attr = termios.tcgetattr(fd)
    # 浏览器(Web Serial)会留下 PARMRK, 内核会把每个 0xFF 收成 FF FF, tty.setraw 不清它
    attr[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP |
                 termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON |
                 termios.IXOFF | termios.IXANY | termios.INPCK)
    attr[2] = (attr[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)) | termios.CS8
    attr[4] = attr[5] = BAUDS[baud]
    attr[6][termios.VMIN] = 0
    attr[6][termios.VTIME] = 1  # read 最多阻塞 0.1 s
    termios.tcsetattr(fd, termios.TCSANOW, attr)
    termios.tcflush(fd, termios.TCIFLUSH)
    # 网页(Web Serial)连接时拉高 DTR/RTS, 设备在 DTR 拉低时停止输出
    fcntl.ioctl(fd, termios.TIOCMBIS,
                struct.pack('I', termios.TIOCM_DTR | termios.TIOCM_RTS))
    return fd


def host_heartbeat(seq):
    """主机心跳, 照抄网页每秒发的帧: dev=0x01 sys=0x00 id=0x01 len=13。"""
    payload = struct.pack('<I', int(time.monotonic() * 1000) & 0xFFFFFFFF)
    payload += bytes([0x00, 0x00, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00])
    frame = bytes([HEAD, 0x01, 0x00, 0x01, seq & 0xFF, len(payload)]) + payload
    return frame + bytes([sum(frame) & 0xFF])


class Parser:
    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data):
        """喂入原始字节, 产出 (dev, sys, msg_id, seq, payload)。"""
        self.buf += data
        while True:
            i = self.buf.find(HEAD)
            if i < 0:
                self.buf.clear()
                return
            del self.buf[:i]
            if len(self.buf) < 6:
                return
            n = self.buf[5]
            if len(self.buf) < 7 + n:
                return
            frame = self.buf[:7 + n]
            if sum(frame[:-1]) & 0xFF != frame[-1]:
                self.bad += 1
                del self.buf[:1]  # 假帧头, 往后继续找
                continue
            del self.buf[:7 + n]
            yield frame[1], frame[2], frame[3], frame[4], bytes(frame[6:-1])


def decode_56(p):
    if len(p) != 56:
        return f"len={len(p)} {p.hex(' ')}"
    t1, t2, flag = struct.unpack_from('<IIi', p, 4)
    f = struct.unpack_from('<9f', p, 16)
    tail, q = struct.unpack_from('<HB', p, 52)
    return (f"t={t1}ms t2={t2}ms flag={flag} "
            f"pos=({f[0]:+.3f},{f[1]:+.3f},{f[2]:+.3f}) "
            f"vel=({f[3]:+.3f},{f[4]:+.3f},{f[5]:+.3f}) "
            f"att=({f[6]:+.3f},{f[7]:+.3f},{f[8]:+.3f}) "
            f"tail={tail} q={q} hdr={p[:4].hex(' ')}")


def decode_01(p):
    if len(p) < 8:
        return p.hex(' ')
    t, = struct.unpack_from('<I', p, 0)
    return f"t={t}ms ver?={p[4]}.{p[5]}.{p[6]} rest={p[7:].hex(' ')}"


def decode_59(p):
    if len(p) != 6:
        return p.hex(' ')
    st, t = struct.unpack('<HI', p)
    return f"status={st} t={t}ms"


DECODERS = {0x56: ('ODOM', decode_56), 0x01: ('HEARTBEAT', decode_01),
            0x59: ('STATUS', decode_59)}


class Printer:
    def __init__(self, raw, only):
        self.raw = raw
        self.only = only
        self.last_seq = None
        self.lost = 0
        self.count = {}

    def show(self, dev, sysid, mid, seq, p):
        if self.last_seq is not None:
            self.lost += (seq - self.last_seq - 1) & 0xFF
        self.last_seq = seq
        self.count[mid] = self.count.get(mid, 0) + 1
        if self.only is not None and mid not in self.only:
            return
        name, dec = DECODERS.get(mid, (f'MSG', None))
        body = dec(p) if dec and not self.raw else p.hex(' ')
        print(f"[{mid:#04x} {name:<9} seq={seq:3d}] {body}", flush=True)

    def summary(self, bad):
        cnt = ' '.join(f"{k:#04x}:{v}" for k, v in sorted(self.count.items()))
        return f"frames {cnt} | 丢包(按seq) {self.lost} | 校验失败 {bad}"


def main():
    ap = argparse.ArgumentParser(description='MicoVIO MicoLink 实时解析')
    ap.add_argument('port', nargs='?', default='/dev/serial/by-id/usb-MicoAir_MicoVIO_4fdb5d9202795825-if00')
    ap.add_argument('-b', '--baud', type=int, default=115200, choices=sorted(BAUDS))
    ap.add_argument('--raw', action='store_true', help='只打印 payload 十六进制')
    ap.add_argument('--only', help='只显示这些消息 ID, 如 56,01')
    ap.add_argument('--no-hb', action='store_true', help='不发送主机心跳')
    ap.add_argument('--hexfile', help='解析十六进制文本文件而不是串口')
    args = ap.parse_args()
    only = {int(x, 16) for x in args.only.split(',')} if args.only else None

    parser, pr = Parser(), Printer(args.raw, only)

    if args.hexfile:
        with open(args.hexfile) as fh:
            # 只取 2 位十六进制的 token, 跳过串口工具的时间戳行
            data = bytes(int(t, 16) for line in fh
                         if not re.match(r'^\s*\d+:\d+', line)
                         for t in line.split() if re.fullmatch(r'[0-9a-fA-F]{2}', t))
        for fr in parser.feed(data):
            pr.show(*fr)
        print(pr.summary(parser.bad), file=sys.stderr)
        return

    fd = open_serial(args.port, args.baud)
    print(f"监听 {args.port} @ {args.baud}, Ctrl+C 退出", file=sys.stderr)
    last_rx = time.time()
    hb_seq, next_hb = 0, 0.0
    try:
        while True:
            if not args.no_hb and time.monotonic() >= next_hb:
                os.write(fd, host_heartbeat(hb_seq))
                hb_seq += 1
                next_hb = time.monotonic() + 1.0
            data = os.read(fd, 4096)
            if data:
                last_rx = time.time()
                for fr in parser.feed(data):
                    pr.show(*fr)
            elif time.time() - last_rx > 3:
                print("3 秒没有收到数据...", file=sys.stderr)
                last_rx = time.time()
    except KeyboardInterrupt:
        pass
    finally:
        os.close(fd)
        print('\n' + pr.summary(parser.bad), file=sys.stderr)


if __name__ == '__main__':
    main()
