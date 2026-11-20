#!/usr/bin/env python3
"""生成 Max_robot 多分辨率高清 PNG 启动图标（纯标准库 + NumPy，无第三方图像库依赖）。"""
from pathlib import Path
import struct
import zlib

import numpy as np

# 5x7 点阵字模，用于在图标底部清晰印上 "MAX_ROBOT"
FONT_5X7 = {
    'M': ['10001', '11011', '10101', '10001', '10001', '10001', '10001'],
    'A': ['01110', '10001', '10001', '11111', '10001', '10001', '10001'],
    'X': ['10001', '10001', '01010', '00100', '01010', '10001', '10001'],
    '_': ['00000', '00000', '00000', '00000', '00000', '00000', '11111'],
    'R': ['11110', '10001', '10001', '11110', '10100', '10010', '10001'],
    'O': ['01110', '10001', '10001', '10001', '10001', '10001', '01110'],
    'B': ['11110', '10001', '10001', '11110', '10001', '10001', '11110'],
    'T': ['11111', '00100', '00100', '00100', '00100', '00100', '00100'],
}


def _png_chunk(tag: bytes, data: bytes) -> bytes:
    crc = zlib.crc32(tag + data) & 0xFFFFFFFF
    return struct.pack('!I', len(data)) + tag + data + struct.pack('!I', crc)


def encode_rgba_png(rgba: np.ndarray) -> bytes:
    h, w, c = rgba.shape
    assert c == 4
    ihdr = struct.pack('!IIBBBBB', w, h, 8, 6, 0, 0, 0)
    scanlines = b''.join(b'\x00' + rgba[row].tobytes() for row in range(h))
    idat = zlib.compress(scanlines, level=9)
    return (
        b'\x89PNG\r\n\x1a\n'
        + _png_chunk(b'IHDR', ihdr)
        + _png_chunk(b'IDAT', idat)
        + _png_chunk(b'IEND', b'')
    )


def _rounded_rect_mask(xx: np.ndarray, yy: np.ndarray, x0: float, y0: float, x1: float, y1: float, r: float) -> np.ndarray:
    cx = np.clip(xx, x0 + r, x1 - r)
    cy = np.clip(yy, y0 + r, y1 - r)
    return ((xx - cx) ** 2 + (yy - cy) ** 2) <= (r ** 2)


def render_max_robot_icon(size: int) -> np.ndarray:
    # 2x 超采样抗锯齿
    ss = 2
    n = size * ss
    yy, xx = np.mgrid[0:n, 0:n].astype(np.float32) / float(n)
    img = np.zeros((n, n, 4), dtype=np.uint8)

    # 1. 圆角深色科技底板
    bg_mask = _rounded_rect_mask(xx, yy, 0.03, 0.03, 0.97, 0.97, 0.21)
    grad = np.clip((yy - 0.03) / 0.94, 0.0, 1.0)
    img[..., 0] = (18 * (1.0 - grad) + 10 * grad).astype(np.uint8)
    img[..., 1] = (30 * (1.0 - grad) + 18 * grad).astype(np.uint8)
    img[..., 2] = (48 * (1.0 - grad) + 32 * grad).astype(np.uint8)
    img[..., 3] = np.where(bg_mask, 255, 0).astype(np.uint8)

    # 2. 顶部 MID-70 激光雷达圆顶与扫描光环
    lidar_dome = _rounded_rect_mask(xx, yy, 0.38, 0.12, 0.62, 0.24, 0.05)
    img[lidar_dome] = (0, 212, 255, 255)
    lidar_neck = _rounded_rect_mask(xx, yy, 0.44, 0.22, 0.56, 0.28, 0.01)
    img[lidar_neck] = (80, 110, 140, 255)

    # 3. 机器人头部金属外壳
    head_outer = _rounded_rect_mask(xx, yy, 0.20, 0.27, 0.80, 0.69, 0.11)
    img[head_outer] = (230, 238, 248, 255)

    # 两侧耳部传感器模块
    ear_l = _rounded_rect_mask(xx, yy, 0.14, 0.40, 0.21, 0.56, 0.03)
    ear_r = _rounded_rect_mask(xx, yy, 0.79, 0.40, 0.86, 0.56, 0.03)
    img[ear_l | ear_r] = (0, 188, 235, 255)

    # 4. 黑色面罩与青色发光双眼
    visor = _rounded_rect_mask(xx, yy, 0.26, 0.34, 0.74, 0.59, 0.07)
    img[visor] = (15, 23, 36, 255)

    eye_l = ((xx - 0.38) ** 2 + (yy - 0.46) ** 2) <= (0.055 ** 2)
    eye_r = ((xx - 0.62) ** 2 + (yy - 0.46) ** 2) <= (0.055 ** 2)
    img[eye_l | eye_r] = (0, 235, 255, 255)

    smile = _rounded_rect_mask(xx, yy, 0.43, 0.535, 0.57, 0.555, 0.01)
    img[smile] = (0, 235, 255, 255)

    # 5. 底部 "MAX_ROBOT" 像素徽标
    label = 'MAX_ROBOT'
    cols = len(label) * 6 - 1
    rows = 7
    box_x0, box_x1 = 0.13, 0.87
    box_y0, box_y1 = 0.76, 0.89
    cell_w = (box_x1 - box_x0) / cols
    cell_h = (box_y1 - box_y0) / rows

    for ch_idx, ch in enumerate(label):
        glyph = FONT_5X7[ch]
        for r_idx, row_str in enumerate(glyph):
            for c_idx, bit in enumerate(row_str):
                if bit != '1':
                    continue
                gx0 = box_x0 + (ch_idx * 6 + c_idx) * cell_w
                gy0 = box_y0 + r_idx * cell_h
                px_mask = (xx >= gx0) & (xx <= gx0 + cell_w * 0.92) & (yy >= gy0) & (yy <= gy0 + cell_h * 0.92)
                img[px_mask] = (0, 230, 255, 255) if ch_idx < 3 else (235, 242, 250, 255)

    # 2x2 盒式下采样抗锯齿
    down = img.reshape((size, ss, size, ss, 4)).mean(axis=(1, 3)).round().astype(np.uint8)
    return down


def main() -> None:
    repo = Path(__file__).resolve().parents[1]
    targets = {
        repo / 'mobile_app/assets/icon/max_robot_icon.png': 512,
        repo / 'mobile_app/android/app/src/main/res/mipmap-mdpi/ic_launcher.png': 48,
        repo / 'mobile_app/android/app/src/main/res/mipmap-hdpi/ic_launcher.png': 72,
        repo / 'mobile_app/android/app/src/main/res/mipmap-xhdpi/ic_launcher.png': 96,
        repo / 'mobile_app/android/app/src/main/res/mipmap-xxhdpi/ic_launcher.png': 144,
        repo / 'mobile_app/android/app/src/main/res/mipmap-xxxhdpi/ic_launcher.png': 192,
    }
    for out_path, sz in targets.items():
        out_path.parent.mkdir(parents=True, exist_ok=True)
        rgba = render_max_robot_icon(sz)
        out_path.write_bytes(encode_rgba_png(rgba))
        print(f'Generated {out_path.relative_to(repo)} ({sz}x{sz})')


if __name__ == '__main__':
    main()
