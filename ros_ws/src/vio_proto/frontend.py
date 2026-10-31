#!/usr/bin/env python3
"""自研 VIO 前端原型：单目特征跟踪（先在本机拿相机试，不依赖 ROS）

做的事（每帧）：
  1. 跟踪：上一帧的点 KLT 金字塔光流跟到这一帧，再反向跟回去，往返误差 > fb_max 的扔掉
  2. 几何剔除：有内参就去畸变后用本质矩阵 RANSAC，没内参用基础矩阵 RANSAC
  3. 补点：按网格（grid×grid）补，每格最多 per_cell 个；只要「两个方向都有梯度」的点
     （结构张量 λmin/λmax ≥ min_ratio），格栅吊顶这种横条边缘点不要——它们只约束垂直于边缘的运动，
     还会沿边缘滑（孔径问题）
  4. 统计：点数、平均跟踪长度、往返 / RANSAC 剔除率、帧间视差、耗时；窗口里画轨迹

  python3 frontend.py --device /dev/v4l/by-id/usb-RYS_USB_Camera_200901010001-video-index0 \
      --calib ~/max_robot/calib/vio_camera_info.yaml
  python3 frontend.py --video xxx.mp4         # 也可以读视频 / 图片目录（--images）
  python3 frontend.py --record /tmp/vio.avi   # 同时把原始画面存成视频（MJPG），之后离线反复调参
  窗口里按键：q 退出，r 清空重来，e 切换「只要角点」/ 普通 GFTT 对比
"""
import argparse
import glob
import os
import time

import cv2
import numpy as np
import yaml


def load_calib(path):
    with open(os.path.expanduser(path)) as f:
        c = yaml.safe_load(f)
    K = np.array(c['camera_matrix']['data'], dtype=np.float64).reshape(3, 3)
    D = np.array(c['distortion_coefficients']['data'], dtype=np.float64)
    return K, D, (c['image_width'], c['image_height'])


def corner_ratio(gray, pts, win=7):
    """每个点的结构张量 λmin/λmax（1 = 各向同性角点，≈0 = 边缘）"""
    g = gray.astype(np.float32)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
    a = cv2.boxFilter(gx * gx, -1, (win, win))
    b = cv2.boxFilter(gx * gy, -1, (win, win))
    c = cv2.boxFilter(gy * gy, -1, (win, win))
    x = np.clip(pts[:, 0].round().astype(int), 0, g.shape[1] - 1)
    y = np.clip(pts[:, 1].round().astype(int), 0, g.shape[0] - 1)
    A, B, C = a[y, x], b[y, x], c[y, x]
    tr, det = A + C, A * C - B * B
    disc = np.sqrt(np.maximum(tr * tr / 4 - det, 0))
    lmax, lmin = tr / 2 + disc, tr / 2 - disc
    return lmin / np.maximum(lmax, 1e-9)


class Tracker:
    def __init__(self, a, K=None, D=None):
        self.a = a
        self.K, self.D = K, D
        self.prev = None
        self.pts = np.empty((0, 2), np.float32)
        self.ids = np.empty(0, np.int64)
        self.age = np.empty(0, np.int32)
        self.hist = {}            # id → 最近几帧位置（画轨迹）
        self.next_id = 0
        self.corner_only = True
        self.stat = {}

    def reset(self):
        self.__init__(self.a, self.K, self.D)

    def undist(self, p):
        if self.K is None:
            return p
        return cv2.undistortPoints(p.reshape(-1, 1, 2), self.K, self.D).reshape(-1, 2)

    def step(self, gray):
        a = self.a
        t0 = time.perf_counter()
        st = {'tracked': 0, 'fb_drop': 0, 'ransac_drop': 0, 'new': 0, 'parallax': 0.0, 'fb_p50': 0.0, 'fb_p90': 0.0}
        if self.prev is not None and len(self.pts):
            lk = dict(winSize=(a.win, a.win), maxLevel=a.levels,
                      criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
            p1, s1, _ = cv2.calcOpticalFlowPyrLK(self.prev, gray, self.pts, None, **lk)
            p0r, s2, _ = cv2.calcOpticalFlowPyrLK(gray, self.prev, p1, None, **lk)
            fb = np.linalg.norm(self.pts - p0r, axis=1)
            h, w = gray.shape
            inb = (p1[:, 0] >= 0) & (p1[:, 0] < w) & (p1[:, 1] >= 0) & (p1[:, 1] < h)
            ok = (s1.ravel() == 1) & (s2.ravel() == 1) & (fb < a.fb_max) & inb
            st['fb_drop'] = int(len(ok) - ok.sum())
            good = (s1.ravel() == 1) & (s2.ravel() == 1)
            st['fb_p50'] = float(np.median(fb[good])) if good.any() else 0.0
            st['fb_p90'] = float(np.percentile(fb[good], 90)) if good.any() else 0.0
            p_prev, p_cur = self.pts[ok], p1[ok]
            keep = np.flatnonzero(ok)
            if len(p_cur) >= 8:
                u0, u1 = self.undist(p_prev), self.undist(p_cur)
                if self.K is not None:
                    _, m = cv2.findEssentialMat(u0, u1, np.eye(3), cv2.RANSAC, 0.999, a.ransac_px / self.K[0, 0])
                else:
                    _, m = cv2.findFundamentalMat(p_prev, p_cur, cv2.FM_RANSAC, a.ransac_px, 0.999)
                if m is not None:
                    m = m.ravel().astype(bool)
                    st['ransac_drop'] = int(len(m) - m.sum())
                    keep, p_prev, p_cur = keep[m], p_prev[m], p_cur[m]
            if len(p_cur):
                st['parallax'] = float(np.median(np.linalg.norm(p_cur - p_prev, axis=1)))
            self.pts = p_cur.astype(np.float32)
            self.ids = self.ids[keep]
            self.age = self.age[keep] + 1
            st['tracked'] = len(self.pts)
        self.add_new(gray, st)
        for i, p in zip(self.ids, self.pts):
            self.hist.setdefault(int(i), []).append(tuple(p))
            self.hist[int(i)] = self.hist[int(i)][-15:]
        alive = set(int(i) for i in self.ids)
        self.hist = {k: v for k, v in self.hist.items() if k in alive}
        self.prev = gray
        st['ms'] = (time.perf_counter() - t0) * 1000
        st['n'] = len(self.pts)
        st['age'] = float(self.age.mean()) if len(self.age) else 0.0
        self.stat = st
        return st

    def add_new(self, gray, st):
        a = self.a
        h, w = gray.shape
        cw, ch = w / a.grid, h / a.grid
        cnt = np.zeros((a.grid, a.grid), int)
        mask = np.full(gray.shape, 255, np.uint8)
        for p in self.pts:
            cx, cy = min(int(p[0] / cw), a.grid - 1), min(int(p[1] / ch), a.grid - 1)
            cnt[cy, cx] += 1
            cv2.circle(mask, (int(p[0]), int(p[1])), a.min_dist, 0, -1)
        need = a.grid * a.grid * a.per_cell - len(self.pts)
        if need <= 0:
            return
        cand = cv2.goodFeaturesToTrack(gray, maxCorners=need * 6, qualityLevel=0.005,
                                       minDistance=a.min_dist, mask=mask, blockSize=7)
        if cand is None:
            return
        cand = cand.reshape(-1, 2)
        if self.corner_only:
            cand = cand[corner_ratio(gray, cand) >= a.min_ratio]
        new = []
        for p in cand:   # GFTT 已按质量排好
            cx, cy = min(int(p[0] / cw), a.grid - 1), min(int(p[1] / ch), a.grid - 1)
            if cnt[cy, cx] < a.per_cell:
                cnt[cy, cx] += 1
                new.append(p)
        if not new:
            return
        new = np.array(new, np.float32)
        if len(new) > 2:
            cv2.cornerSubPix(gray, new.reshape(-1, 1, 2), (5, 5), (-1, -1),
                             (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03))
        self.pts = np.vstack([self.pts, new])
        self.ids = np.concatenate([self.ids, np.arange(self.next_id, self.next_id + len(new))])
        self.age = np.concatenate([self.age, np.zeros(len(new), np.int32)])
        self.next_id += len(new)
        st['new'] = len(new)

    def draw(self, frame, fps):
        img = frame.copy()
        for i, p in zip(self.ids, self.pts):
            h = self.hist.get(int(i), [])
            for q0, q1 in zip(h, h[1:]):
                cv2.line(img, (int(q0[0]), int(q0[1])), (int(q1[0]), int(q1[1])), (0, 200, 255), 1)
        for p, ag in zip(self.pts, self.age):
            col = (0, 255, 0) if ag >= 10 else (0, 255, 255) if ag >= 3 else (0, 0, 255)
            cv2.circle(img, (int(p[0]), int(p[1])), 3, col, -1)
        s = self.stat
        lines = [f"{'corner-only' if self.corner_only else 'plain GFTT'}  {fps:.0f}fps  {s.get('ms', 0):.1f}ms",
                 f"pts {s.get('n', 0)}  tracked {s.get('tracked', 0)}  new {s.get('new', 0)}  age {s.get('age', 0):.1f}",
                 f"drop fb {s.get('fb_drop', 0)} ransac {s.get('ransac_drop', 0)}  parallax {s.get('parallax', 0):.1f}px"]
        for k, t in enumerate(lines):
            cv2.putText(img, t, (8, 20 + 20 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
            cv2.putText(img, t, (8, 20 + 20 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        return img


def frames(a):
    if a.images:
        for f in sorted(glob.glob(os.path.join(a.images, '*'))):
            img = cv2.imread(f)
            if img is not None:
                yield img
        return
    cap = cv2.VideoCapture(a.video if a.video else a.device, cv2.CAP_ANY if a.video else cv2.CAP_V4L2)
    if not a.video:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
        cap.set(cv2.CAP_PROP_FPS, a.fps)
    while True:
        ok, f = cap.read()
        if not ok:
            if a.video:
                return
            continue
        yield f


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--device', default='/dev/v4l/by-id/usb-RYS_USB_Camera_200901010001-video-index0')
    ap.add_argument('--video')
    ap.add_argument('--images')
    ap.add_argument('--width', type=int, default=640)
    ap.add_argument('--height', type=int, default=480)
    ap.add_argument('--fps', type=int, default=60)
    ap.add_argument('--calib', help='camera_info yaml（有就去畸变后做本质矩阵 RANSAC）')
    ap.add_argument('--grid', type=int, default=8)
    ap.add_argument('--per-cell', type=int, default=3)
    ap.add_argument('--min-dist', type=int, default=15)
    ap.add_argument('--min-ratio', type=float, default=0.15, help='λmin/λmax 门限，越大越只留真角点')
    ap.add_argument('--win', type=int, default=21)
    ap.add_argument('--levels', type=int, default=3)
    ap.add_argument('--fb-max', type=float, default=1.0, help='往返误差门限 px')
    ap.add_argument('--ransac-px', type=float, default=1.5)
    ap.add_argument('--record', help='把原始画面存成这个视频文件（MJPG .avi）')
    ap.add_argument('--no-gui', action='store_true')
    ap.add_argument('--seconds', type=float, default=0, help='--no-gui 时跑多久，0 = 一直跑')
    a = ap.parse_args()
    K = D = None
    if a.calib:
        K, D, _ = load_calib(a.calib)
    tr = Tracker(a, K, D)
    t_last, fps, t0, log_t = time.time(), 0.0, time.time(), time.time()
    agg = []
    writer = None
    for f in frames(a):
        gray = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        if writer is None and a.record:
            writer = cv2.VideoWriter(a.record, cv2.VideoWriter_fourcc(*'MJPG'), a.fps, (f.shape[1], f.shape[0]))
        if writer is not None:
            writer.write(f)
        st = tr.step(gray)
        st['bright'] = float(gray.mean())
        now = time.time()
        fps = 0.9 * fps + 0.1 / max(now - t_last, 1e-6)
        t_last = now
        agg.append(st)
        if now - log_t >= 1.0:
            m = lambda k: np.mean([s[k] for s in agg])
            print(f"[{now - t0:5.1f}s] pts {m('n'):.0f} 新增 {m('new'):.1f}/帧 寿命 {m('age'):.1f}帧 "
                  f"往返丢 {m('fb_drop'):.1f}（误差 p50 {m('fb_p50'):.2f} p90 {m('fb_p90'):.2f}px）RANSAC 丢 {m('ransac_drop'):.1f} 视差 {m('parallax'):.1f}px "
                  f"亮度 {m('bright'):.0f} {'角点' if tr.corner_only else 'GFTT'} "
                  f"{m('ms'):.1f}ms {fps:.0f}fps", flush=True)
            agg, log_t = [], now
        if a.no_gui:
            if a.seconds and now - t0 > a.seconds:
                break
            continue
        cv2.imshow('vio frontend', tr.draw(f, fps))
        k = cv2.waitKey(1) & 0xFF
        if k == ord('q'):
            break
        if k == ord('r'):
            tr.reset()
        if k == ord('e'):
            tr.corner_only = not tr.corner_only
            tr.pts = tr.pts[:0]; tr.ids = tr.ids[:0]; tr.age = tr.age[:0]


if __name__ == '__main__':
    main()
