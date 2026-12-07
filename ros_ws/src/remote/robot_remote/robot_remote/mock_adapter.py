import math
from pathlib import Path
import struct
import threading
import time
from typing import Any, Callable

import numpy as np

from robot_remote.map_store import encode_grid_zlib_b64


class MockSupervisor:
    """无硬件联调监管器，配合 MockAdapter 模拟建图与导航进程生命周期。"""

    def __init__(self):
        self._lock = threading.RLock()
        self._active: str | None = None
        self._started_at: float = 0.0

    def start_mapping(self, staging_dir: Path) -> None:
        del staging_dir
        with self._lock:
            self._active = 'mapping'
            self._started_at = time.monotonic()

    def start_navigation(self, map_dir: Path, map_yaml: Path) -> None:
        del map_dir, map_yaml
        with self._lock:
            self._active = 'navigation'
            self._started_at = time.monotonic()

    def stop_active(self) -> None:
        with self._lock:
            self._active = None

    def active_group(self) -> str | None:
        with self._lock:
            return self._active

    def active_elapsed(self) -> float:
        with self._lock:
            if self._active is None:
                return 0.0
            return time.monotonic() - self._started_at

    def poll_unexpected_exit(self) -> tuple[str, int] | None:
        return None


def _build_synthetic_world(width: int = 160, height: int = 120) -> np.ndarray:
    """生成带外墙和内部隔断的室内真值栅格（0 空闲，100 障碍墙体）。"""
    gt = np.zeros((height, width), dtype=np.int8)
    gt[0, :] = 100
    gt[-1, :] = 100
    gt[:, 0] = 100
    gt[:, -1] = 100
    # 房间隔墙与门洞
    gt[25:95, 80] = 100
    gt[52:68, 80] = 0
    gt[60, 20:65] = 100
    return gt


class MockAdapter:
    """无硬件运动学与 2D 激光探索仿真器，供手机 App 离线联调与 E2E 测试。"""

    def __init__(
        self,
        supervisor: MockSupervisor,
        resolution: float = 0.10,
        goal_speed_mps: float = 0.8,
        relocalize_delay_s: float = 0.6,
    ):
        self._sup = supervisor
        self._res = float(resolution)
        self._width = 160
        self._height = 120
        self._origin_x = -8.0
        self._origin_y = -6.0
        self._world_gt = _build_synthetic_world(self._width, self._height)
        self._observed = np.full((self._height, self._width), -1, dtype=np.int8)

        self._lock = threading.RLock()
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._vx = 0.0
        self._wz = 0.0
        self._estop = False
        self._grid_seq = 0
        self._last_group: str | None = None

        self._goal_speed = float(goal_speed_mps)
        self._reloc_delay = float(relocalize_delay_s)
        self._goal: tuple[int, float, float, float, Callable[[bool, str], None]] | None = None
        self._goal_seq = 0
        self._pending_initial_pose: tuple[float, float, float] | None = None

        self._stop_ev = threading.Event()
        self._thread = threading.Thread(target=self._sim_loop, daemon=True)
        self._thread.start()

    def close(self) -> None:
        self._stop_ev.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)

    def _sim_loop(self) -> None:
        dt = 0.05
        while not self._stop_ev.wait(dt):
            done_cb: tuple[Callable[[bool, str], None], bool, str] | None = None
            with self._lock:
                grp = self._sup.active_group()
                if grp == 'mapping' and self._last_group != 'mapping':
                    self._observed.fill(-1)
                    self._reveal_around_locked()
                self._last_group = grp

                if self._estop:
                    continue

                if self._goal is not None:
                    _, gx, gy, gyaw, cb = self._goal
                    dx = gx - self._x
                    dy = gy - self._y
                    dist = math.hypot(dx, dy)
                    step = self._goal_speed * dt
                    if dist <= max(0.05, step):
                        self._x, self._y, self._yaw = gx, gy, gyaw
                        self._goal = None
                        done_cb = (cb, True, 'arrived')
                    else:
                        heading = math.atan2(dy, dx)
                        self._yaw = heading
                        self._x += (dx / dist) * step
                        self._y += (dy / dist) * step
                elif self._vx != 0.0 or self._wz != 0.0:
                    self._yaw = math.atan2(
                        math.sin(self._yaw + self._wz * dt),
                        math.cos(self._yaw + self._wz * dt),
                    )
                    self._x += self._vx * math.cos(self._yaw) * dt
                    self._y += self._vx * math.sin(self._yaw) * dt

                if grp == 'mapping':
                    self._reveal_around_locked()

            if done_cb is not None:
                cb, ok, msg = done_cb
                cb(ok, msg)

    def _reveal_around_locked(self) -> None:
        cx = int((self._x - self._origin_x) / self._res)
        cy = int((self._y - self._origin_y) / self._res)
        rad = int(3.5 / self._res)
        r0, r1 = max(0, cy - rad), min(self._height, cy + rad)
        c0, c1 = max(0, cx - rad), min(self._width, cx + rad)
        if r0 >= r1 or c0 >= c1:
            return
        yy, xx = np.ogrid[r0:r1, c0:c1]
        mask = (xx - cx) ** 2 + (yy - cy) ** 2 <= rad ** 2
        patch = self._observed[r0:r1, c0:c1]
        gt_patch = self._world_gt[r0:r1, c0:c1]
        before_unknown = int((patch == -1).sum())
        patch[mask] = gt_patch[mask]
        if int((patch == -1).sum()) != before_unknown or self._grid_seq == 0:
            self._grid_seq += 1

    def publish_direct_cmd_vel(self, vx: float, wz: float) -> None:
        with self._lock:
            self._vx = float(vx)
            self._wz = float(wz)

    def publish_gated_cmd_vel(self, vx: float, wz: float) -> None:
        with self._lock:
            if self.is_nav_ready():
                self._vx = float(vx)
                self._wz = float(wz)
            else:
                self._vx = 0.0
                self._wz = 0.0

    def publish_raw_u(self, u_vy: float, u_wz: float) -> None:
        with self._lock:
            self._vx = max(-1.0, min(1.0, float(u_vy)))
            self._wz = max(-1.0, min(1.0, float(u_wz)))

    def set_estop(self, enabled: bool) -> None:
        with self._lock:
            self._estop = bool(enabled)
            if self._estop:
                self._vx = 0.0
                self._wz = 0.0
                self._goal = None

    def get_pose(self) -> tuple[float, float, float] | None:
        with self._lock:
            if self._sup.active_group() is None:
                return (round(self._x, 4), round(self._y, 4), round(self._yaw, 4))
            return (round(self._x, 4), round(self._y, 4), round(self._yaw, 4))

    def is_nav_ready(self) -> bool:
        with self._lock:
            if self._sup.active_group() != 'navigation':
                return False
            return self._sup.active_elapsed() >= self._reloc_delay

    def get_live_grid(self) -> tuple[int, dict[str, Any]] | None:
        with self._lock:
            if self._grid_seq == 0:
                self._reveal_around_locked()
            return self._grid_seq, {
                'width': self._width,
                'height': self._height,
                'resolution': self._res,
                'origin': {'x': self._origin_x, 'y': self._origin_y, 'yaw': 0.0},
                'data_b64': encode_grid_zlib_b64(self._observed),
            }

    def call_save_map(self, staging_dir: Path) -> tuple[bool, str]:
        with self._lock:
            occ_rows, occ_cols = np.where(self._observed == 100)
            pts: list[tuple[float, float, float]] = []
            for r, c in zip(occ_rows.tolist(), occ_cols.tolist()):
                wx = self._origin_x + (c + 0.5) * self._res
                wy = self._origin_y + (r + 0.5) * self._res
                pts.append((wx, wy, 0.6))
            if not pts:
                pts = [(0.0, 0.0, 0.6), (1.0, 1.0, 0.6)]

        staging_dir.mkdir(parents=True, exist_ok=True)
        (staging_dir / 'keyframes.txt').write_text('0 0 0 0 0 0 0 1\n', encoding='utf-8')
        (staging_dir / 'clouds.bin').write_bytes(b'\x00\x01\x02\x03')
        raw = b''.join(struct.pack('<fff', *p) for p in pts)
        header = (
            'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
            f'WIDTH {len(pts)}\nHEIGHT 1\nPOINTS {len(pts)}\nDATA binary\n'
        ).encode('ascii')
        (staging_dir / 'map.pcd').write_bytes(header + raw)
        return True, f'saved {len(pts)} points'

    def send_goal(
        self,
        x: float,
        y: float,
        yaw: float,
        on_done: Callable[[bool, str], None],
    ) -> None:
        with self._lock:
            self._goal_seq += 1
            self._vx = 0.0
            self._wz = 0.0
            self._goal = (self._goal_seq, float(x), float(y), float(yaw), on_done)

    def cancel_goal(self) -> None:
        with self._lock:
            self._goal_seq += 1
            self._goal = None

    def arm_initial_pose(self, x: float, y: float, yaw: float, z: float = 0.0) -> None:
        with self._lock:
            self._pending_initial_pose = (float(x), float(y), float(yaw))

    def clear_initial_pose(self) -> None:
        with self._lock:
            self._pending_initial_pose = None

    def publish_initial_pose(self, x: float, y: float, yaw: float, z: float = 0.0) -> bool:
        with self._lock:
            self._x = float(x)
            self._y = float(y)
            self._yaw = float(yaw)
            self._pending_initial_pose = None
            return True

    def poll_initial_pose_seed(self) -> bool:
        with self._lock:
            if self._pending_initial_pose is None:
                return False
            self._x, self._y, self._yaw = self._pending_initial_pose
            self._pending_initial_pose = None
            return True

    def get_person_state(self) -> tuple[float, dict[str, Any]] | None:
        return None

    def publish_led_text(self, _text: str) -> None:
        return None

    def publish_led_eyes(self) -> None:
        return None

    def get_plan_paths(self) -> tuple[int, list[list[float]], list[list[float]]]:
        with self._lock:
            if self._goal is None:
                return self._goal_seq, [], []
            _, gx, gy, _, _ = self._goal
            pts = [
                [round(self._x, 3), round(self._y, 3)],
                [round(0.5 * (self._x + gx), 3), round(0.5 * (self._y + gy), 3)],
                [round(gx, 3), round(gy, 3)],
            ]
            return self._goal_seq, pts, pts

    def clear_plan_paths(self) -> None:
        return None

    def publish_track_mode(self, enabled: bool) -> None:
        with self._lock:
            self._track_mode = bool(enabled)

    def publish_tracks_reload(self) -> None:
        return None

    def get_diagnostics(self, active_group: str | None = None, estopped: bool = False) -> list[dict[str, Any]]:
        nav_active = active_group == 'navigation'
        nav_ready = self.is_nav_ready()
        return [
            {
                'id': 'lidar',
                'name': 'MID-70 雷达',
                'status': 'ok',
                'hz': 10.0,
                'detail': '10.0 Hz · 模拟激光在线',
            },
            {
                'id': 'chassis_imu',
                'name': '底盘串口 / IMU',
                'status': 'warn' if estopped else 'ok',
                'hz': 200.0,
                'detail': '急停锁死' if estopped else '200 Hz · 模拟底盘在线',
            },
            {
                'id': 'localization',
                'name': '3D 定位 (LIO)',
                'status': ('ok' if nav_ready else 'warn') if nav_active else ('ok' if active_group == 'mapping' else 'idle'),
                'hz': None,
                'detail': ('已锁定 (MOCK)' if nav_ready else '重定位中...') if nav_active else ('实时建图中' if active_group == 'mapping' else '待机'),
            },
            {
                'id': 'safety_gate',
                'name': '定位安全闸门',
                'status': ('ok' if nav_ready else 'warn') if nav_active else 'idle',
                'hz': None,
                'detail': ('已放行' if nav_ready else '拦截保护中') if nav_active else '待机',
            },
            {
                'id': 'planner_mpc',
                'name': '规控 (MINCO+MPC)',
                'status': 'ok' if nav_active else 'idle',
                'hz': None,
                'detail': '在线 (6盘偏心包络)' if nav_active else '待机',
            },
            {
                'id': 'camera_person',
                'name': '相机 / 行人识别',
                'status': 'ok' if nav_active else 'idle',
                'hz': None,
                'detail': '模拟在线' if nav_active else '待机',
            },
            {
                'id': 'led_display',
                'name': 'LED 表情屏',
                'status': 'ok',
                'hz': None,
                'detail': '模拟在线',
            },
            {
                'id': 'system',
                'name': '板端系统负载',
                'status': 'ok',
                'hz': None,
                'detail': '负载 0.50 · 内存 30%',
            },
        ]
