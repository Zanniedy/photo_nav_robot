"""巡逻遇人打招呼控制器（人脸识别 → 暂停巡逻靠近 → LED 文字 + 语音打招呼 → 恢复眼睛与巡逻）。

完全复用既有 person_tracker (/person/state)、led_display (/led/text, /led/eyes)
与 web/voice/greet_<lang>.wav，导航底层的靠近直接走自研 C++17 planner_mpc_node (/goal_pose)。
"""

from __future__ import annotations

from dataclasses import dataclass
import json
import math
import os
import shutil
import subprocess
import threading
import time
from typing import Any, Callable
import uuid


DEFAULT_VOICE_DIRS = (
    os.path.expanduser('~/max_robot/ros_ws/src/application/web/voice'),
    os.path.expanduser('~/max_robot/ros_ws/src/web/voice'),
)


@dataclass
class GreetConfig:
    enabled: bool = True
    text: str = 'hello i am max'
    led_color: tuple[int, int, int] = (0, 220, 255)
    detect_distance: float = 4.5      # 看到人脸在此距离内触发靠近/打招呼 (m)
    greet_distance: float = 2.0       # 离人进入此距离即停下打招呼 (m)
    approach_distance: float = 1.5    # 发送给 planner_mpc_node 的人前目标距离 (m)
    face_within_s: float = 1.5        # 最近多久看到过正脸才算有效人脸 (s)
    state_stale_s: float = 2.0        # /person/state 超时阈值 (s)
    approach_timeout_s: float = 25.0  # 靠近最长等待时长 (s)
    lost_timeout_s: float = 4.0       # 靠近途中目标丢失多久放弃 (s)
    replan_dist_m: float = 0.65       # 人移动超过此距离才刷新目标 (m)
    replan_interval_s: float = 2.0
    hold_s: float = 8.0               # 仅当 wait_for_external=False 时的固定停留时长 (s)
    wait_for_external: bool = True    # 打完招呼后是否进入 waiting_external 等待外部 AI/语音拍照系统
    external_timeout_s: float = 30.0  # 等待外部系统完成的默认超时兜底 (s)，可通过 5001 续期
    cooldown_s: float = 4.0           # 结束后防连发冷却 (s)
    voice_enabled: bool = True
    voice_lang: str = 'zh'            # zh / en（对应 greet_zh.wav / greet_en.wav）
    voice_key: str = 'greet'
    voice_sink: str = 'alsa_output.usb-_HECATE_G1200-00.analog-stereo'
    alsa_device: str = 'plughw:CARD=G1200'
    voice_volume: int = 100
    voice_dir: str = ''


class VoicePlayer:
    """轻量离线 WAV 播放器：优先 PulseAudio (paplay + pactl 100%)，不可用时自动回退 ALSA aplay。"""

    def __init__(
        self,
        cfg: GreetConfig,
        log: Callable[[str], None] = lambda _s: None,
        popen: Any = subprocess.Popen,
    ):
        self.cfg = cfg
        self._log = log
        self._popen = popen
        self._lock = threading.Lock()
        self._proc: Any = None

    def resolve_wav(self, key: str) -> str | None:
        dirs = [os.path.expanduser(self.cfg.voice_dir)] if self.cfg.voice_dir else list(DEFAULT_VOICE_DIRS)
        candidates: list[str] = []
        for d in dirs:
            if not d:
                continue
            candidates.append(os.path.join(d, f'{key}_{self.cfg.voice_lang}.wav'))
            other = 'en' if self.cfg.voice_lang == 'zh' else 'zh'
            candidates.append(os.path.join(d, f'{key}_{other}.wav'))
            candidates.append(os.path.join(d, f'{key}.wav'))
        for p in candidates:
            if os.path.isfile(p):
                return p
        return None

    def play(self, key: str) -> bool:
        if not self.cfg.voice_enabled or not key:
            return False
        wav = self.resolve_wav(key)
        if wav is None:
            self._log(f'[语音打招呼] 未找到音频文件 key={key}')
            return False

        env = dict(os.environ)
        env.setdefault('XDG_RUNTIME_DIR', f'/run/user/{os.getuid()}')
        has_pulse = os.path.exists(os.path.join(env['XDG_RUNTIME_DIR'], 'pulse', 'native'))

        cmd: list[str] | None = None
        if has_pulse and shutil.which('paplay'):
            if shutil.which('pactl') and self.cfg.voice_volume >= 0:
                try:
                    subprocess.run(
                        [
                            'pactl',
                            'set-sink-volume',
                            self.cfg.voice_sink or '@DEFAULT_SINK@',
                            f'{min(100, self.cfg.voice_volume)}%',
                        ],
                        env=env,
                        capture_output=True,
                        timeout=1.5,
                    )
                except (OSError, subprocess.TimeoutExpired):
                    pass
            cmd = ['paplay']
            if self.cfg.voice_sink:
                cmd += ['-d', self.cfg.voice_sink]
            cmd.append(wav)
        elif shutil.which('aplay'):
            cmd = ['aplay', '-q']
            if self.cfg.alsa_device:
                cmd += ['-D', self.cfg.alsa_device]
            cmd.append(wav)
        else:
            self._log('[语音打招呼] 未找到 paplay / aplay，跳过语音播报')
            return False

        with self._lock:
            self._stop_locked()
            try:
                self._proc = self._popen(
                    cmd,
                    env=env,
                    stdin=subprocess.DEVNULL,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.PIPE,
                )
            except OSError as exc:
                self._log(f'[语音打招呼] 启动播放失败: {exc}')
                return False
        threading.Thread(target=self._watch, args=(self._proc, wav, env), daemon=True).start()
        return True

    def stop(self) -> None:
        with self._lock:
            self._stop_locked()

    def _stop_locked(self) -> None:
        if self._proc is not None and self._proc.poll() is None:
            try:
                self._proc.terminate()
            except OSError:
                pass
        self._proc = None

    def _watch(self, proc: Any, wav: str, env: dict[str, str]) -> None:
        try:
            _, err = proc.communicate()
        except Exception:  # noqa: BLE001
            return
        if proc.returncode not in (0, -15):
            err_text = (err or b'').decode(errors='replace').strip()[-160:]
            self._log(f'[语音打招呼] paplay 失败(rc={proc.returncode}): {err_text}，尝试 aplay 回退')
            if shutil.which('aplay'):
                cmd = ['aplay', '-q']
                if self.cfg.alsa_device:
                    cmd += ['-D', self.cfg.alsa_device]
                cmd.append(wav)
                try:
                    subprocess.run(cmd, env=env, stdin=subprocess.DEVNULL, capture_output=True, timeout=12.0)
                except (OSError, subprocess.TimeoutExpired):
                    pass


def compute_approach_goal(
    person_xy: tuple[float, float],
    robot_xy: tuple[float, float],
    distance: float,
) -> tuple[float, float, float]:
    """计算停在人前方 distance 米、车头正对人的 (x, y, yaw)。"""
    px, py = person_xy
    rx, ry = robot_xy
    dx = rx - px
    dy = ry - py
    d = math.hypot(dx, dy)
    if d <= max(0.05, distance):
        yaw = math.atan2(py - ry, px - rx)
        return (rx, ry, yaw)
    gx = px + (dx / d) * distance
    gy = py + (dy / d) * distance
    yaw = math.atan2(py - gy, px - gx)
    return (gx, gy, yaw)


class PatrolGreeter:
    """挂接在 mobile_gateway Dispatcher 上的巡逻遇人打招呼状态机。"""

    def __init__(
        self,
        adapter: Any,
        runner: Any,
        cfg: GreetConfig | None = None,
        on_event: Callable[[str, dict[str, Any]], None] = lambda _e, _p: None,
        clock: Callable[[], float] = time.monotonic,
        voice: VoicePlayer | None = None,
        log: Callable[[str], None] = lambda _s: None,
    ):
        self.adapter = adapter
        self.runner = runner
        self.cfg = cfg or GreetConfig()
        self._on_event = on_event
        self._clock = clock
        self._log = log
        self.voice = voice or VoicePlayer(self.cfg, log=log)

        self.state = 'idle'  # idle | approaching | facing | greeting | waiting_external
        self.session_id: str | None = None
        self.target_id: int | None = None
        self.target_distance: float | None = None
        self._state_t0 = 0.0
        self._deadline_t = 0.0
        self._last_seen_t = 0.0
        self._last_goal_t = 0.0
        self._last_goal_person: tuple[float, float] | None = None
        self._approach_seq = 0
        self._approach_done: tuple[bool, str] | None = None
        self._face_target_xy: tuple[float, float] | None = None
        self._face_enter_msg: str = ''
        self._paused_patrol = False
        self._cool_until = 0.0
        self._greeted: dict[int, float] = {}

    def is_active(self) -> bool:
        return self.state != 'idle'

    def snapshot(self) -> dict[str, Any]:
        now = self._clock()
        rem = max(0.0, self._deadline_t - now) if self.state in ('greeting', 'waiting_external') else 0.0
        return {
            'enabled': self.cfg.enabled,
            'state': self.state,
            'session_id': self.session_id,
            'target_id': self.target_id,
            'distance': None if self.target_distance is None else round(self.target_distance, 2),
            'remaining_timeout_s': round(rem, 1),
            'wait_for_external': self.cfg.wait_for_external,
        }

    def heartbeat_external(self, session_id: str | None = None, extend_s: float | None = None) -> dict[str, Any]:
        """外部 AI/语音拍照系统续期心跳（5001），防止等待超时提前恢复巡逻。"""
        if self.state not in ('greeting', 'waiting_external') or not self.session_id:
            return {'accepted': False, 'reason': 'no active interaction session', 'state': self.state}
        if session_id and session_id != self.session_id:
            return {'accepted': False, 'reason': 'session_id mismatch', 'active_session_id': self.session_id}
        now = self._clock()
        ext = float(extend_s) if extend_s is not None else self.cfg.external_timeout_s
        ext = max(5.0, min(300.0, ext))
        self._deadline_t = max(self._deadline_t, now + ext)
        return {
            'accepted': True,
            'session_id': self.session_id,
            'state': self.state,
            'remaining_timeout_s': round(max(0.0, self._deadline_t - now), 1),
        }

    def complete_external(
        self,
        session_id: str | None = None,
        status: str = 'ok',
        message: str = '',
    ) -> dict[str, Any]:
        """外部 AI/语音拍照系统通知交互/拍照完成（5002），立即切回蓝眼睛并恢复巡逻。"""
        if self.state not in ('greeting', 'waiting_external') or not self.session_id:
            return {'accepted': False, 'reason': 'no active interaction session', 'state': self.state}
        if session_id and session_id != self.session_id:
            return {'accepted': False, 'reason': 'session_id mismatch', 'active_session_id': self.session_id}
        done_sid = self.session_id
        note = f'外部系统完成({status}{(": " + message) if message else ""})'
        self._finish(self._clock(), note, resume_patrol=True, external_status=status)
        return {'accepted': True, 'session_id': done_sid, 'state': self.state}

    def cancel(self, reason: str = 'canceled', *, resume_patrol: bool = False) -> None:
        if self.state == 'idle':
            return
        self._finish(self._clock(), reason, resume_patrol=resume_patrol, canceled=True)

    def tick(self, *, patrol_active: bool, nav_ready: bool) -> None:
        now = self._clock()
        if not self.cfg.enabled:
            if self.state != 'idle':
                self._finish(now, 'disabled', resume_patrol=False, canceled=True)
            return

        if not nav_ready:
            if self.state != 'idle':
                self._finish(now, 'localization_lost', resume_patrol=False, canceled=True)
            return

        if self.state == 'idle':
            if not patrol_active or now < self._cool_until:
                return
            self._tick_idle(now)
        elif self.state == 'approaching':
            self._tick_approaching(now)
        elif self.state == 'facing':
            self._tick_facing(now)
        elif self.state in ('greeting', 'waiting_external'):
            self._tick_greeting(now)

    def _fresh_tracks(self, now: float) -> tuple[tuple[float, float], list[dict[str, Any]]] | None:
        raw = self.adapter.get_person_state()
        if raw is None:
            return None
        ts, payload = raw
        if (now - ts) > self.cfg.state_stale_s:
            return None
        pose = self.adapter.get_pose()
        if pose is None:
            return None
        tracks = payload.get('tracks')
        if not isinstance(tracks, list):
            return None
        return (pose[0], pose[1]), tracks

    def _tick_idle(self, now: float) -> None:
        obs = self._fresh_tracks(now)
        if obs is None:
            return
        robot_xy, tracks = obs

        # 清理 60s 之前已离开的旧 id，避免长期巡逻字典膨胀
        self._greeted = {tid: t for tid, t in self._greeted.items() if (now - t) < 120.0}

        candidates: list[tuple[float, int, tuple[float, float]]] = []
        for tr in tracks:
            try:
                tid = int(tr['id'])
                face_age = tr.get('face_age')
                if face_age is None or float(face_age) > self.cfg.face_within_s:
                    continue
                if tid in self._greeted:
                    continue
                px, py = float(tr['x']), float(tr['y'])
                dist = math.hypot(px - robot_xy[0], py - robot_xy[1])
                if dist <= self.cfg.detect_distance:
                    candidates.append((dist, tid, (px, py)))
            except (KeyError, TypeError, ValueError):
                continue

        if not candidates:
            return
        candidates.sort(key=lambda item: item[0])
        dist, tid, person_xy = candidates[0]

        # 暂停巡逻，保留当前巡逻点索引
        try:
            self.runner.pause()
            self._paused_patrol = True
        except Exception as exc:  # noqa: BLE001
            self._log(f'[遇人打招呼] 暂停巡逻失败，跳过本次: {exc}')
            return

        self.target_id = tid
        self.target_distance = dist
        self._last_seen_t = now
        self._approach_done = None

        if dist <= self.cfg.greet_distance:
            self._enter_facing_or_greeting(
                now, dist, person_xy, f'巡逻近距离发现人脸 #{tid} ({dist:.1f}m)，直接打招呼'
            )
            return

        self._send_approach_goal(now, person_xy, robot_xy)
        self.state = 'approaching'
        self._state_t0 = now
        msg = f'巡逻发现人脸 #{tid} ({dist:.1f}m)，暂停巡逻靠近打招呼'
        self._log(f'[遇人打招呼] {msg}')
        self._on_event('greeting_changed', {'state': 'approaching', 'target_id': tid, 'distance': round(dist, 2), 'message': msg})

    def _send_approach_goal(
        self,
        now: float,
        person_xy: tuple[float, float],
        robot_xy: tuple[float, float],
    ) -> None:
        gx, gy, gyaw = compute_approach_goal(person_xy, robot_xy, self.cfg.approach_distance)
        self._last_goal_t = now
        self._last_goal_person = person_xy
        self._approach_seq += 1
        seq = self._approach_seq
        self._approach_done = None
        self.adapter.send_goal(gx, gy, gyaw, lambda ok, reason, s=seq: self._on_approach_goal_done(s, ok, reason))

    def _on_approach_goal_done(self, seq: int, ok: bool, reason: str) -> None:
        if self.state == 'approaching' and seq == self._approach_seq:
            self._approach_done = (ok, reason)

    @staticmethod
    def _wrap_angle(a: float) -> float:
        return math.atan2(math.sin(a), math.cos(a))

    def _enter_facing_or_greeting(
        self,
        now: float,
        dist: float,
        person_xy: tuple[float, float] | None,
        msg: str,
    ) -> None:
        """抵达人面前后先检查车头朝向：若偏离人方位 > 15° 先原地温和对准再亮屏打招呼。"""
        pose = self.adapter.get_pose()
        if pose is not None and person_xy is not None:
            rx, ry, ryaw = float(pose[0]), float(pose[1]), float(pose[2])
            target_yaw = math.atan2(person_xy[1] - ry, person_xy[0] - rx)
            yaw_err = self._wrap_angle(target_yaw - ryaw)
            if abs(yaw_err) > 0.26:  # > ~15 deg
                self.adapter.cancel_goal()
                self.state = 'facing'
                self._state_t0 = now
                self.target_distance = dist
                self._face_target_xy = person_xy
                self._face_enter_msg = msg
                wz = max(-0.30, min(0.30, 0.90 * yaw_err))
                if abs(wz) < 0.16:
                    wz = math.copysign(0.16, yaw_err)
                self.adapter.publish_gated_cmd_vel(0.0, wz)
                self._log(
                    f'[遇人打招呼] 已抵达目标 #{self.target_id} 面前 ({dist:.1f}m)，'
                    f'朝向偏差 {math.degrees(yaw_err):+.1f}°，原地对准后再打招呼'
                )
                return
        self._enter_greeting(now, dist, msg)

    def _tick_facing(self, now: float) -> None:
        obs = self._fresh_tracks(now)
        if obs is not None:
            robot_xy, tracks = obs
            cur = next((t for t in tracks if int(t.get('id', -1)) == self.target_id), None)
            if cur is not None:
                px, py = float(cur['x']), float(cur['y'])
                self._face_target_xy = (px, py)
                self.target_distance = math.hypot(px - robot_xy[0], py - robot_xy[1])
                self._last_seen_t = now

        pose = self.adapter.get_pose()
        target_xy = self._face_target_xy
        d = self.target_distance if self.target_distance is not None else self.cfg.approach_distance
        if pose is None or target_xy is None or (now - self._state_t0) >= 3.5:
            self._enter_greeting(now, d, self._face_enter_msg or f'已面向目标 #{self.target_id}，开始打招呼')
            return

        rx, ry, ryaw = float(pose[0]), float(pose[1]), float(pose[2])
        target_yaw = math.atan2(target_xy[1] - ry, target_xy[0] - rx)
        yaw_err = self._wrap_angle(target_yaw - ryaw)
        if abs(yaw_err) <= 0.16:  # <= ~9 deg
            self._enter_greeting(now, d, self._face_enter_msg or f'已面向目标 #{self.target_id}，开始打招呼')
            return

        wz = max(-0.30, min(0.30, 0.90 * yaw_err))
        if abs(wz) < 0.16:
            wz = math.copysign(0.16, yaw_err)
        self.adapter.publish_gated_cmd_vel(0.0, wz)

    def _tick_approaching(self, now: float) -> None:
        obs = self._fresh_tracks(now)
        if obs is not None:
            robot_xy, tracks = obs
            cur = next((t for t in tracks if int(t.get('id', -1)) == self.target_id), None)
            if cur is not None:
                px, py = float(cur['x']), float(cur['y'])
                dist = math.hypot(px - robot_xy[0], py - robot_xy[1])
                self.target_distance = dist
                self._last_seen_t = now
                if dist <= self.cfg.greet_distance:
                    self._enter_facing_or_greeting(
                        now, dist, (px, py), f'已靠近目标 #{self.target_id} ({dist:.1f}m)，开始打招呼'
                    )
                    return
                if (
                    self._last_goal_person is not None
                    and (now - self._last_goal_t) >= self.cfg.replan_interval_s
                    and math.hypot(px - self._last_goal_person[0], py - self._last_goal_person[1])
                    >= self.cfg.replan_dist_m
                ):
                    self._send_approach_goal(now, (px, py), robot_xy)

        if self._approach_done is not None:
            ok, reason = self._approach_done
            self._approach_done = None
            if ok:
                d = self.target_distance if self.target_distance is not None else self.cfg.approach_distance
                self._enter_facing_or_greeting(
                    now, d, self._last_goal_person, f'已抵达目标 #{self.target_id} 面前，开始打招呼'
                )
            else:
                self._finish(now, f'靠近失败({reason})', resume_patrol=True)
            return

        if (now - self._last_seen_t) > self.cfg.lost_timeout_s:
            self._finish(now, '靠近途中目标丢失', resume_patrol=True)
        elif (now - self._state_t0) > self.cfg.approach_timeout_s:
            self._finish(now, '靠近超时', resume_patrol=True)

    def _enter_greeting(self, now: float, dist: float, msg: str) -> None:
        self.adapter.cancel_goal()
        self.adapter.publish_gated_cmd_vel(0.0, 0.0)
        self.session_id = f'int_{uuid.uuid4().hex[:8]}'
        self.state = 'waiting_external' if self.cfg.wait_for_external else 'greeting'
        self._state_t0 = now
        wait_dur = self.cfg.external_timeout_s if self.cfg.wait_for_external else self.cfg.hold_s
        self._deadline_t = now + max(1.0, wait_dur)
        self.target_distance = dist
        if self.target_id is not None:
            self._greeted[self.target_id] = now

        # 触发 LED 打招呼文字 + 语音播报
        payload = json.dumps({'text': self.cfg.text, 'color': list(self.cfg.led_color)}, ensure_ascii=False)
        self.adapter.publish_led_text(payload)
        self.voice.play(self.cfg.voice_key)
        self._log(
            f'[遇人打招呼] {msg} | session={self.session_id} | LED="{self.cfg.text}" | '
            f'语音={self.cfg.voice_key} | 等待外部系统={self.cfg.wait_for_external}({wait_dur:.0f}s)'
        )
        self._on_event(
            'greeting_changed',
            {
                'state': self.state,
                'session_id': self.session_id,
                'target_id': self.target_id,
                'distance': round(dist, 2),
                'text': self.cfg.text,
                'message': msg,
            },
        )
        if self.cfg.wait_for_external:
            self._on_event(
                'interaction_ready',
                {
                    'session_id': self.session_id,
                    'target_id': self.target_id,
                    'distance': round(dist, 2),
                    'timeout_s': round(wait_dur, 1),
                },
            )

    def _tick_greeting(self, now: float) -> None:
        if now >= self._deadline_t:
            reason = '等待外部系统超时自动恢复' if self.state == 'waiting_external' else '打招呼完成'
            self._finish(now, reason, resume_patrol=True, external_status='timeout')

    def _finish(
        self,
        now: float,
        reason: str,
        *,
        resume_patrol: bool,
        canceled: bool = False,
        external_status: str = 'ok',
    ) -> None:
        was_greeting = self.state in ('greeting', 'waiting_external')
        was_waiting_ext = self.state == 'waiting_external'
        was_approaching = self.state == 'approaching'
        was_facing = self.state == 'facing'
        old_sid = self.session_id
        self.state = 'idle'
        self.session_id = None
        self.target_id = None
        self.target_distance = None
        self._deadline_t = 0.0
        self._approach_seq += 1
        self._approach_done = None
        self._face_target_xy = None
        self._face_enter_msg = ''
        self._cool_until = now + self.cfg.cooldown_s

        if was_approaching:
            self.adapter.cancel_goal()
        if was_facing:
            self.adapter.publish_gated_cmd_vel(0.0, 0.0)
        if was_greeting:
            self.voice.stop()
            self.adapter.publish_led_eyes()

        should_resume = self._paused_patrol and resume_patrol
        self._paused_patrol = False
        if should_resume:
            try:
                self.runner.resume()
            except Exception as exc:  # noqa: BLE001
                self._log(f'[遇人打招呼] 恢复巡逻失败: {exc}')

        self._log(f'[遇人打招呼] 结束({reason})，恢复待机眼睛{"并继续巡逻" if should_resume else ""}')
        self._on_event(
            'greeting_changed',
            {'state': 'idle', 'session_id': old_sid, 'reason': reason, 'resumed': should_resume},
        )
        if was_waiting_ext and old_sid:
            if canceled:
                self._on_event('interaction_canceled', {'session_id': old_sid, 'reason': reason})
            else:
                self._on_event(
                    'interaction_finished',
                    {'session_id': old_sid, 'status': external_status, 'reason': reason, 'resumed': should_resume},
                )
