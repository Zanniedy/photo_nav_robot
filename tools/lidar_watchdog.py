#!/usr/bin/env python3
"""MID-70 雷达与输入链路自动保护守护脚本（零额外 ROS 节点开销）。

三级自愈策略（不盲目重启整机，优先零中断恢复）：
  1. 一级（秒级无感自愈）：
     当 /api/v1/diagnostics 报告 MID-70 断流 >= reset_delay_s (默认 4s)，
     且雷达 IP (192.168.10.20) 可 ping 通、livox_ros2_driver_node 存活时，
     调用 /input/reset_time 解除 robot_input 时钟跳变锁死（不断开手机连接）。
  2. 二级（单独重拉雷达驱动）：
     若一级未恢复且断流满 respawn_delay_s (默认 10s)，且雷达 IP 可达，
     精准结束僵死的 livox_ros2_driver_node（由 launch respawn=True 自动 2s 内重拉，
     若无 launch 托管则按 mid70.runtime.json 直接补拉），随后自动重置 /input/reset_time。
  3. 三级（兜底整组重启）：
     若连续 2 次单拉仍无点云且雷达 IP 持续可达，重启 max-robot-gateway.service，
     严格受冷却时间约束防重启风暴。

用法：
  python3 ~/max_robot/lidar_watchdog.py              # 常驻守护（已集成进 start_gateway_service.sh）
  python3 ~/max_robot/lidar_watchdog.py --once       # 单次检查并打印状态
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
import os
import signal
import subprocess
import sys
import time
import urllib.error
import urllib.request


def _log(msg: str) -> None:
    ts = datetime.now().strftime('%H:%M:%S')
    print(f'[{ts}] [雷达守护] {msg}', flush=True)


def fetch_lidar_health(url: str, timeout_s: float = 2.0) -> tuple[str | None, float, str]:
    """查询网关本地自检接口，返回 (status, hz, detail)；网关不可达返回 (None, 0.0, err)。"""
    try:
        with urllib.request.urlopen(url, timeout=timeout_s) as resp:
            payload = json.loads(resp.read().decode('utf-8'))
    except (OSError, ValueError, urllib.error.URLError) as exc:
        return None, 0.0, str(exc)

    for mod in payload.get('modules') or []:
        if mod.get('id') == 'lidar':
            status = str(mod.get('status') or 'error')
            hz = float(mod.get('hz') or 0.0)
            detail = str(mod.get('detail') or '')
            return status, hz, detail
    return None, 0.0, 'diagnostics missing lidar module'


def ping_host(ip: str, timeout_s: int = 1) -> bool:
    try:
        res = subprocess.run(
            ['ping', '-c', '1', '-W', str(max(1, int(timeout_s))), ip],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=timeout_s + 2,
            check=False,
        )
        return res.returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def pgrep_pids(pattern: str) -> list[int]:
    try:
        res = subprocess.run(
            ['pgrep', '-f', pattern],
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=3,
            check=False,
        )
        if res.returncode != 0:
            return []
        me = os.getpid()
        return [int(line) for line in res.stdout.splitlines() if line.strip().isdigit() and int(line) != me]
    except (OSError, subprocess.SubprocessError):
        return []


def run_ros_command(cmd: str, env_script: str, timeout_s: float = 8.0) -> tuple[bool, str]:
    full = f'source "{env_script}" && {cmd}'
    try:
        res = subprocess.run(
            ['bash', '-lc', full],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=timeout_s,
            check=False,
        )
        return res.returncode == 0, (res.stdout or '').strip()
    except (OSError, subprocess.SubprocessError) as exc:
        return False, str(exc)


def call_input_reset_time(env_script: str) -> bool:
    ok, out = run_ros_command(
        'ros2 service call /input/reset_time std_srvs/srv/Trigger "{}"',
        env_script,
        timeout_s=8.0,
    )
    _log(f'触发 /input/reset_time -> {"成功" if ok else "失败"} ({out[:120]})')
    return ok


def kill_processes(pids: list[int], label: str) -> None:
    if not pids:
        return
    _log(f'结束僵死进程 {label}: pids={pids}')
    for pid in pids:
        try:
            os.kill(pid, signal.SIGTERM)
        except OSError:
            pass
    deadline = time.monotonic() + 2.5
    while time.monotonic() < deadline:
        alive = []
        for pid in pids:
            try:
                os.kill(pid, 0)
                alive.append(pid)
            except OSError:
                pass
        if not alive:
            return
        time.sleep(0.2)
    for pid in pids:
        try:
            os.kill(pid, signal.SIGKILL)
        except OSError:
            pass


def spawn_standalone_livox_if_missing(env_script: str, driver_config: str) -> bool:
    """若 3.5s 后 launch 未自动 respawn，则独立按 mid70.runtime.json 补拉 livox_ros2_driver_node。"""
    time.sleep(3.5)
    if pgrep_pids('[l]ivox_ros2_driver_node'):
        _log('检测到 launch 已自动 respawn 拉起 livox_ros2_driver_node')
        return True
    cfg_path = os.path.expanduser(driver_config)
    if not os.path.isfile(cfg_path):
        _log(f'未找到雷达配置 {cfg_path}，无法独立补拉驱动')
        return False
    try:
        data = json.loads(open(cfg_path, encoding='utf-8').read())
        enabled = [d for d in data.get('lidar_config', []) if d.get('enable_connect')]
        bd_code = enabled[0]['broadcast_code']
    except Exception as exc:  # noqa: BLE001
        _log(f'解析 {cfg_path} 失败: {exc}')
        return False

    cmd = (
        f'source "{env_script}" && exec ros2 run livox_ros2_driver livox_ros2_driver_node '
        f'--ros-args -p xfer_format:=1 -p multi_topic:=0 -p data_src:=0 '
        f'-p publish_freq:=10.0 -p output_data_type:=0 -p frame_id:=mid70_link '
        f'-p user_config_path:="{cfg_path}" -p cmdline_input_bd_code:="{bd_code}" '
        f'-r /livox/lidar:=/sensors/raw/lidar'
    )
    subprocess.Popen(
        ['bash', '-lc', cmd],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
    )
    _log(f'已独立补拉 livox_ros2_driver_node (bd_code={bd_code})')
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description='MID-70 雷达掉线自动保护守护脚本')
    parser.add_argument('--diag-url', default='http://127.0.0.1:8765/api/v1/diagnostics')
    parser.add_argument('--lidar-ip', default='192.168.10.20')
    parser.add_argument('--env-script', default=os.path.expanduser('~/max_robot/env_mid70.sh'))
    parser.add_argument('--driver-config', default=os.path.expanduser('~/max_robot/config/mid70.runtime.json'))
    parser.add_argument('--interval', type=float, default=2.0)
    parser.add_argument('--startup-grace', type=float, default=15.0)
    parser.add_argument('--reset-delay', type=float, default=4.0)
    parser.add_argument('--respawn-delay', type=float, default=10.0)
    parser.add_argument('--cooldown', type=float, default=15.0)
    parser.add_argument('--allow-service-restart', action='store_true')
    parser.add_argument('--once', action='store_true')
    args = parser.parse_args()

    stopping = False

    def _handle_sig(_signum, _frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, _handle_sig)
    signal.signal(signal.SIGINT, _handle_sig)

    if args.once:
        st, hz, detail = fetch_lidar_health(args.diag_url)
        reachable = ping_host(args.lidar_ip)
        drv = pgrep_pids('[l]ivox_ros2_driver_node')
        inp = pgrep_pids('[i]nput_node')
        print(json.dumps({
            'lidar_status': st,
            'lidar_hz': hz,
            'detail': detail,
            'ping_ok': reachable,
            'driver_pids': drv,
            'input_pids': inp,
        }, ensure_ascii=False, indent=2))
        return 0 if st == 'ok' else 1

    _log(
        f'已启动 (目标雷达={args.lidar_ip}, 一级自愈={args.reset_delay:.0f}s, '
        f'二级重拉={args.respawn_delay:.0f}s, 冷却={args.cooldown:.0f}s)'
    )
    start_mono = time.monotonic()
    down_since: float | None = None
    reset_tried_in_outage = False
    driver_restarts_in_outage = 0
    last_action_mono = -1e9
    last_unreachable_log_mono = -1e9

    while not stopping:
        now = time.monotonic()
        if now - start_mono < args.startup_grace:
            time.sleep(min(1.0, args.interval))
            continue

        status, hz, detail = fetch_lidar_health(args.diag_url)
        if status is None:
            # 网关尚未就绪或正在重启，重置断流计时避免误杀
            down_since = None
            time.sleep(args.interval)
            continue

        if status == 'ok' and hz > 0.0:
            if down_since is not None:
                _log(f'雷达点云已恢复正常 ({hz:.1f} Hz · {detail})')
            down_since = None
            reset_tried_in_outage = False
            driver_restarts_in_outage = 0
            time.sleep(args.interval)
            continue

        if down_since is None:
            down_since = now
            _log(f'检测到雷达点云异常: status={status} hz={hz:.1f} ({detail})')

        outage_s = now - down_since
        if (now - last_action_mono) < args.cooldown:
            time.sleep(args.interval)
            continue

        # 确认物理雷达是否可达；若网线未插/雷达断电，仅低频告警，避免死循环乱重启
        if not ping_host(args.lidar_ip):
            if (now - last_unreachable_log_mono) >= 20.0:
                _log(f'雷达 IP {args.lidar_ip} 不可达（请检查网线或雷达供电），恢复连通后将自动重拉')
                last_unreachable_log_mono = now
            time.sleep(args.interval)
            continue

        drv_pids = pgrep_pids('[l]ivox_ros2_driver_node')
        inp_pids = pgrep_pids('[i]nput_node')

        # 一级自愈：驱动与 input_node 都在，优先调用 /input/reset_time 解除时钟跳变假掉线
        if outage_s >= args.reset_delay and not reset_tried_in_outage and drv_pids and inp_pids:
            reset_tried_in_outage = True
            last_action_mono = now
            _log(f'雷达断流 {outage_s:.1f}s 且 {args.lidar_ip} 连通，执行一级自愈 (/input/reset_time)...')
            call_input_reset_time(args.env_script)
            time.sleep(args.interval)
            continue

        # 二级自愈：单独重拉僵死/退出的 livox_ros2_driver_node（不断开手机网关）
        if outage_s >= args.respawn_delay and driver_restarts_in_outage < 2:
            driver_restarts_in_outage += 1
            last_action_mono = now
            _log(
                f'雷达断流 {outage_s:.1f}s 未恢复，执行二级自愈：重拉 livox_ros2_driver_node '
                f'(第 {driver_restarts_in_outage}/2 次)...'
            )
            kill_processes(drv_pids, 'livox_ros2_driver_node')
            spawn_standalone_livox_if_missing(args.env_script, args.driver_config)
            time.sleep(1.5)
            call_input_reset_time(args.env_script)
            time.sleep(args.interval)
            continue

        # 三级兜底：连续 2 次单拉仍无点云，整组重启服务
        if outage_s >= args.respawn_delay and driver_restarts_in_outage >= 2 and args.allow_service_restart:
            last_action_mono = now
            _log('连续 2 次单独重拉雷达驱动仍无点云，触发三级兜底：重启 max-robot-gateway.service...')
            subprocess.run(
                ['sudo', '-n', 'systemctl', 'restart', 'max-robot-gateway.service'],
                check=False,
                timeout=15,
            )
            return 0

        time.sleep(args.interval)

    _log('收到退出信号，守护脚本已停止')
    return 0


if __name__ == '__main__':
    sys.exit(main())
