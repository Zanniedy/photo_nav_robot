import os
from pathlib import Path
import signal
import subprocess
import threading
import time
from typing import Callable


class ProcessSupervisor:
    """管理互斥的建图子进程组与导航子进程组，使用独立会话防止孤儿进程占端口/串口。"""

    def __init__(
        self,
        mapping_cmd_builder: Callable[[Path], list[str]] | None = None,
        nav_cmd_builder: Callable[[Path, Path], list[str]] | None = None,
        calibration_file: str = '~/max_robot/config/extrinsics_valid.yaml',
    ):
        self._lock = threading.RLock()
        self._proc: subprocess.Popen | None = None
        self._group_name: str | None = None
        self._calibration_file = os.path.expanduser(calibration_file)
        self._mapping_cmd_builder = mapping_cmd_builder or self._default_mapping_cmd
        self._nav_cmd_builder = nav_cmd_builder or self._default_nav_cmd

    def _default_mapping_cmd(self, staging_dir: Path) -> list[str]:
        return [
            'ros2',
            'launch',
            'robot_remote',
            'mapping_session.launch.py',
            f'staging_dir:={staging_dir}',
            f'calibration_file:={self._calibration_file}',
        ]

    def _default_nav_cmd(self, map_dir: Path, map_yaml: Path) -> list[str]:
        return [
            'ros2',
            'launch',
            'robot_remote',
            'nav_session.launch.py',
            f'map:={map_yaml}',
            f'backend_map_path:={map_dir}',
            f'calibration_file:={self._calibration_file}',
        ]

    def start_mapping(self, staging_dir: Path) -> None:
        with self._lock:
            self.stop_active()
            cmd = self._mapping_cmd_builder(staging_dir)
            self._spawn_locked('mapping', cmd)

    def start_navigation(self, map_dir: Path, map_yaml: Path) -> None:
        with self._lock:
            self.stop_active()
            cmd = self._nav_cmd_builder(map_dir, map_yaml)
            self._spawn_locked('navigation', cmd)

    def _spawn_locked(self, group_name: str, cmd: list[str]) -> None:
        self._proc = subprocess.Popen(
            cmd,
            start_new_session=True,
            stdin=subprocess.DEVNULL,
        )
        self._group_name = group_name

    def stop_active(self) -> None:
        with self._lock:
            proc, self._proc = self._proc, None
            self._group_name = None
        if proc is None:
            return
        if proc.poll() is not None:
            return
        pgid = proc.pid
        for sig, wait_s in ((signal.SIGINT, 4.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                return
            deadline = time.monotonic() + wait_s
            while time.monotonic() < deadline:
                if proc.poll() is not None:
                    return
                time.sleep(0.05)

    def active_group(self) -> str | None:
        with self._lock:
            if self._proc is None:
                return None
            return self._group_name

    def poll_unexpected_exit(self) -> tuple[str, int] | None:
        with self._lock:
            if self._proc is None:
                return None
            rc = self._proc.poll()
            if rc is None:
                return None
            name = self._group_name or 'unknown'
            self._proc = None
            self._group_name = None
            return name, int(rc)
