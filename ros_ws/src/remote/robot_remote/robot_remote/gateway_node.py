import argparse
import asyncio
from datetime import datetime
import os
from pathlib import Path
import signal
import time
from typing import Any, Callable
import uuid
import yaml

from robot_remote.dispatcher import Dispatcher, GatewayConfig
from robot_remote.map_store import MapStore, SliceConfig
from robot_remote.mock_adapter import MockAdapter, MockSupervisor
from robot_remote.proc_supervisor import ProcessSupervisor
from robot_remote.protocol import (
    Cmd,
    CommandError,
    dumps_json,
    make_ack,
    parse_request,
)
from robot_remote.ws_transport import WsClosed, WsConnection, WsServer

_BLOCKING_CMDS = frozenset({
    Cmd.START_MAPPING,
    Cmd.SAVE_MAP,
    Cmd.CANCEL_MAPPING,
    Cmd.START_NAV,
    Cmd.STOP_NAV,
    Cmd.GET_MAP_DATA,
    Cmd.DELETE_MAP,
})


def _default_log(msg: str) -> None:
    ts = datetime.now().strftime('%H:%M:%S.%f')[:-3]
    print(f'[{ts}] [mobile_gateway] {msg}', flush=True)


def _discover_default_apk_path() -> Path:
    candidates = [
        Path.cwd() / 'Max_robot.apk',
        Path.cwd().parent / 'Max_robot.apk',
        Path('/home/lsy/cs_project/robot/Max_robot.apk'),
        Path('~/max_robot/Max_robot.apk').expanduser(),
    ]
    for cand in candidates:
        if cand.is_file():
            return cand.resolve()
    return (Path.cwd() / 'Max_robot.apk').resolve()


class GatewayServer:
    """单端口轻量 WebSocket 任务分拣网关 + 同端口局域网 APK 一键自更新服务。"""

    def __init__(
        self,
        dispatcher: Dispatcher,
        host: str = '0.0.0.0',
        port: int = 8765,
        status_hz: float = 4.0,
        map_interval_s: float = 3.0,
        diagnostics_hz: float = 0.5,
        apk_path: str | Path | None = None,
        log_fn: Callable[[str], None] | None = None,
    ):
        self.dispatcher = dispatcher
        self.host = host
        self.port = int(port)
        self.status_hz = max(0.5, float(status_hz))
        self.map_interval_s = max(0.1, float(map_interval_s))
        self.diagnostics_hz = max(0.1, min(2.0, float(diagnostics_hz)))
        self.apk_path = (
            Path(os.path.expanduser(str(apk_path))).resolve()
            if apk_path is not None
            else _discover_default_apk_path()
        )
        self._log = log_fn or _default_log

        self._clients: set[WsConnection] = set()
        self._server: WsServer | None = None
        self._tasks: list[asyncio.Task] = []
        self._running = False
        self._last_teleop_log_ts: dict[str, float] = {}
        self._was_moving: dict[str, bool] = {}

    @property
    def bound_port(self) -> int:
        if self._server is not None:
            return self._server.bound_port
        return self.port

    async def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._server = WsServer(
            self._handle_client,
            host=self.host,
            port=self.port,
            max_size=262144,
            http_handler=self._handle_http,
        )
        await self._server.start()
        loop = asyncio.get_running_loop()
        self._tasks = [
            loop.create_task(self._tick_loop()),
            loop.create_task(self._status_loop()),
            loop.create_task(self._diagnostics_loop()),
            loop.create_task(self._path_loop()),
            loop.create_task(self._map_loop()),
        ]

    async def stop(self) -> None:
        if not self._running:
            return
        self._running = False
        for task in self._tasks:
            task.cancel()
        if self._tasks:
            await asyncio.gather(*self._tasks, return_exceptions=True)
        self._tasks.clear()

        for ws in list(self._clients):
            try:
                await ws.close()
            except Exception:  # noqa: BLE001
                pass
        self._clients.clear()

        if self._server is not None:
            await self._server.stop()
            self._server = None

    def _resolve_apk_info(self) -> tuple[Path | None, dict[str, Any]]:
        apk = self.apk_path if self.apk_path.is_file() else _discover_default_apk_path()
        if not apk.is_file():
            return None, {'available': False, 'build_id': '', 'size_bytes': 0}
        st = apk.stat()
        ver_file = apk.parent / f'{apk.name}.version'
        if ver_file.is_file():
            build_id = ver_file.read_text(encoding='utf-8').strip()
        else:
            build_id = datetime.fromtimestamp(st.st_mtime).strftime('%Y%m%d_%H%M%S')
        updated_at = datetime.fromtimestamp(st.st_mtime).strftime('%Y-%m-%d %H:%M:%S')
        return apk, {
            'available': True,
            'build_id': build_id,
            'size_bytes': int(st.st_size),
            'updated_at': updated_at,
            'download_path': '/app/Max_robot.apk',
        }

    async def _send_http_json(
        self,
        writer: asyncio.StreamWriter,
        payload: dict[str, Any],
        status: str = '200 OK',
    ) -> None:
        body = dumps_json(payload).encode('utf-8')
        header = (
            f'HTTP/1.1 {status}\r\n'
            'Content-Type: application/json; charset=utf-8\r\n'
            f'Content-Length: {len(body)}\r\n'
            'Cache-Control: no-store\r\n'
            'Connection: close\r\n\r\n'
        ).encode('ascii')
        writer.write(header + body)
        await writer.drain()

    async def _handle_http(
        self,
        method: str,
        req_path: str,
        peer: str,
        writer: asyncio.StreamWriter,
        body: bytes = b'',
    ) -> bool:
        clean_path = req_path.split('?', 1)[0]

        # 外部 AI / 语音拍照系统 HTTP 轻量对接接口（与 WebSocket 5001~5004 等价）
        if clean_path == '/api/v1/interaction/status' and method == 'GET':
            ack = self.dispatcher.dispatch(
                parse_request(dumps_json({'cmd': int(Cmd.GET_INTERACTION_STATUS), 'req_id': 'http', 'data': {}})),
                client_id=f'http:{peer}',
            )
            await self._send_http_json(writer, ack or {'ok': True})
            return True

        http_post_map = {
            '/api/v1/interaction/heartbeat': Cmd.INTERACTION_HEARTBEAT,
            '/api/v1/interaction/done': Cmd.INTERACTION_DONE,
            '/api/v1/led': Cmd.SET_LED,
        }
        if clean_path in http_post_map and method == 'POST':
            import json
            try:
                data = json.loads(body.decode('utf-8')) if body.strip() else {}
                if not isinstance(data, dict):
                    raise ValueError('JSON body must be an object')
            except Exception as exc:  # noqa: BLE001
                await self._send_http_json(
                    writer, {'ok': False, 'code': 'BAD_REQUEST', 'msg': str(exc)}, status='400 Bad Request'
                )
                return True
            cmd_code = http_post_map[clean_path]
            env = parse_request(dumps_json({'cmd': int(cmd_code), 'req_id': 'http', 'data': data}))
            ack = self.dispatcher.dispatch(env, client_id=f'http:{peer}')
            await self._flush_events()
            status = '200 OK' if (ack and ack.get('ok')) else '409 Conflict'
            await self._send_http_json(writer, ack or {'ok': True}, status=status)
            self._log(f'HTTP 外部交互接口 [{peer}] {clean_path} -> ok={bool(ack and ack.get("ok"))}')
            return True

        if method != 'GET':
            return False

        if clean_path == '/api/v1/diagnostics' and method == 'GET':
            await self._send_http_json(writer, self.dispatcher.diagnostics_frame())
            return True

        if clean_path == '/app/version':
            _, info = self._resolve_apk_info()
            await self._send_http_json(writer, info)
            self._log(f'OTA 版本查询 [{peer}] -> available={info["available"]} build={info["build_id"]}')
            return True

        if clean_path in ('/app/Max_robot.apk', '/Max_robot.apk'):
            apk_file, info = self._resolve_apk_info()
            if apk_file is None:
                msg = b'Max_robot.apk not found on gateway host'
                writer.write(
                    f'HTTP/1.1 404 Not Found\r\nContent-Length: {len(msg)}\r\nConnection: close\r\n\r\n'.encode('ascii')
                    + msg
                )
                await writer.drain()
                self._log(f'OTA 下载失败 [{peer}] -> 未找到本地 Max_robot.apk')
                return True

            size = info['size_bytes']
            mb = size / (1024 * 1024)
            self._log(f'OTA 开始推送更新包 [{peer}] {apk_file.name} ({mb:.1f} MB, build={info["build_id"]})')
            header = (
                'HTTP/1.1 200 OK\r\n'
                'Content-Type: application/vnd.android.package-archive\r\n'
                'Content-Disposition: attachment; filename="Max_robot.apk"\r\n'
                f'Content-Length: {size}\r\n'
                'Cache-Control: no-store\r\n'
                'Connection: close\r\n\r\n'
            ).encode('ascii')
            writer.write(header)
            await writer.drain()

            with apk_file.open('rb') as stream:
                while True:
                    chunk = stream.read(65536)
                    if not chunk:
                        break
                    writer.write(chunk)
                    await writer.drain()
            self._log(f'OTA 更新包推送完成 [{peer}] ({mb:.1f} MB)')
            return True

        return False

    async def _broadcast(self, payload_text: str) -> None:
        if not self._clients:
            return
        stale = []
        for ws in list(self._clients):
            try:
                await ws.send(payload_text)
            except Exception:  # noqa: BLE001
                stale.append(ws)
        for ws in stale:
            self._clients.discard(ws)

    async def _flush_events(self) -> None:
        events = self.dispatcher.drain_events()
        for ev in events:
            self._log(f'状态事件: {ev.get("event")} {ev}')
            await self._broadcast(dumps_json(ev))

    async def _tick_loop(self) -> None:
        while self._running:
            self.dispatcher.tick()
            await self._flush_events()
            await asyncio.sleep(0.05)

    async def _status_loop(self) -> None:
        period = 1.0 / self.status_hz
        while self._running:
            if self._clients:
                await self._broadcast(dumps_json(self.dispatcher.status_frame()))
            await asyncio.sleep(period)

    async def _diagnostics_loop(self) -> None:
        period = 1.0 / self.diagnostics_hz
        while self._running:
            if self._clients:
                await self._broadcast(dumps_json(self.dispatcher.diagnostics_frame()))
            await asyncio.sleep(period)

    async def _path_loop(self) -> None:
        while self._running:
            if self._clients:
                pf = self.dispatcher.poll_path_frame()
                if pf is not None:
                    await self._broadcast(dumps_json(pf))
            await asyncio.sleep(0.5)

    async def _map_loop(self) -> None:
        while self._running:
            if self._clients:
                mf = self.dispatcher.poll_live_map_frame()
                if mf is not None:
                    self._log(
                        f'推送实时栅格地图 ({mf["width"]}x{mf["height"]}, '
                        f'草稿点={len(mf["points"])}, b64={len(mf["data_b64"])}B)'
                    )
                    await self._broadcast(dumps_json(mf))
            await asyncio.sleep(self.map_interval_s)

    def _log_teleop(self, client_id: str, peer: str, data: dict[str, Any], ack: dict[str, Any] | None) -> None:
        if ack is not None and not ack.get('ok', True):
            self._log(f'遥控被拒 [{peer}] -> {ack.get("code")}: {ack.get("msg")}')
            return
        vx = float(data.get('vx', 0.0) or 0.0)
        wz = float(data.get('wz', 0.0) or 0.0)
        moving = (abs(vx) > 1e-4 or abs(wz) > 1e-4)
        now = time.monotonic()
        if not moving:
            if self._was_moving.get(client_id, False):
                self._was_moving[client_id] = False
                self._log(f'遥控停止 [{peer}] vx=0.000, wz=0.000')
            return
        last_t = self._last_teleop_log_ts.get(client_id, 0.0)
        if not self._was_moving.get(client_id, False) or (now - last_t) >= 1.0:
            self._was_moving[client_id] = True
            self._last_teleop_log_ts[client_id] = now
            pose = self.dispatcher.adapter.get_pose()
            pose_str = (
                f'pose=({pose[0]:.2f}, {pose[1]:.2f}, {pose[2]:.2f})'
                if pose is not None
                else 'pose=None'
            )
            self._log(f'遥控指令 [{peer}] vx={vx:+.3f} m/s, wz={wz:+.3f} rad/s | {pose_str}')

    async def _handle_client(self, ws: WsConnection) -> None:
        client_id = f'cli_{uuid.uuid4().hex[:8]}'
        peer = ws.peer
        self._clients.add(ws)
        self._log(
            f'客户端已连接: {peer} (id={client_id}, 当前在线={len(self._clients)}, '
            f'系统状态={self.dispatcher.state.value})'
        )
        loop = asyncio.get_running_loop()
        try:
            await ws.send(dumps_json(self.dispatcher.status_frame()))
            await ws.send(dumps_json(self.dispatcher.diagnostics_frame()))
            cur_path = self.dispatcher.current_path_frame()
            if cur_path['global'] or cur_path['local']:
                await ws.send(dumps_json(cur_path))
            async for raw in ws:
                try:
                    env = parse_request(raw)
                except CommandError as exc:
                    self._log(f'非法请求 [{peer}] -> {exc.code.value}: {exc.msg}')
                    err_ack = make_ack(0, None, ok=False, code=exc.code, msg=exc.msg)
                    await ws.send(dumps_json(err_ack))
                    continue

                if env.cmd in _BLOCKING_CMDS:
                    ack = await loop.run_in_executor(
                        None, self.dispatcher.dispatch, env, client_id
                    )
                else:
                    ack = self.dispatcher.dispatch(env, client_id)

                if env.cmd == Cmd.TELEOP_VEL:
                    self._log_teleop(client_id, peer, env.data, ack)
                else:
                    status_txt = (
                        'OK'
                        if (ack and ack.get('ok'))
                        else f'FAILED({ack.get("code")}: {ack.get("msg")})'
                        if ack
                        else 'OK'
                    )
                    self._log(
                        f'收到指令 [{peer}] cmd={int(env.cmd)}({env.cmd.name}) '
                        f'data={env.data} -> {status_txt}'
                    )

                if ack is not None:
                    await ws.send(dumps_json(ack))
                await self._flush_events()
        except WsClosed:
            pass
        finally:
            self._clients.discard(ws)
            self._last_teleop_log_ts.pop(client_id, None)
            self._was_moving.pop(client_id, None)
            self.dispatcher.on_client_disconnect(client_id)
            self._log(f'客户端已断开: {peer} (id={client_id}, 当前在线={len(self._clients)})')


def load_gateway_yaml(path: str | None) -> dict[str, Any]:
    if not path:
        return {}
    cfg_path = Path(os.path.expanduser(path))
    if not cfg_path.is_file():
        return {}
    return yaml.safe_load(cfg_path.read_text(encoding='utf-8')) or {}


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description='RDK X5 Mobile Task Gateway')
    parser.add_argument('--config', default='', help='gateway.yaml 路径')
    parser.add_argument('--host', default=None, help='WebSocket 监听地址')
    parser.add_argument('--port', type=int, default=None, help='WebSocket 监听端口')
    parser.add_argument('--maps-root', default=None, help='地图存储根目录')
    parser.add_argument('--apk-path', default=None, help='用于手机远程自更新的 Max_robot.apk 路径')
    parser.add_argument('--mock', action='store_true', help='启用无硬件仿真模式供手机端联调')
    args, _ = parser.parse_known_args(argv)

    raw_cfg = load_gateway_yaml(args.config)
    host = args.host or raw_cfg.get('host', '0.0.0.0')
    port = args.port if args.port is not None else int(raw_cfg.get('port', 8765))
    maps_root = args.maps_root or raw_cfg.get('maps_root', '~/max_robot/maps')
    apk_path = args.apk_path or raw_cfg.get('apk_path')
    slice_raw = raw_cfg.get('slice') or {}
    slice_cfg = SliceConfig(
        ground_z=float(slice_raw.get('ground_z', 0.0)),
        z_min=float(slice_raw.get('z_min', 0.18)),
        z_max=float(slice_raw.get('z_max', 1.40)),
        resolution=float(slice_raw.get('resolution', 0.05)),
    )
    gw_cfg = GatewayConfig(
        max_vx=float(raw_cfg.get('max_vx', 0.28)),
        max_wz=float(raw_cfg.get('max_wz', 0.50)),
        teleop_timeout_s=float(raw_cfg.get('teleop_timeout_s', 0.30)),
        maps_root=maps_root,
        slice_cfg=slice_cfg,
    )
    store = MapStore(maps_root, slice_cfg)

    if args.mock:
        supervisor: Any = MockSupervisor()
        adapter: Any = MockAdapter(supervisor, resolution=slice_cfg.resolution)
    else:
        from robot_remote.ros_adapter import RosAdapter
        supervisor = ProcessSupervisor(
            calibration_file=str(
                raw_cfg.get('calibration_file', '~/max_robot/config/extrinsics_valid.yaml')
            )
        )
        adapter = RosAdapter()

    dispatcher = Dispatcher(store, supervisor, adapter, gw_cfg)
    server = GatewayServer(
        dispatcher,
        host=host,
        port=port,
        status_hz=float(raw_cfg.get('status_hz', 4.0)),
        map_interval_s=float(raw_cfg.get('map_interval_s', 3.0)),
        diagnostics_hz=float(raw_cfg.get('diagnostics_hz', 0.5)),
        apk_path=apk_path,
    )

    async def _serve_forever() -> None:
        stop_future = asyncio.get_running_loop().create_future()
        for sig in (signal.SIGINT, signal.SIGTERM):
            try:
                asyncio.get_running_loop().add_signal_handler(
                    sig,
                    lambda: None if stop_future.done() else stop_future.set_result(True),
                )
            except NotImplementedError:
                pass
        await server.start()
        _, apk_info = server._resolve_apk_info()
        ota_str = (
            f'OTA就绪(build={apk_info["build_id"]})'
            if apk_info['available']
            else 'OTA未放置Max_robot.apk'
        )
        _default_log(
            f'服务已启动 ws://{host}:{server.bound_port} '
            f'({"MOCK仿真模式" if args.mock else "ROS2真机模式"}, maps={store.maps_root}, {ota_str})'
        )
        try:
            await stop_future
        finally:
            await server.stop()
            supervisor.stop_active()
            adapter.close()

    asyncio.run(_serve_forever())


if __name__ == '__main__':
    main()
