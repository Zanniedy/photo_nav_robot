#!/usr/bin/env python3
"""外部「AI + 语音拍照」系统对接 Max Robot 网关的参考客户端。

特点：
  - 零第三方 pip 依赖（仅使用 Python 3 标准库实现 RFC 6455 WebSocket 客户端）；
  - 全程常驻心跳保活：无论空闲还是互动中，每 5s 持续发送 5001 心跳帧并检测回包超时（15s），
    绝不静默脱机，断线后自动重连并同步当前会话状态；
  - 收到机器人推送的 `interaction_ready` 事件后接管语音/拍照，期间通过 `5003 SET_LED`
    更新 LED 屏幕、通过常驻 `5001` 自动续期，收到 `interaction_canceled` 立刻中断，
    完成后发送 `5002 INTERACTION_DONE` 通知机器人恢复巡逻。

运行示例：
  python3 examples/external_ai_photo_client.py --host 192.168.1.130 --port 8765
"""

from __future__ import annotations

import argparse
import asyncio
import base64
import json
import os
import struct
import time
import uuid


CMD_INTERACTION_HEARTBEAT = 5001
CMD_INTERACTION_DONE = 5002
CMD_SET_LED = 5003
CMD_GET_INTERACTION_STATUS = 5004


class SimpleWsClient:
    """极简纯标准库 RFC 6455 WebSocket 文本客户端。"""

    def __init__(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        self._reader = reader
        self._writer = writer
        self._write_lock = asyncio.Lock()

    @classmethod
    async def connect(cls, host: str, port: int, path: str = '/') -> 'SimpleWsClient':
        reader, writer = await asyncio.wait_for(asyncio.open_connection(host, port), timeout=5.0)
        key = base64.b64encode(os.urandom(16)).decode('ascii')
        req = (
            f'GET {path} HTTP/1.1\r\n'
            f'Host: {host}:{port}\r\n'
            'Upgrade: websocket\r\n'
            'Connection: Upgrade\r\n'
            f'Sec-WebSocket-Key: {key}\r\n'
            'Sec-WebSocket-Version: 13\r\n\r\n'
        ).encode('ascii')
        writer.write(req)
        await writer.drain()
        raw = await asyncio.wait_for(reader.readuntil(b'\r\n\r\n'), timeout=5.0)
        if b'101 ' not in raw.split(b'\r\n', 1)[0]:
            writer.close()
            raise ConnectionError(f'WebSocket 握手失败: {raw[:80]!r}')
        return cls(reader, writer)

    async def send_json(self, obj: dict) -> None:
        payload = json.dumps(obj, ensure_ascii=False, separators=(',', ':')).encode('utf-8')
        mask = os.urandom(4)
        masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
        n = len(payload)
        if n < 126:
            header = struct.pack('!BB', 0x81, 0x80 | n)
        elif n < 65536:
            header = struct.pack('!BBH', 0x81, 0x80 | 126, n)
        else:
            header = struct.pack('!BBQ', 0x81, 0x80 | 127, n)
        async with self._write_lock:
            self._writer.write(header + mask + masked)
            await self._writer.drain()

    async def recv_json(self, timeout: float | None = None) -> dict | None:
        async def _read_one() -> dict | None:
            while True:
                b1, b2 = await self._reader.readexactly(2)
                opcode = b1 & 0x0F
                length = b2 & 0x7F
                if length == 126:
                    (length,) = struct.unpack('!H', await self._reader.readexactly(2))
                elif length == 127:
                    (length,) = struct.unpack('!Q', await self._reader.readexactly(8))
                payload = await self._reader.readexactly(length) if length else b''
                if opcode == 0x8:  # CLOSE
                    return None
                if opcode == 0x9:  # PING -> PONG
                    mask = os.urandom(4)
                    masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
                    async with self._write_lock:
                        self._writer.write(struct.pack('!BB', 0x8A, 0x80 | len(payload)) + mask + masked)
                        await self._writer.drain()
                    continue
                if opcode == 0xA:  # PONG
                    continue
                if opcode == 0x1:  # TEXT
                    return json.loads(payload.decode('utf-8'))

        if timeout is None:
            return await _read_one()
        return await asyncio.wait_for(_read_one(), timeout=timeout)

    async def close(self) -> None:
        try:
            self._writer.close()
            await self._writer.wait_closed()
        except Exception:  # noqa: BLE001
            pass


async def send_cmd(ws: SimpleWsClient, cmd: int, data: dict) -> str:
    req_id = f'ai_{uuid.uuid4().hex[:6]}'
    await ws.send_json({'cmd': cmd, 'req_id': req_id, 'data': data})
    return req_id


async def run_ai_voice_photo_workflow(
    ws: SimpleWsClient,
    session_id: str,
    cancel_event: asyncio.Event,
    work_seconds: float,
) -> None:
    """替换为真实 AI 语音对话 + 拍照流程；期间支持急停打断（续期由常驻心跳统一负责）。"""
    print(f'[AI拍照模块] 接管会话 {session_id}，启动语音交互与拍照...', flush=True)
    await send_cmd(ws, CMD_SET_LED, {'mode': 'text', 'text': 'talking', 'color': [0, 255, 160]})

    t0 = time.monotonic()
    switched_photo_tip = False
    while (time.monotonic() - t0) < work_seconds:
        if cancel_event.is_set():
            print(f'[AI拍照模块] 会话 {session_id} 收到机器人中断信号，立即退出', flush=True)
            return
        if not switched_photo_tip and (time.monotonic() - t0) >= work_seconds * 0.5:
            switched_photo_tip = True
            await send_cmd(ws, CMD_SET_LED, {'mode': 'text', 'text': '3 2 1', 'color': [255, 210, 0]})
        await asyncio.sleep(0.2)

    if cancel_event.is_set():
        return

    print(f'[AI拍照模块] 会话 {session_id} 拍照完成，通知机器人恢复巡逻 (cmd=5002)', flush=True)
    await send_cmd(
        ws,
        CMD_INTERACTION_DONE,
        {'session_id': session_id, 'status': 'ok', 'message': 'photo_saved'},
    )


async def client_loop(
    host: str,
    port: int,
    work_seconds: float,
    heartbeat_interval: float,
    heartbeat_timeout: float,
) -> None:
    while True:
        ws: SimpleWsClient | None = None
        active_task: asyncio.Task | None = None
        hb_task: asyncio.Task | None = None
        state = {'active_sid': None, 'last_rx': time.monotonic()}
        cancel_event = asyncio.Event()

        async def _heartbeat_loop(conn: SimpleWsClient) -> None:
            """常驻心跳保活：每 heartbeat_interval 秒发一次 5001，防止连接脱机并自动续期。"""
            while True:
                await asyncio.sleep(heartbeat_interval)
                sid = state['active_sid']
                payload = {'session_id': sid, 'extend_s': 30.0} if sid else {}
                await send_cmd(conn, CMD_INTERACTION_HEARTBEAT, payload)
                if (time.monotonic() - state['last_rx']) > heartbeat_timeout:
                    raise TimeoutError(f'连续 {heartbeat_timeout:.0f}s 未收到心跳回包，判定脱机重连')

        def _start_session(conn: SimpleWsClient, sid: str) -> None:
            nonlocal active_task, cancel_event
            if active_task and not active_task.done():
                cancel_event.set()
                active_task.cancel()
            state['active_sid'] = sid
            cancel_event = asyncio.Event()
            active_task = asyncio.create_task(
                run_ai_voice_photo_workflow(conn, sid, cancel_event, work_seconds)
            )

        try:
            ws = await SimpleWsClient.connect(host, port)
            state['last_rx'] = time.monotonic()
            print(f'[AI拍照模块] 已连接机器人网关 ws://{host}:{port}（心跳周期 {heartbeat_interval:.0f}s）', flush=True)
            await send_cmd(ws, CMD_GET_INTERACTION_STATUS, {})
            hb_task = asyncio.create_task(_heartbeat_loop(ws))

            while True:
                msg = await ws.recv_json(timeout=heartbeat_timeout)
                if msg is None:
                    break
                state['last_rx'] = time.monotonic()
                mtype = msg.get('type')
                if mtype == 'event':
                    ev = msg.get('event')
                    if ev == 'interaction_ready':
                        sid = str(msg.get('session_id', ''))
                        if sid:
                            _start_session(ws, sid)
                    elif ev in ('interaction_canceled', 'interaction_finished'):
                        sid = str(msg.get('session_id', ''))
                        if sid and sid == state['active_sid']:
                            cancel_event.set()
                            state['active_sid'] = None
                        print(f'[AI拍照模块] 收到事件 {ev}: {msg}', flush=True)
                elif mtype == 'ack':
                    cmd = msg.get('cmd')
                    data = msg.get('data') or {}
                    # 重连查询 5004 若发现机器人已在等待接管，立即补接
                    if cmd == CMD_GET_INTERACTION_STATUS and data.get('state') == 'waiting_external':
                        sid = str(data.get('session_id') or '')
                        if sid and sid != state['active_sid']:
                            _start_session(ws, sid)
                    elif cmd != CMD_INTERACTION_HEARTBEAT or not msg.get('ok'):
                        print(f'[AI拍照模块] 收到命令响应: {msg}', flush=True)
        except asyncio.CancelledError:
            raise
        except Exception as exc:  # noqa: BLE001
            print(f'[AI拍照模块] 连接异常/脱机({exc})，2 秒后自动重连...', flush=True)
        finally:
            cancel_event.set()
            if hb_task and not hb_task.done():
                hb_task.cancel()
            if active_task and not active_task.done():
                active_task.cancel()
            if ws is not None:
                await ws.close()
        await asyncio.sleep(2.0)


def main() -> None:
    parser = argparse.ArgumentParser(description='Max Robot 外部 AI+语音拍照对接参考客户端')
    parser.add_argument('--host', default='192.168.1.130', help='机器人网关 IP')
    parser.add_argument('--port', type=int, default=8765, help='机器人网关端口')
    parser.add_argument('--work-seconds', type=float, default=6.0, help='模拟语音对话+拍照耗时(s)')
    parser.add_argument('--heartbeat-interval', type=float, default=5.0, help='常驻心跳间隔(s)')
    parser.add_argument('--heartbeat-timeout', type=float, default=15.0, help='心跳回包超时判定(s)')
    args = parser.parse_args()
    try:
        asyncio.run(
            client_loop(
                args.host,
                args.port,
                args.work_seconds,
                args.heartbeat_interval,
                args.heartbeat_timeout,
            )
        )
    except KeyboardInterrupt:
        print('\n[AI拍照模块] 已退出', flush=True)


if __name__ == '__main__':
    main()
