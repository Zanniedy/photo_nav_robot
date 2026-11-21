#!/usr/bin/env python3
"""外部「AI + 语音拍照」系统对接 Max Robot 网关的极简参考客户端。

特点：
  - 零第三方 pip 依赖（仅使用 Python 3 标准库实现 RFC 6455 WebSocket 客户端）；
  - 自动断线重连，与手机 App 并存接入同一 TCP :8765 端口；
  - 监听机器人广播的 `interaction_ready` 事件，在 AI 对话/拍照期间通过
    `5003 SET_LED` 更新屏幕文案、通过 `5001 INTERACTION_HEARTBEAT` 保活续期，
    若收到 `interaction_canceled` 立刻中断，完成后发送 `5002 INTERACTION_DONE`
    通知机器人恢复巡逻。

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
    """极简纯标准库 RFC 6455 WebSocket 文本客户端（仅用于对接示例）。"""

    def __init__(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        self._reader = reader
        self._writer = writer
        self._write_lock = asyncio.Lock()

    @classmethod
    async def connect(cls, host: str, port: int, path: str = '/') -> 'SimpleWsClient':
        reader, writer = await asyncio.open_connection(host, port)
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
        raw = await reader.readuntil(b'\r\n\r\n')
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

    async def recv_json(self) -> dict | None:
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
            if opcode == 0x1:  # TEXT
                return json.loads(payload.decode('utf-8'))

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
    """替换为真实 AI 语音对话 + 拍照流程；期间自动保活续期并支持急停打断。"""
    print(f'[AI拍照模块] 接管会话 {session_id}，启动语音交互与拍照...', flush=True)
    await send_cmd(ws, CMD_SET_LED, {'mode': 'text', 'text': 'talking', 'color': [0, 255, 160]})

    t0 = time.monotonic()
    last_hb = t0
    switched_photo_tip = False

    while (time.monotonic() - t0) < work_seconds:
        if cancel_event.is_set():
            print(f'[AI拍照模块] 会话 {session_id} 收到机器人中断信号，立即收尾退出', flush=True)
            return
        now = time.monotonic()
        # 每 10s 发送一次 5001 续期心跳，确保长对话不会触发机器人超时离开
        if (now - last_hb) >= 10.0:
            await send_cmd(ws, CMD_INTERACTION_HEARTBEAT, {'session_id': session_id, 'extend_s': 30.0})
            last_hb = now
        if not switched_photo_tip and (now - t0) >= work_seconds * 0.5:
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


async def client_loop(host: str, port: int, work_seconds: float) -> None:
    while True:
        ws: SimpleWsClient | None = None
        active_task: asyncio.Task | None = None
        active_sid: str | None = None
        cancel_event = asyncio.Event()
        try:
            ws = await SimpleWsClient.connect(host, port)
            print(f'[AI拍照模块] 已连接机器人网关 ws://{host}:{port}', flush=True)
            await send_cmd(ws, CMD_GET_INTERACTION_STATUS, {})

            while True:
                msg = await ws.recv_json()
                if msg is None:
                    break
                mtype = msg.get('type')
                if mtype == 'event':
                    ev = msg.get('event')
                    if ev == 'interaction_ready':
                        sid = str(msg.get('session_id', ''))
                        if active_task and not active_task.done():
                            cancel_event.set()
                            active_task.cancel()
                        active_sid = sid
                        cancel_event = asyncio.Event()
                        active_task = asyncio.create_task(
                            run_ai_voice_photo_workflow(ws, sid, cancel_event, work_seconds)
                        )
                    elif ev in ('interaction_canceled', 'interaction_finished'):
                        sid = str(msg.get('session_id', ''))
                        if sid == active_sid:
                            cancel_event.set()
                            active_sid = None
                elif mtype == 'ack' and not msg.get('ok', True):
                    print(f'[AI拍照模块] 命令失败 cmd={msg.get("cmd")} code={msg.get("code")} msg={msg.get("msg")}', flush=True)
        except Exception as exc:  # noqa: BLE001
            print(f'[AI拍照模块] 连接断开 ({exc})，3s 后自动重连...', flush=True)
        finally:
            cancel_event.set()
            if active_task and not active_task.done():
                active_task.cancel()
            if ws is not None:
                await ws.close()
        await asyncio.sleep(3.0)


def main() -> int:
    parser = argparse.ArgumentParser(description='外部 AI + 语音拍照系统对接示例客户端')
    parser.add_argument('--host', default='192.168.1.130', help='机器人 IP（本机运行填 127.0.0.1）')
    parser.add_argument('--port', type=int, default=8765, help='mobile_gateway 端口')
    parser.add_argument('--work-seconds', type=float, default=6.0, help='模拟 AI 语音+拍照耗时(s)')
    args = parser.parse_args()
    try:
        asyncio.run(client_loop(args.host, args.port, args.work_seconds))
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
