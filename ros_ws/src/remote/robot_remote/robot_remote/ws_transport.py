"""零第三方依赖的 Python 3.10 标准库 RFC 6455 WebSocket 服务端与客户端（含同端口轻量 HTTP 路由）。

避免 Ubuntu 22.04 自带 python3-websockets 9.1 在 Python 3.10 下因 loop 参数废弃而崩溃的问题，
同时在同一端口支持 GET /app/version 与 GET /app/Max_robot.apk 实现局域网一键自更新。
"""
import asyncio
import base64
from contextlib import asynccontextmanager
import hashlib
import os
import struct
from typing import Any, AsyncIterator, Awaitable, Callable
from urllib.parse import urlparse

_WS_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'

_OP_CONT = 0x0
_OP_TEXT = 0x1
_OP_BIN = 0x2
_OP_CLOSE = 0x8
_OP_PING = 0x9
_OP_PONG = 0xA


class WsClosed(Exception):
    """WebSocket 连接已关闭。"""


def _xor_mask(data: bytes, mask: bytes) -> bytes:
    if not data:
        return b''
    n = len(data)
    repeated = (mask * ((n // 4) + 1))[:n]
    return (int.from_bytes(data, 'big') ^ int.from_bytes(repeated, 'big')).to_bytes(n, 'big')


def _encode_frame(opcode: int, payload: bytes, mask_output: bool) -> bytes:
    header = bytearray()
    header.append(0x80 | (opcode & 0x0F))
    length = len(payload)
    mask_bit = 0x80 if mask_output else 0x00
    if length < 126:
        header.append(mask_bit | length)
    elif length <= 0xFFFF:
        header.append(mask_bit | 126)
        header.extend(struct.pack('!H', length))
    else:
        header.append(mask_bit | 127)
        header.extend(struct.pack('!Q', length))

    if mask_output:
        mask_key = os.urandom(4)
        header.extend(mask_key)
        return bytes(header) + _xor_mask(payload, mask_key)
    return bytes(header) + payload


class WsConnection:
    def __init__(
        self,
        reader: asyncio.StreamReader,
        writer: asyncio.StreamWriter,
        is_client: bool = False,
        max_size: int = 262144,
    ):
        self._reader = reader
        self._writer = writer
        self._is_client = is_client
        self._max_size = max_size
        self._write_lock = asyncio.Lock()
        self._closed = False
        peer = writer.get_extra_info('peername')
        if isinstance(peer, tuple) and len(peer) >= 2:
            self.peer = f'{peer[0]}:{peer[1]}'
        else:
            self.peer = str(peer or 'unknown')

    async def send(self, text: str) -> None:
        if self._closed:
            raise WsClosed('connection closed')
        raw = text.encode('utf-8')
        frame = _encode_frame(_OP_TEXT, raw, mask_output=self._is_client)
        async with self._write_lock:
            if self._closed:
                raise WsClosed('connection closed')
            self._writer.write(frame)
            await self._writer.drain()

    async def _send_control(self, opcode: int, payload: bytes = b'') -> None:
        if self._closed:
            return
        frame = _encode_frame(opcode, payload[:125], mask_output=self._is_client)
        async with self._write_lock:
            if self._closed:
                return
            try:
                self._writer.write(frame)
                await self._writer.drain()
            except Exception:  # noqa: BLE001
                pass

    async def recv(self) -> str:
        fragments: list[bytes] = []
        total_len = 0
        while True:
            try:
                head = await self._reader.readexactly(2)
            except (asyncio.IncompleteReadError, ConnectionError, OSError) as exc:
                self._closed = True
                raise WsClosed('eof') from exc

            b0, b1 = head[0], head[1]
            fin = bool(b0 & 0x80)
            opcode = b0 & 0x0F
            masked = bool(b1 & 0x80)
            length = b1 & 0x7F

            try:
                if length == 126:
                    length = struct.unpack('!H', await self._reader.readexactly(2))[0]
                elif length == 127:
                    length = struct.unpack('!Q', await self._reader.readexactly(8))[0]
                if length > self._max_size or (total_len + length) > self._max_size:
                    await self.close()
                    raise WsClosed('frame exceeds max_size')
                mask_key = await self._reader.readexactly(4) if masked else b''
                payload = await self._reader.readexactly(length) if length else b''
            except (asyncio.IncompleteReadError, ConnectionError, OSError) as exc:
                self._closed = True
                raise WsClosed('eof') from exc

            if masked:
                payload = _xor_mask(payload, mask_key)

            if opcode == _OP_CLOSE:
                await self._send_control(_OP_CLOSE)
                await self.close()
                raise WsClosed('peer closed')
            if opcode == _OP_PING:
                await self._send_control(_OP_PONG, payload)
                continue
            if opcode == _OP_PONG:
                continue

            if opcode in (_OP_TEXT, _OP_BIN):
                fragments = [payload]
                total_len = len(payload)
            elif opcode == _OP_CONT:
                fragments.append(payload)
                total_len += len(payload)
            else:
                await self.close()
                raise WsClosed(f'unsupported opcode: {opcode}')

            if fin:
                data = b''.join(fragments)
                return data.decode('utf-8', errors='strict')

    def __aiter__(self) -> AsyncIterator[str]:
        return self

    async def __anext__(self) -> str:
        try:
            return await self.recv()
        except WsClosed as exc:
            raise StopAsyncIteration from exc

    async def close(self) -> None:
        if self._closed:
            return
        try:
            frame = _encode_frame(_OP_CLOSE, b'', mask_output=self._is_client)
            async with self._write_lock:
                self._closed = True
                self._writer.write(frame)
                await self._writer.drain()
        except Exception:  # noqa: BLE001
            self._closed = True
        finally:
            try:
                self._writer.close()
                await self._writer.wait_closed()
            except Exception:  # noqa: BLE001
                pass


HttpHandler = Callable[..., Awaitable[bool]]


class WsServer:
    def __init__(
        self,
        handler: Callable[[WsConnection], Awaitable[None]],
        host: str = '0.0.0.0',
        port: int = 8765,
        max_size: int = 262144,
        http_handler: HttpHandler | None = None,
    ):
        self._handler = handler
        self._host = host
        self._port = int(port)
        self._max_size = max_size
        self._http_handler = http_handler
        self._server: asyncio.AbstractServer | None = None
        self._active_tasks: set[asyncio.Task] = set()

    @property
    def bound_port(self) -> int:
        if self._server and self._server.sockets:
            return int(self._server.sockets[0].getsockname()[1])
        return self._port

    async def start(self) -> None:
        self._server = await asyncio.start_server(
            self._on_tcp_client, self._host, self._port
        )

    async def stop(self) -> None:
        if self._server is not None:
            self._server.close()
            await self._server.wait_closed()
            self._server = None
        for task in list(self._active_tasks):
            task.cancel()
        if self._active_tasks:
            await asyncio.gather(*self._active_tasks, return_exceptions=True)
        self._active_tasks.clear()

    async def _on_tcp_client(
        self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter
    ) -> None:
        task = asyncio.current_task()
        if task is not None:
            self._active_tasks.add(task)
        conn: WsConnection | None = None
        try:
            raw_headers = await asyncio.wait_for(reader.readuntil(b'\r\n\r\n'), timeout=5.0)
            lines = raw_headers.decode('latin-1').split('\r\n')
            req_parts = lines[0].split() if lines else []
            method = req_parts[0].upper() if len(req_parts) >= 1 else 'GET'
            req_path = req_parts[1] if len(req_parts) >= 2 else '/'

            headers: dict[str, str] = {}
            for line in lines[1:]:
                if ':' in line:
                    k, v = line.split(':', 1)
                    headers[k.strip().lower()] = v.strip()

            ws_key = headers.get('sec-websocket-key')
            if not ws_key or headers.get('upgrade', '').lower() != 'websocket':
                peer_raw = writer.get_extra_info('peername')
                peer_str = (
                    f'{peer_raw[0]}:{peer_raw[1]}'
                    if isinstance(peer_raw, tuple) and len(peer_raw) >= 2
                    else str(peer_raw or 'unknown')
                )
                if self._http_handler is not None:
                    content_len = 0
                    try:
                        content_len = max(0, min(self._max_size, int(headers.get('content-length', '0'))))
                    except ValueError:
                        content_len = 0
                    body = await asyncio.wait_for(reader.readexactly(content_len), timeout=5.0) if content_len > 0 else b''
                    try:
                        handled = await self._http_handler(method, req_path, peer_str, writer, body)
                    except TypeError:
                        handled = await self._http_handler(method, req_path, peer_str, writer)
                    if handled:
                        return
                writer.write(b'HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n')
                await writer.drain()
                return

            accept = base64.b64encode(
                hashlib.sha1((ws_key + _WS_GUID).encode('ascii')).digest()
            ).decode('ascii')
            resp = (
                'HTTP/1.1 101 Switching Protocols\r\n'
                'Upgrade: websocket\r\n'
                'Connection: Upgrade\r\n'
                f'Sec-WebSocket-Accept: {accept}\r\n\r\n'
            ).encode('ascii')
            writer.write(resp)
            await writer.drain()

            conn = WsConnection(reader, writer, is_client=False, max_size=self._max_size)
            await self._handler(conn)
        except (
            asyncio.CancelledError,
            asyncio.IncompleteReadError,
            asyncio.TimeoutError,
            ConnectionError,
            OSError,
        ):
            pass
        finally:
            if conn is not None:
                await conn.close()
            else:
                try:
                    writer.close()
                    await writer.wait_closed()
                except Exception:  # noqa: BLE001
                    pass
            if task is not None:
                self._active_tasks.discard(task)


@asynccontextmanager
async def ws_connect(url: str, max_size: int = 524288) -> AsyncIterator[WsConnection]:
    parsed = urlparse(url)
    host = parsed.hostname or '127.0.0.1'
    port = parsed.port or 80
    path = parsed.path or '/'
    if parsed.query:
        path = f'{path}?{parsed.query}'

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

    raw_resp = await asyncio.wait_for(reader.readuntil(b'\r\n\r\n'), timeout=5.0)
    status_line = raw_resp.decode('latin-1').split('\r\n', 1)[0]
    if '101' not in status_line:
        writer.close()
        raise WsClosed(f'handshake failed: {status_line}')

    conn = WsConnection(reader, writer, is_client=True, max_size=max_size)
    try:
        yield conn
    finally:
        await conn.close()
