import asyncio
import tornado.websocket

from robot_remote.ws_transport import WsServer, ws_connect


def test_rfc6455_small_medium_large_and_tornado_interop():
    received_by_server = []

    async def handler(conn):
        async for text in conn:
            received_by_server.append(len(text))
            await conn.send(f'echo:{len(text)}:{text[:8]}')

    async def _run():
        srv = WsServer(handler, host='127.0.0.1', port=0, max_size=262144)
        await srv.start()
        try:
            url = f'ws://127.0.0.1:{srv.bound_port}/ws'
            # 1. Built-in client: <126B, 16-bit (4096B), and >65535B (70000B) frames
            async with ws_connect(url) as cli:
                for sz in (10, 4096, 70000):
                    payload = ('A' * sz)
                    await cli.send(payload)
                    reply = await cli.recv()
                    assert reply == f'echo:{sz}:{payload[:8]}'

            # 2. Independent third-party RFC 6455 client (Tornado) interop
            t_conn = await tornado.websocket.websocket_connect(url)
            await t_conn.write_message('hello_from_flutter_equiv')
            t_reply = await t_conn.read_message()
            assert t_reply == 'echo:24:hello_fr'
            t_conn.close()
        finally:
            await srv.stop()

    asyncio.run(asyncio.wait_for(_run(), timeout=5.0))
    assert received_by_server == [10, 4096, 70000, 24]
