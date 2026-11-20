import asyncio
import json
import time

from robot_remote.dispatcher import Dispatcher, GatewayConfig
from robot_remote.gateway_node import GatewayServer
from robot_remote.map_store import MapStore, SliceConfig, decode_grid_zlib_b64
from robot_remote.mock_adapter import MockAdapter, MockSupervisor
from robot_remote.protocol import Cmd
from robot_remote.ws_transport import ws_connect


async def _recv_until(ws, predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rem = max(0.05, deadline - time.monotonic())
        raw = await asyncio.wait_for(ws.recv(), timeout=rem)
        msg = json.loads(raw)
        if predicate(msg):
            return msg
    raise TimeoutError('did not receive matching websocket message')


async def _send_cmd(ws, cmd, req_id, data=None):
    await ws.send(json.dumps({'cmd': int(cmd), 'req_id': req_id, 'data': data or {}}))
    return await _recv_until(ws, lambda m: m.get('type') == 'ack' and m.get('req_id') == req_id)


def test_end_to_end_mobile_app_journey_over_websocket(tmp_path):
    async def _run():
        store = MapStore(tmp_path, SliceConfig(resolution=0.1))
        sup = MockSupervisor()
        adp = MockAdapter(sup, goal_speed_mps=2.0, relocalize_delay_s=0.10)
        disp = Dispatcher(store, sup, adp, GatewayConfig(maps_root=str(tmp_path)))
        server = GatewayServer(disp, host='127.0.0.1', port=0, status_hz=10.0, map_interval_s=0.2)
        await server.start()
        try:
            url = f'ws://127.0.0.1:{server.bound_port}'
            async with ws_connect(url) as ws:
                # 1. Initial status has IDLE and battery_pct=100
                st0 = await _recv_until(ws, lambda m: m.get('type') == 'status')
                assert st0['state'] == 'IDLE' and st0['battery_pct'] == 100

                # 2. Start mapping + teleop + receive live compressed 2D occupancy grid
                ack_map = await _send_cmd(ws, Cmd.START_MAPPING, 'r1')
                assert ack_map['ok'] is True
                for _ in range(4):
                    await ws.send(json.dumps({'cmd': int(Cmd.TELEOP_VEL), 'data': {'vx': 0.3, 'wz': 0.1}}))
                    await asyncio.sleep(0.06)

                live_map = await _recv_until(ws, lambda m: m.get('type') == 'map', timeout=3.0)
                assert live_map['map_name'] == '_live_mapping'
                cells = decode_grid_zlib_b64(
                    live_map['data_b64'], live_map['width'], live_map['height']
                )
                assert cells.shape == (live_map['height'], live_map['width'])

                # 3. Record 2 points + set home + save map
                p1 = (await _send_cmd(ws, Cmd.RECORD_POINT, 'r2', {'name': '前台'}))['data']
                await ws.send(json.dumps({'cmd': int(Cmd.TELEOP_VEL), 'data': {'vx': 0.3, 'wz': 0.0}}))
                await asyncio.sleep(0.1)
                p2 = (await _send_cmd(ws, Cmd.RECORD_POINT, 'r3', {'name': '茶水间'}))['data']
                hm = await _send_cmd(ws, Cmd.SET_HOME, 'r4', {'use_current_pose': True})
                assert hm['ok'] is True and hm['data']['is_home'] is True

                saved = await _send_cmd(ws, Cmd.SAVE_MAP, 'r5', {'map_name': 'office1'})
                assert saved['ok'] is True and saved['data']['map_name'] == 'office1'

                # 4. List maps + start navigation + wait for NAV_READY
                listed = await _send_cmd(ws, Cmd.LIST_MAPS, 'r6')
                assert listed['data']['maps'][0]['map_name'] == 'office1'

                nav = await _send_cmd(ws, Cmd.START_NAV, 'r7', {'map_name': 'office1'})
                assert nav['ok'] is True and nav['data']['map']['map_name'] == 'office1'

                await _recv_until(
                    ws,
                    lambda m: m.get('type') == 'status' and m.get('state') == 'NAV_READY',
                    timeout=3.0,
                )

                # 5. Save route + start patrol + pause + resume + return home
                rt = (
                    await _send_cmd(
                        ws,
                        Cmd.SAVE_ROUTE,
                        'r8',
                        {'name': '白班', 'point_ids': [p1['id'], p2['id']], 'loop': True},
                    )
                )['data']
                pat = await _send_cmd(ws, Cmd.START_PATROL, 'r9', {'route_id': rt['id']})
                assert pat['ok'] is True

                paused = await _send_cmd(ws, Cmd.PAUSE_PATROL, 'r10')
                assert paused['ok'] is True
                resumed = await _send_cmd(ws, Cmd.RESUME_PATROL, 'r11')
                assert resumed['ok'] is True

                rhome = await _send_cmd(ws, Cmd.RETURN_HOME, 'r12')
                assert rhome['ok'] is True
                await _recv_until(
                    ws,
                    lambda m: m.get('type') == 'event' and m.get('event') == 'home_arrived',
                    timeout=4.0,
                )

                # 6. Software E-Stop & Release
                es = await _send_cmd(ws, Cmd.ESTOP, 'r13')
                assert es['ok'] is True and es['data']['state'] == 'ESTOPPED'
                rel = await _send_cmd(ws, Cmd.ESTOP_RELEASE, 'r14')
                assert rel['ok'] is True and rel['data']['state'] == 'NAV_READY'
        finally:
            await server.stop()
            adp.close()

    asyncio.run(asyncio.wait_for(_run(), timeout=8.0))


def test_gateway_logs_connections_commands_and_serves_ota_apk(tmp_path):
    import urllib.request

    fake_apk = tmp_path / 'Max_robot.apk'
    fake_apk_bytes = b'PK\x03\x04FAKE_APK_PAYLOAD' * 500
    fake_apk.write_bytes(fake_apk_bytes)
    (tmp_path / 'Max_robot.apk.version').write_text('20261119_235959\n', encoding='utf-8')

    logs: list[str] = []

    async def _run():
        store = MapStore(tmp_path / 'maps', SliceConfig(resolution=0.1))
        sup = MockSupervisor()
        adp = MockAdapter(sup)
        disp = Dispatcher(store, sup, adp, GatewayConfig(maps_root=str(tmp_path / 'maps')))
        server = GatewayServer(
            disp,
            host='127.0.0.1',
            port=0,
            apk_path=fake_apk,
            log_fn=logs.append,
        )
        await server.start()
        port = server.bound_port
        try:
            async with ws_connect(f'ws://127.0.0.1:{port}') as ws:
                await _recv_until(ws, lambda m: m.get('type') == 'status')
                await _send_cmd(ws, Cmd.START_MAPPING, 'log1')
                await ws.send(json.dumps({'cmd': int(Cmd.TELEOP_VEL), 'data': {'vx': 0.2, 'wz': 0.0}}))
                await ws.send(json.dumps({'cmd': int(Cmd.TELEOP_VEL), 'data': {'vx': 0.0, 'wz': 0.0}}))
                await asyncio.sleep(0.05)

            # Query OTA version & download APK on the same port over HTTP in executor thread
            loop = asyncio.get_running_loop()

            def _fetch_ota():
                with urllib.request.urlopen(f'http://127.0.0.1:{port}/app/version', timeout=3) as r:
                    ver = json.loads(r.read().decode('utf-8'))
                with urllib.request.urlopen(f'http://127.0.0.1:{port}/app/Max_robot.apk', timeout=3) as r:
                    apk_dl = r.read()
                return ver, apk_dl

            ver, apk_dl = await loop.run_in_executor(None, _fetch_ota)
            assert ver['available'] is True
            assert ver['build_id'] == '20261119_235959'
            assert ver['size_bytes'] == len(fake_apk_bytes)
            assert apk_dl == fake_apk_bytes
        finally:
            await server.stop()
            adp.close()

    asyncio.run(asyncio.wait_for(_run(), timeout=8.0))
    joined = '\n'.join(logs)
    assert '客户端已连接' in joined
    assert 'START_MAPPING' in joined
    assert '遥控' in joined
    assert '客户端已断开' in joined
    assert 'OTA' in joined
