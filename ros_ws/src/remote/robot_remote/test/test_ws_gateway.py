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

                # 巡逻启动后，客户端应收到转发的规划路径帧
                pf = await _recv_until(
                    ws,
                    lambda m: m.get('type') == 'path' and len(m.get('global', [])) >= 2,
                    timeout=2.5,
                )
                assert len(pf['local']) >= 2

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


def test_ws_and_http_external_interaction_interface(tmp_path):
    import urllib.request

    async def _run():
        store = MapStore(tmp_path / 'maps', SliceConfig(resolution=0.1))
        sup = MockSupervisor()
        adp = MockAdapter(sup)
        disp = Dispatcher(store, sup, adp, GatewayConfig(maps_root=str(tmp_path / 'maps')))
        server = GatewayServer(disp, host='127.0.0.1', port=0)
        await server.start()
        port = server.bound_port
        try:
            # 模拟机器人刚完成打招呼进入 waiting_external 状态
            disp.greeter.state = 'waiting_external'
            disp.greeter.session_id = 'int_test1234'
            disp.greeter._deadline_t = disp._clock() + 30.0
            disp.greeter._paused_patrol = False

            async with ws_connect(f'ws://127.0.0.1:{port}') as ws:
                await _recv_until(ws, lambda m: m.get('type') == 'status')
                # WS 5004 查询交互状态
                ack_st = await _send_cmd(ws, Cmd.GET_INTERACTION_STATUS, 'st1')
                assert ack_st['ok'] is True
                assert ack_st['data']['session_id'] == 'int_test1234'
                # WS 5003 更新 LED
                ack_led = await _send_cmd(ws, Cmd.SET_LED, 'led1', {'mode': 'text', 'text': '3 2 1', 'color': [0, 255, 128]})
                assert ack_led['ok'] is True
                # WS 5001 心跳续期
                ack_hb = await _send_cmd(ws, Cmd.INTERACTION_HEARTBEAT, 'hb1', {'session_id': 'int_test1234', 'extend_s': 45.0})
                assert ack_hb['ok'] is True
                assert ack_hb['data']['remaining_timeout_s'] > 30.0

            # 同端口 HTTP GET /api/v1/interaction/status 与 POST /api/v1/interaction/done
            loop = asyncio.get_running_loop()

            def _http_flow():
                with urllib.request.urlopen(f'http://127.0.0.1:{port}/api/v1/interaction/status', timeout=3) as r:
                    st = json.loads(r.read().decode('utf-8'))
                req = urllib.request.Request(
                    f'http://127.0.0.1:{port}/api/v1/interaction/done',
                    data=json.dumps({'session_id': 'int_test1234', 'status': 'ok', 'message': 'photo_ok'}).encode('utf-8'),
                    headers={'Content-Type': 'application/json'},
                    method='POST',
                )
                with urllib.request.urlopen(req, timeout=3) as r:
                    done = json.loads(r.read().decode('utf-8'))
                return st, done

            st, done = await loop.run_in_executor(None, _http_flow)
            assert st['ok'] is True and st['data']['state'] == 'waiting_external'
            assert done['ok'] is True and done['data']['state'] == 'idle'

            # 空闲待机期持续发 5001（不传 session_id）应返回 ok=True, alive=True 防脱机
            async with ws_connect(f'ws://127.0.0.1:{port}') as ws2:
                await _recv_until(ws2, lambda m: m.get('type') == 'status')
                ack_idle_hb = await _send_cmd(ws2, Cmd.INTERACTION_HEARTBEAT, 'hb_idle', {})
                assert ack_idle_hb['ok'] is True
                assert ack_idle_hb['data']['alive'] is True
                assert ack_idle_hb['data']['interaction_state'] == 'idle'
            assert disp.greeter.state == 'idle'
        finally:
            await server.stop()
            adp.close()

    asyncio.run(asyncio.wait_for(_run(), timeout=8.0))


def test_diagnostics_frame_push_and_query(tmp_path):
    import urllib.request

    async def _run():
        store = MapStore(tmp_path, SliceConfig(resolution=0.1))
        sup = MockSupervisor()
        adp = MockAdapter(sup)
        disp = Dispatcher(store, sup, adp, GatewayConfig(maps_root=str(tmp_path)))
        server = GatewayServer(
            disp,
            host='127.0.0.1',
            port=0,
            status_hz=5.0,
            diagnostics_hz=0.5,
            map_interval_s=1.0,
        )
        await server.start()
        try:
            url = f'ws://127.0.0.1:{server.bound_port}'
            async with ws_connect(url) as ws:
                # 建连立即收到首帧 diagnostics
                diag = await _recv_until(ws, lambda m: m.get('type') == 'diagnostics', timeout=2.0)
                assert diag['overall'] == 'ok'
                ids = {m['id'] for m in diag['modules']}
                assert {'lidar', 'chassis_imu', 'localization', 'safety_gate', 'planner_mpc'} <= ids

                # 主动拉取 Cmd.GET_DIAGNOSTICS (101)
                ack = await _send_cmd(ws, Cmd.GET_DIAGNOSTICS, 'diag_1')
                assert ack['ok'] is True
                assert ack['data']['type'] == 'diagnostics'
                assert len(ack['data']['modules']) == 8

            # HTTP GET /api/v1/diagnostics (在线程池执行避免阻塞同进程事件循环)
            def _fetch_http():
                with urllib.request.urlopen(
                    f'http://127.0.0.1:{server.bound_port}/api/v1/diagnostics', timeout=2.0
                ) as resp:
                    return json.loads(resp.read().decode('utf-8'))

            body = await asyncio.to_thread(_fetch_http)
            assert body['type'] == 'diagnostics'
            assert body['overall'] == 'ok'
        finally:
            await server.stop()
            adp.close()

    asyncio.run(asyncio.wait_for(_run(), timeout=8.0))


def test_prior_track_skeleton_full_lifecycle(tmp_path):
    async def _run():
        store = MapStore(tmp_path, SliceConfig(resolution=0.1))
        sup = MockSupervisor()
        adp = MockAdapter(sup)
        disp = Dispatcher(store, sup, adp, GatewayConfig(maps_root=str(tmp_path)))
        server = GatewayServer(
            disp,
            host='127.0.0.1',
            port=0,
            status_hz=10.0,
            diagnostics_hz=0.5,
            map_interval_s=1.0,
        )
        await server.start()
        try:
            url = f'ws://127.0.0.1:{server.bound_port}'
            async with ws_connect(url) as ws:
                await _recv_until(ws, lambda m: m.get('type') == 'status', timeout=2.0)

                # 1. 建图并存图
                assert (await _send_cmd(ws, Cmd.START_MAPPING, 'm1'))['ok'] is True
                assert (await _send_cmd(ws, Cmd.RECORD_POINT, 'p1', {'name': 'A', 'x': 0.0, 'y': 0.0}))['ok'] is True
                assert (await _send_cmd(ws, Cmd.RECORD_POINT, 'p2', {'name': 'B', 'x': 2.0, 'y': 0.0}))['ok'] is True
                assert (await _send_cmd(ws, Cmd.SAVE_MAP, 's1', {'map_name': 'rail_map'}))['ok'] is True

                # 2. 写入模拟建图 keyframes.txt（环形走廊）并测试一键自动生成骨架
                kf_lines = ['# id time session x y z qx qy qz qw n']
                ring = [
                    (0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0),
                    (3.0, 1.0), (3.0, 2.0), (2.0, 2.0), (1.0, 2.0),
                    (0.0, 2.0), (0.0, 1.0), (0.1, 0.1),
                ]
                for i, (x, y) in enumerate(ring):
                    kf_lines.append(f'{i} {10.0 + i} 0 {x} {y} 0 0 0 0 1 100')
                (tmp_path / 'rail_map' / 'keyframes.txt').write_text('\n'.join(kf_lines) + '\n', encoding='utf-8')

                ack_auto = await _send_cmd(ws, Cmd.AUTO_GEN_TRACK, 'ag1', {'map_name': 'rail_map'})
                assert ack_auto['ok'] is True
                tr = ack_auto['data']['track']
                assert len(tr['nodes']) >= 6
                assert len(tr['edges']) >= len(tr['nodes'])  # 包含自动闭环缝合边

                # 3. 手动编辑保存骨架
                ack_save = await _send_cmd(ws, Cmd.SAVE_TRACK, 'sv1', {
                    'map_name': 'rail_map',
                    'nodes': [
                        {'id': 'a', 'x': 0.0, 'y': 0.0},
                        {'id': 'b', 'x': 2.0, 'y': 0.0},
                        {'id': 'c', 'x': 2.0, 'y': 2.0},
                    ],
                    'edges': [
                        {'u': 'a', 'v': 'b'},
                        {'u': 'b', 'v': 'c'},
                    ],
                    'corridor_half_width': 0.70,
                })
                assert ack_save['ok'] is True
                assert len(ack_save['data']['track']['nodes']) == 3
                assert ack_save['data']['track']['corridor_half_width'] == 0.7

                # 4. 启动导航，确认 map 帧携带轨道，并测试轨道模式开关
                ack_nav = await _send_cmd(ws, Cmd.START_NAV, 'n1', {'map_name': 'rail_map'})
                assert ack_nav['ok'] is True
                assert len(ack_nav['data']['map']['track']['edges']) == 2
                await _recv_until(
                    ws,
                    lambda m: m.get('type') == 'status' and m.get('state') == 'NAV_READY',
                    timeout=2.0,
                )

                ack_off = await _send_cmd(ws, Cmd.SET_TRACK_MODE, 'tm1', {'enabled': False})
                assert ack_off['ok'] is True and ack_off['data']['enabled'] is False
                st_off = (await _send_cmd(ws, Cmd.GET_STATUS, 'st1'))['data']
                assert st_off['track_mode'] is False

                ack_on = await _send_cmd(ws, Cmd.SET_TRACK_MODE, 'tm2', {'enabled': True})
                assert ack_on['ok'] is True and ack_on['data']['enabled'] is True

                # 5. 测试遥控/推车实时录轨并自动拼接进现有骨架
                adp.publish_initial_pose(2.0, 2.0, 0.0)
                ack_rec = await _send_cmd(ws, Cmd.START_TRACK_RECORD, 'r1')
                assert ack_rec['ok'] is True and ack_rec['data']['recording'] is True
                for px, py in [(2.5, 2.0), (3.2, 2.0), (4.0, 2.0)]:
                    adp.publish_initial_pose(px, py, 0.0)
                    disp.tick()
                ack_stop = await _send_cmd(ws, Cmd.STOP_TRACK_RECORD, 'r2', {'save': True, 'replace': False})
                assert ack_stop['ok'] is True and ack_stop['data']['saved'] is True
                merged = ack_stop['data']['track']
                assert len(merged['nodes']) >= 5
                assert len(merged['edges']) >= 4
        finally:
            await server.stop()
            adp.close()

    asyncio.run(asyncio.wait_for(_run(), timeout=8.0))

