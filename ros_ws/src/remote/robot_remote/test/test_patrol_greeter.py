from robot_remote.patrol_greeter import GreetConfig, PatrolGreeter


class _FakeAdapter:
    def __init__(self):
        self.pose = (0.0, 0.0, 0.0)
        self.person_state = None
        self.goals = []
        self.canceled = 0
        self.led_texts = []
        self.led_eyes = 0
        self.gated_cmds = []

    def get_pose(self):
        return self.pose

    def get_person_state(self):
        return self.person_state

    def send_goal(self, x, y, yaw, on_done):
        self.goals.append((x, y, yaw, on_done))

    def cancel_goal(self):
        self.canceled += 1

    def publish_gated_cmd_vel(self, vx, wz):
        self.gated_cmds.append((vx, wz))

    def publish_led_text(self, text):
        self.led_texts.append(text)

    def publish_led_eyes(self):
        self.led_eyes += 1


class _FakeRunner:
    def __init__(self):
        self.paused = 0
        self.resumed = 0

    def pause(self):
        self.paused += 1

    def resume(self):
        self.resumed += 1


class _FakeVoice:
    def __init__(self):
        self.played = []
        self.stopped = 0

    def play(self, key):
        self.played.append(key)
        return True

    def stop(self):
        self.stopped += 1


def test_patrol_greeter_external_ai_handshake_heartbeat_and_done():
    now = [10.0]
    adapter = _FakeAdapter()
    runner = _FakeRunner()
    voice = _FakeVoice()
    events = []
    cfg = GreetConfig(
        detect_distance=4.5,
        greet_distance=2.0,
        approach_distance=1.5,
        wait_for_external=True,
        external_timeout_s=30.0,
        cooldown_s=4.0,
    )
    greeter = PatrolGreeter(
        adapter,
        runner,
        cfg=cfg,
        on_event=lambda e, p: events.append((e, p)),
        clock=lambda: now[0],
        voice=voice,
    )

    # 1. 非巡逻状态不触发
    adapter.person_state = (10.0, {'tracks': [{'id': 7, 'x': 3.0, 'y': 0.0, 'face_age': 0.2}]})
    greeter.tick(patrol_active=False, nav_ready=True)
    assert greeter.state == 'idle'

    # 2. 巡逻中 3.0m 处看到人脸 -> 暂停巡逻并发送人前 1.5m 目标
    greeter.tick(patrol_active=True, nav_ready=True)
    assert greeter.state == 'approaching'
    assert runner.paused == 1
    assert len(adapter.goals) == 1

    # 3. 靠近至 1.8m <= greet_distance -> 刹停、发 LED、播语音、进入 waiting_external 并广播 interaction_ready
    now[0] = 14.0
    adapter.pose = (1.2, 0.0, 0.0)
    adapter.person_state = (14.0, {'tracks': [{'id': 7, 'x': 3.0, 'y': 0.0, 'face_age': 0.5}]})
    greeter.tick(patrol_active=False, nav_ready=True)
    assert greeter.state == 'waiting_external'
    sid = greeter.session_id
    assert sid is not None and sid.startswith('int_')
    assert len(adapter.led_texts) == 1
    assert voice.played == ['greet']
    assert any(ev == 'interaction_ready' and p['session_id'] == sid for ev, p in events)

    # 4. 外部 AI/语音拍照系统发 5001 续期心跳，超时自动延后
    now[0] = 40.0
    hb = greeter.heartbeat_external(session_id=sid, extend_s=25.0)
    assert hb['accepted'] is True
    now[0] = 55.0
    greeter.tick(patrol_active=False, nav_ready=True)
    assert greeter.state == 'waiting_external'  # 仍在等待中，未提前开走

    # 5. 错误 session_id 被拒绝
    bad = greeter.complete_external(session_id='int_wrong')
    assert bad['accepted'] is False
    assert greeter.state == 'waiting_external'

    # 6. 外部系统发 5002 INTERACTION_DONE -> 恢复蓝眼睛、广播 interaction_finished 并立即恢复巡逻
    done = greeter.complete_external(session_id=sid, status='ok', message='photo_saved')
    assert done['accepted'] is True
    assert greeter.state == 'idle'
    assert adapter.led_eyes == 1
    assert runner.resumed == 1
    assert any(ev == 'interaction_finished' and p['session_id'] == sid and p['status'] == 'ok' for ev, p in events)

    # 7. 同一人 #7 冷却过后也不会重复打招呼
    now[0] = 70.0
    adapter.person_state = (70.0, {'tracks': [{'id': 7, 'x': 2.5, 'y': 0.0, 'face_age': 0.1}]})
    greeter.tick(patrol_active=True, nav_ready=True)
    assert greeter.state == 'idle'


def test_patrol_greeter_timeout_and_cancel_emits_interaction_events():
    now = [5.0]
    adapter = _FakeAdapter()
    runner = _FakeRunner()
    voice = _FakeVoice()
    events = []
    cfg = GreetConfig(wait_for_external=True, external_timeout_s=20.0)
    greeter = PatrolGreeter(
        adapter,
        runner,
        cfg=cfg,
        on_event=lambda e, p: events.append((e, p)),
        clock=lambda: now[0],
        voice=voice,
    )

    # 1.6m 近距离直接打招呼并进入 waiting_external
    adapter.person_state = (5.0, {'tracks': [{'id': 9, 'x': 1.6, 'y': 0.0, 'face_age': 0.3}]})
    greeter.tick(patrol_active=True, nav_ready=True)
    assert greeter.state == 'waiting_external'
    sid = greeter.session_id

    # 用户主动取消 -> 广播 interaction_canceled，不恢复巡逻
    greeter.cancel('user_stop', resume_patrol=False)
    assert greeter.state == 'idle'
    assert voice.stopped == 1
    assert adapter.led_eyes == 1
    assert runner.resumed == 0
    assert any(ev == 'interaction_canceled' and p['session_id'] == sid for ev, p in events)

    # 新人 #10 无人接管 -> 超时 20s 自动兜底恢复巡逻
    now[0] = 20.0
    adapter.person_state = (20.0, {'tracks': [{'id': 10, 'x': 1.5, 'y': 0.0, 'face_age': 0.1}]})
    greeter.tick(patrol_active=True, nav_ready=True)
    assert greeter.state == 'waiting_external'
    now[0] = 41.0
    greeter.tick(patrol_active=False, nav_ready=True)
    assert greeter.state == 'idle'
    assert runner.resumed == 1
    assert any(ev == 'interaction_finished' and p['status'] == 'timeout' for ev, p in events)
