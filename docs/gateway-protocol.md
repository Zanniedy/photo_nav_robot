# Max Robot ↔ 系统交互协议

本文档**仅描述机器人与外部「AI + 语音拍照」系统之间的交互接口**

- 传输协议：**WebSocket** 或 **HTTP/1.1 JSON**
- 服务地址：`ws://<robot_ip>:8765` / `http://<robot_ip>:8765`（同端口并存，支持多客户端同时接入）
- 编码格式：UTF-8 JSON 文本帧

---

## 1. 交互流程总览

```text
机器人巡逻中发现访客
  ├─ 导航靠近至 ~1.5m 停稳，点亮 LED("hello i am max") + 播报中文欢迎语
  ├─ 通过 WebSocket 推送事件：{"type": "event", "event": "interaction_ready", "session_id": "..."}
  │
  ▼ [机器人进入 waiting_external 原地等待，默认最长 45s，支持续期]
AI 语音拍照系统接管交互
  ├─ 全程保持常驻心跳：每 5s 发送 5001 心跳帧（防断线脱机 + 自动续期交互会话）
  ├─ （可选）发送 5003 更新机器人 LED 屏文字或恢复蓝眼
  ├─ 完成对话/拍照后，发送 5002 通知机器人互动结束
  │
  ▼
机器人恢复蓝眼 LED + 广播 interaction_finished + 自动恢复巡逻
```

> 若期间机器人触发急停、人工切入或停止任务，机器人会立刻推送 `interaction_canceled`，AI 系统收到后应立即结束当前会话并停止占用。

---

## 2. 帧格式约定

- **请求（AI 系统 → 机器人）**：
  ```json
  {"cmd": 5001, "req_id": "hb_001", "data": {}}
  ```
- **响应（机器人 → AI 系统）**：
  ```json
  {"type": "ack", "cmd": 5001, "req_id": "hb_001", "ok": true, "code": "OK", "data": {}}
  ```
- **事件推送（机器人 → AI 系统，无需请求）**：
  ```json
  {"type": "event", "event": "interaction_ready", "session_id": "int_1a2b3c4d", "...": "..."}
  ```

---

## 3. 常驻心跳保活（防脱机，必接）

为防止局域网路由器/NAT/休眠导致长连接静默断开，AI 系统建立 WebSocket 连接后应**持续每 5 秒发送一次 `5001` 心跳帧**（无论当前是否处于互动状态）：

- **空闲待机期**（不传 `session_id`）：
  ```json
  {"cmd": 5001, "req_id": "hb_1", "data": {}}
  ```
  响应（`ok: true`）：
  ```json
  {
    "type": "ack", "cmd": 5001, "req_id": "hb_1", "ok": true, "code": "OK",
    "data": {"alive": true, "accepted": false, "interaction_state": "idle", "session_id": null, "remaining_timeout_s": 0.0}
  }
  ```
- **互动接管期**（传当前 `session_id` 和 `extend_s`，或直接传 `{}`）：
  ```json
  {"cmd": 5001, "req_id": "hb_2", "data": {"session_id": "int_1a2b3c4d", "extend_s": 30.0}}
  ```
  响应（`ok: true`，自动将机器人原地等待超时延长 `extend_s` 秒）：
  ```json
  {
    "type": "ack", "cmd": 5001, "req_id": "hb_2", "ok": true, "code": "OK",
    "data": {"alive": true, "accepted": true, "interaction_state": "waiting_external", "session_id": "int_1a2b3c4d", "remaining_timeout_s": 30.0}
  }
  ```
- **断线判定与重连建议**：若连续 **15 秒**未收到 `5001` 的 `ack` 响应（或底层断开），客户端主动关闭并每隔 2 秒自动重连；重连后先发一次 `5004` 查询当前是否正处于待接管会话。
- 网关同时支持 RFC 6455 标准 `Ping (0x9)` / `Pong (0xA)` 控制帧。

---

## 4. 机器人推送事件（WebSocket）

| `event` | 触发时机 | 关键字段 |
|---|---|---|
| `interaction_ready` | 机器人靠近人、打完招呼并停稳，移交外部系统接管 | `session_id`, `timeout_s`, `person: {x, y, dist}`, `robot_pose: {x, y, yaw}` |
| `interaction_canceled` | 急停 / 人工接管 / 停止巡逻导致强制中断 | `session_id`, `reason` |
| `interaction_finished` | 外部通知完成或等待超时，机器人恢复巡逻 | `session_id`, `reason` (`external_done` / `external_timeout`), `status` |

`interaction_ready` 示例：
```json
{
  "type": "event",
  "event": "interaction_ready",
  "session_id": "int_1a2b3c4d",
  "timeout_s": 45.0,
  "person": {"x": 2.35, "y": -0.40, "dist": 1.48},
  "robot_pose": {"x": 0.90, "y": -0.35, "yaw": -0.03}
}
```

---

## 5. AI 系统调用命令（WebSocket）

| `cmd` | 名称 | 请求 `data` | 说明 |
|---|---|---|---|
| `5001` | `INTERACTION_HEARTBEAT` | `{}` 或 `{"session_id": "...", "extend_s": 30.0}` | 常驻保活心跳；互动期间同步续期，防超时离开 |
| `5002` | `INTERACTION_DONE` | `{"session_id": "...", "status": "ok", "message": "photo_saved"}` | 互动/拍照完成，通知机器人恢复蓝眼并继续巡逻 |
| `5003` | `SET_LED` | `{"mode": "text", "text": "3 2 1", "color": [255, 210, 0]}` 或 `{"mode": "eyes"}` | 控制机器人面部 LED 屏显示文字或恢复蓝眼表情 |
| `5004` | `GET_INTERACTION_STATUS` | `{}` | 查询当前交互状态（重连同步或排查用） |

常见错误码：`OK`、`BAD_REQUEST`、`INVALID_STATE`（`session_id` 不匹配或当前无活动会话）。

---

## 6. HTTP 等价接口（备选）

若外部系统更偏好 HTTP 轮询而非 WebSocket：

| 方法与路径 | 请求体 | 等价命令 |
|---|---|---|
| `GET /api/v1/interaction/status` | — | `5004` |
| `POST /api/v1/interaction/heartbeat` | `{"session_id": "...", "extend_s": 30.0}`（空闲保活可传 `{}`） | `5001` |
| `POST /api/v1/interaction/done` | `{"session_id": "...", "status": "ok", "message": "photo_saved"}` | `5002` |
| `POST /api/v1/led` | `{"mode": "text", "text": "smile", "color": [0, 255, 160]}` | `5003` |

---

## 7. 参考客户端

仓库内已提供零依赖、带 **5 秒常驻心跳 + 超时自动重连** 的 Python 示例代码：

```bash
python3 examples/external_ai_photo_client.py --host 192.168.1.130 --port 8765
```
