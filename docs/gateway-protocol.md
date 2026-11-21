# Max Robot 通信协议与外部系统对接文档

> 适用模块：`ros_ws/src/remote/robot_remote`（`mobile_gateway`）  
> 传输层：**单端口 TCP `8765`**，同时承载 **RFC 6455 WebSocket（UTF-8 JSON 文本帧）** 与 **HTTP/1.1 JSON/OTA 接口**，原生支持**多客户端同时在线广播**（手机 App、外部 AI/语音拍照系统、监控端可同时接入，互不冲突）。

---

## 1. 连接方式与消息封装

- **WebSocket 地址**：`ws://<机器人IP>:8765`（同机部署可用 `ws://127.0.0.1:8765`）
- **HTTP 地址**：`http://<机器人IP>:8765`
- **最大单帧长度**：`65536` 字节（下行地图栅格采用 `zlib + base64` 压缩）

### 1.1 请求帧（客户端 → 机器人）

```json
{
  "cmd": 5002,
  "req_id": "req_001",
  "data": {
    "session_id": "int_a1b2c3d4",
    "status": "ok",
    "message": "photo_saved"
  }
}
```

- `cmd`：整数命令码（见第 2 节）。
- `req_id`：可选字符串，用于匹配对应 `ack`（`2001 TELEOP_VEL` 省略 `req_id` 时为静默高频摇杆流，不回 `ack`）。
- `data`：JSON 对象，无参数传 `{}`。

### 1.2 应答帧（机器人 → 请求方客户端）

```json
{
  "type": "ack",
  "cmd": 5002,
  "req_id": "req_001",
  "ok": true,
  "code": "OK",
  "msg": "",
  "data": {
    "accepted": true,
    "session_id": "int_a1b2c3d4",
    "state": "idle"
  }
}
```

### 1.3 状态帧（机器人 → 所有在线客户端，`4 Hz` 广播）

```json
{
  "type": "status",
  "state": "PATROLLING",
  "map_name": "floor_1",
  "pose": {"x": 1.25, "y": -3.40, "yaw": 0.52},
  "localized": true,
  "estopped": false,
  "task": {
    "kind": "patrol",
    "route_id": "route_01",
    "current_index": 2,
    "total": 8,
    "target_point_id": "pt_1107bea2",
    "target_name": "点3",
    "loop": true,
    "suspended_by_localization": false
  }
}
```

### 1.4 事件帧（机器人 → 所有在线客户端，状态变化即时广播）

```json
{
  "type": "event",
  "event": "interaction_ready",
  "session_id": "int_a1b2c3d4",
  "target_id": 11,
  "distance": 1.52,
  "timeout_s": 30.0
}
```

---

## 2. 完整命令码清单（`protocol.py` ↔ `protocol.dart` 强一致）

### 2.1 系统状态查询与建图（`100`, `1001–1006`）

| 命令码 | 名称 | `data` 参数 | 说明 |
|---:|---|---|---|
| `100` | `GET_STATUS` | `{}` | 立即获取当前状态快照 |
| `1001` | `START_MAPPING` | `{}` | 从 `IDLE` 启动在线建图会话 |
| `1002` | `RECORD_POINT` | `{name?, note?, is_home?, x?, y?, yaw?, map_name?}` | 录点（不传 `x/y` 则用当前位姿；传 `x/y` 支持地图直接点击标点） |
| `1003` | `DELETE_POINT` | `{point_id, map_name?}` | 删除指定点位 |
| `1004` | `SAVE_MAP` | `{map_name}` | 原子落盘 3D/2D 地图包并切回 `IDLE` |
| `1005` | `CANCEL_MAPPING` | `{}` | 取消建图并释放子进程 |
| `1006` | `SET_HOME` | `{point_id?, use_current_pose?, x?, y?, yaw?, map_name?}` | 设置返航点（Home） |

### 2.2 遥控（`2001`）

| 命令码 | 名称 | `data` 参数 | 说明 |
|---:|---|---|---|
| `2001` | `TELEOP_VEL` | `{vx, wz}` | 速度遥控（`300ms` 无续发自动归零；`IDLE/MAPPING/RELOCALIZING` 走直通 `/cmd_vel`） |

### 2.3 地图、路线与重定位管理（`3000–3007`）

| 命令码 | 名称 | `data` 参数 | 说明 |
|---:|---|---|---|
| `3000` | `LIST_MAPS` | `{}` | 查询板端所有地图包列表 |
| `3001` | `START_NAV` | `{map_name}` | 加载指定地图并启动定位与规控会话（进入 `RELOCALIZING`） |
| `3002` | `STOP_NAV` | `{}` | 关闭导航会话返回 `IDLE` |
| `3003` | `GET_MAP_DATA` | `{map_name?}` | 拉取栅格底图（`zlib+b64`）、点位、Home 与巡逻路线 |
| `3004` | `SAVE_ROUTE` | `{name, point_ids, loop?, route_id?, map_name?}` | 新增/修改巡逻路线 |
| `3005` | `DELETE_ROUTE` | `{route_id, map_name?}` | 删除巡逻路线 |
| `3006` | `DELETE_MAP` | `{map_name}` | 删除指定地图包（仅 `IDLE`） |
| `3007` | `SET_INITIAL_POSE` | `{x, y, yaw?}` | 下发人工 3D 重定位初值（板端自动由 `keyframes.txt` 匹配 `z`） |

### 2.4 导航与巡逻任务（`4001–4006`）

> 导航到点仅判断二维位置容差（`<= 0.22m`），**不做终点 yaw 对齐**；多点巡逻到达当前点后立刻无缝切入下一个目标点。

| 命令码 | 名称 | `data` 参数 | 说明 |
|---:|---|---|---|
| `4001` | `GOTO_POINT` | `{point_id}` 或 `{x, y, yaw?, name?}` | 单点导航（支持命名点或地图任意选点） |
| `4002` | `START_PATROL` | `{route_id?, point_ids?, loop?}` | 启动巡逻（巡逻中自动启用人脸识别 + 靠近打招呼 + 外部交互衔接） |
| `4003` | `PAUSE_PATROL` | `{}` | 暂停巡逻（允许摇杆接管，若正处外部交互态则自动取消并通知外部系统） |
| `4004` | `RESUME_PATROL` | `{}` | 从当前断点恢复巡逻 |
| `4005` | `STOP_TASK` | `{}` | 停止当前导航/巡逻/返航任务 |
| `4006` | `RETURN_HOME` | `{}` | 一键返航至 Home 点 |

### 2.5 外部「AI + 语音拍照」系统交互接口（`5001–5004`）

| 命令码 | 名称 | `data` 参数 | 返回 `data` | 说明 |
|---:|---|---|---|---|
| `5001` | `INTERACTION_HEARTBEAT` | `{session_id?, extend_s?}` | `{accepted, session_id, state, remaining_timeout_s}` | **续期心跳**：外部 AI 对话/拍照尚未结束时续期等待窗口（默认 `30s`，可传 `5~300s`），防止超时自动开走 |
| `5002` | `INTERACTION_DONE` | `{session_id?, status?, message?}` | `{accepted, session_id, state}` | **通知交互完成**：机器人立即把 LED 切回待机蓝眼睛，并自动恢复巡逻前往原定下一个巡逻点 |
| `5003` | `SET_LED` | `{mode: "text"\|"eyes", text?, color?: [r,g,b]}` | `{mode, text?, color?}` | 动态修改 LED 软屏文字（如 `"请看镜头"` / `"拍照成功"`）或切回蓝眼睛 |
| `5004` | `GET_INTERACTION_STATUS` | `{}` | `{enabled, state, session_id, target_id, distance, remaining_timeout_s, wait_for_external}` | 查询当前遇人交互会话状态 |

### 2.6 软件急停（`9001–9002`）

| 命令码 | 名称 | `data` 参数 | 说明 |
|---:|---|---|---|
| `9001` | `ESTOP` | `{}` | 最高优先级软件急停（立即刹停底盘、终止任务并取消外部交互会话） |
| `9002` | `ESTOP_RELEASE` | `{}` | 解除软件急停 |

---

## 3. 同端口 HTTP/1.1 接口（`http://<机器人IP>:8765`）

对于不想维护 WebSocket 长连接的外部模块，可直接通过同端口 HTTP 完成外部交互控制：

| 方法与路径 | 请求体 JSON | 等价 WS 命令 | 说明 |
|---|---|---|---|
| `GET /api/v1/interaction/status` | 无 | `5004` | 查询当前交互会话与 `session_id` |
| `POST /api/v1/interaction/heartbeat` | `{"session_id":"int_xxx","extend_s":30}` | `5001` | 续期等待超时 |
| `POST /api/v1/interaction/done` | `{"session_id":"int_xxx","status":"ok","message":"done"}` | `5002` | 通知完成并让机器人恢复巡逻 |
| `POST /api/v1/led` | `{"mode":"text","text":"3 2 1","color":[0,255,128]}` | `5003` | 更新 LED 文字或 `{"mode":"eyes"}` |
| `GET /app/version` | 无 | — | 查询手机端 APK OTA 版本 |
| `GET /app/Max_robot.apk` | 无 | — | 下载最新手机端 APK |

`curl` 快速示例：

```bash
# 查询当前是否有待接管的打招呼会话
curl -s http://192.168.1.130:8765/api/v1/interaction/status

# 外部 AI/拍照期间更新 LED 提示
curl -s -X POST http://192.168.1.130:8765/api/v1/led \
  -H 'Content-Type: application/json' \
  -d '{"mode":"text","text":"smile!","color":[255,200,0]}'

# 对话/拍照进行中续期 30 秒
curl -s -X POST http://192.168.1.130:8765/api/v1/interaction/heartbeat \
  -H 'Content-Type: application/json' \
  -d '{"session_id":"int_a1b2c3d4","extend_s":30}'

# 拍照完成后通知机器人恢复巡逻
curl -s -X POST http://192.168.1.130:8765/api/v1/interaction/done \
  -H 'Content-Type: application/json' \
  -d '{"session_id":"int_a1b2c3d4","status":"ok","message":"photo_saved"}'
```

---

## 4. 服务端广播事件总览（`type == "event"`）

| `event` 名称 | 关键字段 | 触发时机 |
|---|---|---|
| `state_changed` | `prev`, `state` | 9 状态机切换 |
| `point_arrived` | `point_id`, `point_name`, `index?`, `total?` | 单点/巡逻到达目标点 |
| `patrol_completed` | `route_id` | 非循环巡逻全部完成 |
| `home_arrived` | `point_id`, `point_name` | 返航到达 Home |
| `nav_failed` | `mode`, `point_id`, `point_name`, `reason` | 导航失败（如持续封死超时） |
| `localization_lost` / `localization_recovered` | `task` | 3D 定位丢失暂停 / 恢复自动续跑 |
| `data_synced` | `map_name`, `reason` | 多设备同步：地图/点位/Home/路线变更 |
| `greeting_changed` | `state`, `session_id`, `target_id?`, `distance?` | 内部靠近/打招呼状态变化 |
| **`interaction_ready`** | **`session_id`, `target_id`, `distance`, `timeout_s`** | **机器人已停在人前并完成打招呼，请外部 AI/语音拍照系统接管** |
| **`interaction_finished`** | **`session_id`, `status`, `reason`, `resumed`** | **外部交互正常结束或超时结束，机器人恢复巡逻** |
| **`interaction_canceled`** | **`session_id`, `reason`** | **被急停/人工暂停/停止任务/丢定位强制打断，外部系统应立即终止当前流程** |
| `estop_changed` | `estopped` | 软件急停触发/解除 |
| `process_crashed` | `group`, `returncode` | 建图或导航子进程异常退出 |

---

## 5. 双系统交互时序（巡逻 → 识别靠近 → 打招呼 → 外部 AI/语音拍照 → 续跑巡逻）

```mermaid
sequenceDiagram
    participant Robot as 机器人 (mobile_gateway + planner_mpc)
    participant AI as 外部 AI + 语音拍照系统

    Note over Robot: 巡逻中，3D动态点云+BPU相机识别到人脸
    Robot->>Robot: 暂停巡逻 → 走至人前 1.5m 刹停
    Robot->>Robot: LED 显示 "hello i am max" + 播报 greet_zh.wav
    Robot-->>AI: event: interaction_ready {session_id, distance, timeout_s: 30}
    Note over Robot: 进入 waiting_external（底盘零速锁定）

    AI->>Robot: cmd 5003 SET_LED {mode:"text", text:"listening"}
    loop 对话/拍照进行中（每 10~15s 续期一次）
        AI->>Robot: cmd 5001 INTERACTION_HEARTBEAT {session_id, extend_s: 30}
        Robot-->>AI: ack {ok: true, remaining_timeout_s: 30.0}
    end

    AI->>Robot: cmd 5003 SET_LED {mode:"text", text:"3 2 1"}
    Note over AI: 完成语音交互与拍照上传
    AI->>Robot: cmd 5002 INTERACTION_DONE {session_id, status:"ok"}
    Robot-->>AI: ack {ok: true, state:"idle"}
    Robot->>Robot: LED 切回待机蓝眼睛 + 自动继续原巡逻路线
    Robot-->>AI: event: interaction_finished {session_id, status:"ok", resumed:true}
```

### 错误码枚举（`ErrCode`）

`OK`、`BAD_REQUEST`、`UNKNOWN_CMD`、`INVALID_STATE`、`NOT_FOUND`、`POSE_UNAVAILABLE`、`HOME_NOT_SET`、`LOCALIZATION_LOST`、`SAVE_FAILED`、`ESTOPPED`、`INTERNAL_ERROR`。

---

## 6. 对方系统参考代码

仓库内已提供零第三方依赖、可直接运行的 Python 参考客户端：
- [examples/external_ai_photo_client.py](../examples/external_ai_photo_client.py)
  ```bash
  python3 examples/external_ai_photo_client.py --host 192.168.1.130 --port 8765
  ```
