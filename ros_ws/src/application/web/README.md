# MAX_NAV_ROBOT Web UI

浏览器版的 rviz2 + 进程管理：看机器人状态、建图、导航到点/航点、设初始位姿、遥控、跑 ros2 命令。
跑在机器人上，局域网任意机器打开 `http://<robot-ip>:8000`，用 `config.yaml` 里的账号登录。

## 部署（机器人上，一次）

```bash
sudo apt install ros-humble-rosbridge-server ros-humble-slam-toolbox ros-humble-nav2-bringup
pip install -r ~/max_robot/ros_ws/src/application/web/backend/requirements.txt
```

前端已构建到 `backend/static/`。改了前端后在开发机上 `cd frontend && npm install && npm run build`，再 rsync。

## 启动

```bash
~/max_robot/ros_ws/src/application/web/start.sh     # 一键：后端 → rosbridge → 底盘 → (默认地图)导航
```

开机自启：

systemd 用户服务 `max_nav_robot.service`（开 linger，开机不用登录就起），装好后 `redeploy.sh` 自动改走 `systemctl --user`：

```bash
bash ~/max_robot/ros_ws/src/application/web/install_service.sh --now   # 装 + 马上起；改了 .service 要重跑
systemctl --user status max_nav_robot                      # 状态；日志仍在 /tmp/max_ui.log
systemctl --user restart max_nav_robot                     # 或 redeploy.sh（会清 FastDDS 共享内存）
bash ~/max_robot/ros_ws/src/application/web/install_service.sh --remove
```

崩了 5s 后自动重启；`systemctl --user stop` 停不干净时 45s 后整组 SIGKILL。

## 配置 `backend/config.yaml`

| 字段 | 说明 |
|---|---|
| `auth.username / password` | 登录账号，**部署前改密码**；password 置空则关闭登录 |
| `map_dirs` | 地图搜索目录，递归 3 层找 map_server 格式 yaml；新建地图存到第一个 |
| `autostart` | 后端启动时拉起的进程，默认 `[rosbridge, base]` |
| `state_file` | 默认地图、各地图初始位姿，网页上改动写回这里 |
| `processes` | 各进程的启动命令 |

## 用法

- **建图**：顶栏「建图」→ 遥控走一圈 → 控制页填名字保存
- **建图时记录点位**：建图中把车开到要去的地方，控制页「📌 记录当前位置」（可填点名，空 = 点1、点2…）记下当前位姿；保存地图时这些点并进该地图的点位（同名覆盖坐标）。记录的点存在后端，重启不丢，下一次「建图」才清空，所以同一次建图可以多次保存
- **导航**：顶栏选地图点「导航」，或控制页地图列表点「导航/切换」（导航中热切换，不重启 nav2）
- **默认地图 ★**：设了以后后端启动会自动进导航
- **初始位姿**：地图上「📍 初始位姿」拖拽，或控制页输入坐标发送；「保存为该地图初始位姿」后，下次进导航自动发送
- **导航目标**：「🎯 导航目标」点一下/拖朝向；或输坐标；多个航点用「➕ 航点」后执行
- **绘图标注**：地图上方「✏️ 绘图」选形状（直线/箭头/折线/多边形/矩形/圆/手绘/文字）。折线、多边形单击加点，双击或回车结束；「⬚ 选择」拖动移动、Delete 删除、Ctrl+Z 撤销；「🧽 擦除」点击删除。自动保存，按地图分开存
- **点位**：「📌 标点」在地图上点/拖朝向后命名，或在「标注」页输入坐标添加；可搜索、编辑、排序、删除，点 🎯 导航过去，多选后依次导航
- **重启**：状态页每个进程有重启/停止按钮
- **命令**：常用检查一键执行；也可输入 `ros2 topic|node|service|param|action|interface|lifecycle|pkg|doctor ...`（不开放 run/launch）

视图：滚轮缩放，右键/中键拖动平移，空格急停，可勾选键盘 WASD 遥控。

## 点位接口（给其他程序用）

存储：`annotations_dir/<地图名>_<hash>.json`，网页和 ROS 节点共用。`map` 留空 = 当前导航地图。

ROS（`points` 进程，需先编译 `robot_interfaces`）：

```bash
ros2 service call /points/list   robot_interfaces/srv/ListPoints  "{query: ''}"
ros2 service call /points/get    robot_interfaces/srv/GetPoint    "{name: 门口}"
ros2 service call /points/set    robot_interfaces/srv/SetPoint    "{point: {name: 门口, x: 1.0, y: 2.0, yaw: 0.0}}"
ros2 service call /points/delete robot_interfaces/srv/DeletePoint "{name: 门口}"
ros2 service call /points/goto   robot_interfaces/srv/GotoPoint   "{names: [门口, 厨房]}"   # 1 个点 NavigateToPose，多个 FollowWaypoints
```

建图时记录点（REST，需登录 cookie，只能在建图模式下记）：`POST /api/mapping/points {"name": "门口", "note": ""}`（name 可空，坐标取当前 TF map→base_footprint）、`GET /api/mapping/points`、`DELETE /api/mapping/points/{id或名字}`；`POST /api/mapping/save` 的返回多了 `points`（合并的点数）、`points_error`

REST（需登录 cookie）：`GET /api/points?q=`、`GET /api/points/{名字或id}`、`POST /api/points`、`PATCH /api/points/{key}`、`DELETE /api/points/{key}`、`POST /api/points_goto {"names": [...]}`

## 安全

- 网页、REST、rosbridge 都要登录。rosbridge 只监听 127.0.0.1，浏览器经后端 `/ros` 代理访问
- 会话 cookie 签名密钥每次启动随机生成，后端重启需重新登录
- 走的是明文 HTTP，只适合在可信内网使用；不要把 8000 端口映射到公网

## 开发

```bash
cd frontend && npm install
ROBOT=192.168.10.42 npm run dev      # http://localhost:5173，/api 和 /ros 代理到机器人
```
