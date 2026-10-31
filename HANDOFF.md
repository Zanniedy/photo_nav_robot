# 交接文档（2026-11-01 更新）

平面移动机器人：2D 激光（思岚 C1）+ 底盘 MCU（串口上报 yaw + 原始 IMU）+ 朝天 USB 相机（自研 VIO），无轮速计。驱动轮在前，原地转绕前轴（≈雷达正下方）。
链路：`robot_bridge` → `lio_slam_node`（帧间 ICP）→ `lio_ekf_node` → slam_toolbox 建图 / map_localizer + Nav2（MPPI）导航，外加网页控制台 **MAX_NAV_ROBOT**（`ros_ws/src/web`）。
并行在跑、还没进导航：`fg_odom_node`（lio + 陀螺，2D 因子图）、`robot_vio/vio_node`（相机 + IMU + lio 紧耦合因子图，见 11-01 第二节）

- git 根：`/home/lsy/cs_project/robot`，远端 `github.com/Zanniedy/photo_nav_robot`（main；10-26 的工作在 `stage1-voice`）
- 实机：**现在统一走有线** `sunrise@192.168.10.42`（本机有线口 192.168.10.88）。无线备用：手机热点「罗莳远」（DHCP，10-26 是 10.43.231.227，会变），用 `ROBOT=sunrise@<ip> bash rsync.sh`；以后打算走公网转发。ARM64，代码在 `~/max_robot/ros_ws`，地图在 `~/max_robot/maps`
- 同步：`bash rsync.sh`（本机执行）；**编译 + 重启用 `web/redeploy.sh [包...]`**（机器人上，ssh 里 `setsid nohup bash ~/max_robot/ros_ws/src/web/redeploy.sh robot_nav > ~/max_robot/redeploy.log 2>&1 < /dev/null &`），它会停干净、`-j4` 编译、清 FastDDS 共享内存再起后端。不要前台编译（10-26 网线松过、板子过载重启过）

## 一览（10-27 14:10）

| 模块 | 状态 |
|---|---|
| EKF yaw 参考系修复（`lio_ekf.hpp`） | 已上机器人，静止 yaw 波动 2.3°→0.01° |
| lio：关键帧 kd-tree 缓存、单线程 OpenMP、只处理最新帧、动态点过滤 | 已上机器人，lio 95%→9% CPU、odom 延迟 0.12s |
| map_localizer：动态点过滤、丢失→从当前位置外扩重定位、`/localizer/state` | 已上机器人；**丢失恢复没实测**（现场内点率 0.42~0.58，阈值已放宽） |
| 任务总状态机 `mission.py`（巡逻/丢失/恢复/人脸/等待，每 3s 打印）+ 网页「任务」页签 | 已上机器人 |
| 巡逻遇人 `greeter.py`：看到人脸 → 走向人 → ≤2m 打招呼（LED + 语音）→ 继续巡逻 | **23:15 实测流程走通**（2.4m 看到 → 1.9m 打招呼 → 8s 后继续巡逻）；当时 LED、语音没出来，原因已修（见 10-26 23:20 一节），**修完没再实测** |
| 蓝牙 LED `led_display`（眼睛动画、`/led/eyes`） | 已上机器人，开机自启，连上显示眼睛 |
| 语音 piper 预合成 wav（`voice.py`，英文） | 已上机器人，USB 声卡 HECATE G1200 |
| 人员跟踪 + 人脸 YuNet + 网页检测框 | 已上机器人，开机自启；**相机改 640x480 后要重新标定**，现在按 70° 视场估内参，人的方位不准 |
| 相机-雷达外参标定（只标 yaw） | 已上机器人，**没实测** |
| 导航降速（0.18m/s、0.5rad/s、控制 5Hz）、bt_navigator 超时 1000ms | 已上机器人，**没在导航里实测** |
| 亚博 Speech_Lib 离线命令词模块 | 不用于播报；以后可能用来听唤醒词 |
| 后端开机自启（systemd 用户服务） | 10-27 已装，没登录重启验证过 |
| 每人打一次招呼（轨迹 id 去重）、打完等待 10s、丢失滴滴 + 原地转、localizer 重定位确认修复 | 10-27 已上机器人编译，**没实测** |
| 云（ECS + EMQX） | 没动 |

需求（10-25 飞书「Max_robot」）：STAGE1 巡航识别到人脸后固定语音播报；STAGE2 识别到人脸后蓝牙 LED 软屏显示文字；STAGE3 识别到人脸后发信号给 AI 端交互。10-26 细化：**巡逻中看到人脸 → 搜索（走向人）→ 距离 ≤2m（靠激光+跟踪，近处人脸拍不全）→ LED `hello i am max` + 语音 → 回到眼睛、继续巡逻**。10-26 的代码都在分支 `stage1-voice`（`6d15bd9 大提交` + 之后的提交）。

接下来按顺序：
-4. **导航改用 VIO 融合结果**（用户 11-01 定的方向）：`vio_node` 发 TF `lio_odom→base_footprint` + Nav2 odom，参数切换、EKF 留着回退。之前要先走一段有回访的路线（矩形回到起点）验证闭合误差和局部回环
-3. 原地转时 lio 和 VIO 的车体平移对不上（lio 偏离 0.97m、VIO 0.39m，按「驱动轮在前、base_link 在前轴后 0.25m」应该 0.5m）：量 IMU（底盘主板）位置、确认 base_link 到底在哪
-2. 人多时 lio 退化（用户反馈）：见 11-01 第一节最后
-1. 10-30 bridge 新协议、`/robot/imu`、`/imu_odom` 已在实车跑过（10-31 冒烟测试 lio/ekf 正常）
0. **先查 10-27 14:10 的异常**（见 10-27 一节「部署后」）：base 没起来、后端有 RCLError，之后机器人掉线
1. 重新标定相机（640x480，网页相机窗口「标定」），再做相机-雷达外参标定（「人员跟随 → 相机-雷达外参」）
2. 巡逻遇人复测：看打招呼时屏和语音有没有出来；音量 `config.yaml` 的 `voice.volume`
3. 导航（降速后）和定位丢失恢复实测：「任务」页签看 丢失 → 恢复 → 巡逻；后端日志看 `外扩搜索：...`
4. 剩下的 CPU 大头：rosbridge（网页开着 ~100%，网页 `/tf` 订阅没节流）、person_tracker ~80%
5. 机器人时间：没 RTC、NTP 没生效，重启后回到 2000-01-01（10-26 用 `sudo date -s` 手动设过）。后端开机自启：10-27 已装（见 10-27 一节）
6. 跑 v3 模型转换（Softmax 放 BPU），目标 50ms/帧；实际环境拍照重新校准正式版模型

## 2026-11-01：自研 VIO `robot_vio`（朝天相机 + 底盘 IMU + lio 紧耦合因子图）

微空 MicoVIO 已拆掉（`robot_bridge` 里的 vio_node / micolink 删了，`fg_odom` 的 `use_vio` 默认关）。下面那节 10-31 的 MicoVIO 记录只留作参考。

### 硬件、标定
- 相机：RYS USB Camera（Realtek `0bda:1376`），by-id `/dev/v4l/by-id/usb-RYS_USB_Camera_200901010001-video-index0`，MJPG 640x480 最高 60fps（现在用 30），**没有增益**，曝光自动（`auto_exposure=3`），`exposure_dynamic_framerate=0`（不然暗了掉帧）。装在人脸相机旁边、镜头朝天，天花板在相机上方约 1.7m（格栅吊顶，横条边缘多，真角点少）
- 内参：本机 `calibrate.py` 标的，RMS 0.26px，fx=fy=712.3，cx 339.4 cy 232.8，k1 −0.059 k2 0.145，**文件 `~/max_robot/calib/vio_camera_info.yaml`（本机、机器人都有，不在 git）**
- 外参 `cam_rpy_deg [-3.2, -3.2, 93.0]`、`cam_xyz [0.25, 0, 0.62]`（imu_link = base_link 系）：
  - roll/pitch：`scripts/cam_imu_calib.py`（原地左右转，画面角速度拟合 vs 陀螺 Kabsch）→ 光轴偏离竖直 4.5°
  - yaw：`scripts/extrinsic_check.py`（run2 直走段，ekf 位姿当真值三角化，网格搜索）→ 93°，重投影 8px。`cam_mount.py` 光流估的 76.5° 被旋转带偏（25px），别用
  - xyz 是按「挨着人脸相机」填的，没量
- **相机比 IMU 晚 ~100ms**（`cam_imu_calib.py` 互相关 0.933，`cam_latency: 0.10`）。原来估的 30ms 时，车一动三角化重投影 70~150px、一个地标都进不了图

### 代码 `ros_ws/src/robot_vio`
- `src/frontend.hpp`：KLT 金字塔 + 往返检查 + 基础矩阵 RANSAC（去畸变像素）+ 网格补点，只要结构张量 λmin/λmax ≥ 0.15 的角点（格栅横条边缘点不要），点数掉到 80% 才补。原型 `robot_vio/scripts/frontend_proto.py`
- `src/estimator.hpp`：GTSAM `IncrementalFixedLagSmoother`（lag 6s）。每关键帧 X(Pose3 T_W_imu)/V/B，地标 L(Point3) 显式进图：
  - IMU：CombinedImuFactor；开机静止 1s 标陀螺零偏、调平
  - 视觉：GenericProjectionFactor（Huber，1.5px），地标 ≥3 个关键帧、视差角 ≥1.5°、重投影 ≤3px 才进图
  - lio：相邻关键帧间 `/lio_odom` 平面相对运动（x y yaw，前一帧 yaw 系），晚到的先挂着等；被拒帧区间平移 σ=1m；**不加 Huber**（σ 只有 1cm，加了加速度计一漂 lio 就被压没）
  - 平面软约束（z、roll/pitch 不变、v_z=0）、ZUPT（`/imu_odom/still`）
  - 局部回环 `src/loop_closure.hpp`：滑出 lag 前的关键帧（地标世界坐标 + ORB 描述子）进库；新关键帧在 2m 内、20s 以前的库帧里 ORB 匹配 + PnP，高度 / 倾角 / 修正量检查 + 连续两次一致 → 当前关键帧加 x/y/yaw 约束。初始化后 5s 内不进库
  - 第一版是「每关键帧整窗重建 + 最老帧固定先验」：合成绕圈 10m 漂 1.5m、板子上 470ms/次，已换掉
- `src/vio_node.cpp`：自己开相机（V4L2）、订阅 `/robot/imu` `/lio_odom` `/imu_odom/still`（回调只进队列，处理线程里喂估计器），发 `/vio_odom`（child `imu_link`，**不发 TF**）、`/vio/state`（JSON 1Hz：帧率、点数、地标、各类因子数、三角化拒绝原因计数、回环）、`/vio/tracks/compressed`（5Hz，有订阅才画），服务 `/vio/reset`。配置 `config/vio.yaml`，`robot.launch.py` 跟 base 一起起（没装包或没内参文件就不起）
- 单测 `test/test_estimator.cpp` 9 个（合成天花板地标 + 平面运动 + 绕圈两周 + lio + 回环），本机过
- 板子上：后端 2~5ms/次，前端车动时 50~75ms/帧（瓶颈），实际处理 11~26 帧/秒，`vio_node` ~170% CPU

### 工具 `robot_vio/scripts`（机器人上跑的要先停 vio_node：相机只能一个进程开）
- `record_vio_data.py --out <目录> --drive [--fwd 2 --turn 90 --turns 4 --pause 5]`：原始 MJPG 帧（不解码）+ frames.csv + ros2 bag（imu/scan/lio/ekf/fg/still）
- `bag_to_csv.py <目录>`（本机，ROS 环境）→ CSV；`vio_replay <目录> config/vio.yaml [key=value ...]`（`build/robot_vio/vio_replay`，几秒跑完一段）
- `cam_imu_calib.py`（时间差 + 光轴倾角）、`extrinsic_check.py`（ekf 位姿当真值搜 yaw / 时间差 / 位置）、`cam_mount.py`（粗估朝向，别信 yaw）
- 数据：本机 `~/max_robot/vio_data/run2`（直走 1.05m + 左转 85°）、`run3`（直走 2.05m + 原地一整圈），卷尺量的直走距离是真值

### 真机离线回放结果（11-01，run2 / run3）

| 来源 | 直走误差 run2 / run3 | 静止抖动 | 备注 |
|---|---|---|---|
| lio 原始 | +8.3% / +6.7% | 2.6~3.8mm | 多出来的大头是静止段抖动，不全是尺度 |
| EKF（导航现在用的） | +9.1% / +6.8% | 1.7~2.5mm | 转角用固件 yaw，一圈少 6° |
| `/fg_odom` | +2.6% / +1.6% | 0~1mm | |
| 图：lio + IMU | −2.7% / +3.3% | ~1mm | |
| 图：视觉 + IMU（不用 lio） | +10.5% / +21.7% | | 地标进不了图，run3 重置 1 次：**底盘加速度计撑不起纯 VIO** |
| **图：lio + IMU + 视觉** | **+2.6% / +2.3%** | ~1mm | 地标中位 36 / 5（原地转时相机≈在旋转中心，没视差） |

- 这两段里提升主要来自 IMU（ZUPT + 陀螺）压住 lio 的静止抖动，**视觉贡献还小**；局部回环没触发过（没回访），**真机没验证**
- 原地转时车体中心偏离：lio/EKF 0.97m、VIO 0.39m，理论 0.5m（驱动轮在前、base_link 在前轴后 0.25m）——lio 平移和 VIO 打架，没查完

### 坑
- 底盘不执行 PC 指令（遥控器开着 / 没电）时 smoke_drive 会「超时」，lio 静止抖动看起来像车在晃——11-01 有一轮因此误判成「lio 在这个位置退化」，作废
- 机器人上 `pgrep -f vio_node` 会匹配到 ssh 命令自己，停节点用 `pidof vio_node`
- 停了 vio_node 要恢复：网页状态页重启 base，或 `POST /api/proc/base/restart`（要先登录）
- `gtsam_unstable` 没导出 CMake target，用 `find_library`；机器人上编 `robot_vio` ~4~6min（GTSAM 模板重，测试文件也要编）
- 机器人已有固定 8G swap（`/swapfile`，fstab），不用再开

## 2026-10-31 ~ 11-01：微空 MicoVIO 接入（已拆）、三路 odom 对齐、因子图里程计

### MicoVIO（`robot_bridge/src/vio_node.cpp` + `micolink.hpp`）
- 串口 by-id `/dev/serial/by-id/usb-MicoAir_MicoVIO_4fdb5d9202795825-if00`（USB CDC，115200 只是名义值），固件 2.10.10。10-31 23:54 USB 掉过一次重新枚举（ACM0→ACM1），by-id 不受影响，节点 2s 自动重开
- 协议 MicoLink（没有官方文档，按实测 + 微空网页 usbmon 抓包）：`EF | dev 14 | sys 01 | id | seq | len | payload | 累加和`，小端。**要 DTR 拉高 + 主机每秒一帧心跳**才输出。浏览器 Web Serial 会在串口上留 `PARMRK`（0xFF 收成 FF FF），节点 `cfmakeraw` 清掉
- 消息：0x56 位姿 ~60Hz（hdr、两个时间戳、9 个 float：位置/速度/欧拉角度）；0x59 status 1Hz；0x01 心跳；0x58 固定 52B 没用。**没有原始 IMU、光流、测距**。跟踪看 hdr：`0f 01 xx` = 跟踪（xx 特征点数），`08 00 ff` 没初始化，`1d/0d 03 ff` 不跟踪；flag 字段不是跟踪状态
- 设备系 z 朝下（左转 yaw 变负），节点绕 x 转 180° 转成 ROS 约定
- 话题：`/vio/yaw`（Float32 度，跟踪且特征点 ≥ `min_features` 30 才发）、`/vio/state`（JSON 1Hz）、`/vio_odom`（`publish_odom` 默认关）
- 实测：**yaw 好用**（每转 90° 和 lio 差 ≤7°，静止不漂）；**平移不能用**：装得低，直走 0.1~0.2m/s 时 VIO 速度≈0、位置不动（特征点 77→52，地面在画面里移动太快），原地转反而报 0.2m/s。要用平移得装高再测
- 朝上对天花板不行（10-31 在本机测过：不初始化 / status 1025）；网页「安装角度」是水平面内的 yaw 安装角，不是朝上朝下，测试时改成了 180°
- 脚本：`scripts/micolink_dump.py`（原始帧录 csv，要先停 vio_node，两个进程同时读会把帧拆坏）

### 三路 odom 对齐冒烟测试
- `scripts/odom_align.py`：录 `/lio_ekf_odom`（参考）、`/lio_odom`、`/fg_odom`、`/imu_odom`、`/vio_odom`，2D 相似变换拟合（转角、镜像、尺度、残差）
- `scripts/smoke_drive.py`：低速自动路线（直走 1.0 → 左转 90 → 0.8 → 右转 90 → 0.6，`--back` 是回程），前方 ±30° <0.7m 停，转弯按 ekf yaw 闭环。**遥控器要关**，人在旁边
- 结果：lio/ekf 对齐（残差 7mm）。imu_odom yaw 对、位置不能用（转弯时跳 2~3m）。VIO 见上
- **原地转的旋转中心不在 base_link**：6 段原地转拟合出旋转中心在 base_link 系 (+0.20, −0.06)m（ekf、lio 一致，残差 5cm），基本就是雷达位置。要么 `base_link→laser` 的 0.25 错了（雷达其实在底盘中心），要么底盘真绕雷达附近转。**等量了再改**
- 静止时 lio 位置也抖 3~9cm（10-31 23:5x 末尾 8s：std 34mm、峰峰 94mm），ekf 只压了一点；匀速直走时 lio 每秒位移在 6cm / 25cm 之间交替跳，没查

### 因子图里程计 `robot_nav/src/fg_odom/`（11-01，和 EKF 并行，只做对比）
- GTSAM 4.2（`ros-humble-gtsam`，本机、机器人都装了）`IncrementalFixedLagSmoother`，滑窗 3s。每帧 lio 一个节点 X(k)（Pose2）+ 陀螺零偏 B(k)；每段 VIO 一个 yaw 偏差 O(s)（断开 >0.5s 就算 VIO 重新初始化，开新的一段）
- 因子：lio 帧间相对位姿（被拒帧平移大方差）；陀螺 z（`/robot/imu`）积分约束帧间转角、估零偏；`/vio/yaw`（Huber）；`/imu_odom/still` 时 ZUPT。**位置只来自 lio**
- 输出 `/fg_odom`（不发 TF，Nav2 仍用 `/lio_ekf_odom`）、`/fg/state`（JSON：零偏、VIO 偏差 / 段数、因子数、`solve_ms`）、服务 `/fg_odom/reset`。参数都在 `fg_odom_node` 里（`use_gyro` / `use_vio` / `use_zupt` 可关）
- CMake：`gtsam_unstable` 没导出成 target，用 `find_library`；没装 GTSAM 就跳过，launch 里找不到可执行文件也不起
- 单测 `test_fg_odom` 4 个（静止标零偏；陀螺 + VIO 把 lio 3% 转角误差 >10° 压到 <2°；VIO 重新初始化 yaw 不跳；全关只跟 lio），本机、机器人都过
- 实车（11-01 00:4x，同一条冒烟路线）：和 EKF 终点差 4cm、残差 2.7cm；运动时每秒位移跟 lio 一致（ZUPT 没误判）；**静止位置 std 0.1~0.4mm**（ekf 5~27mm、lio 6~34mm）；零偏 0.01~0.02°/s；25 帧 lio 被拒、VIO 重新初始化 1 次都正常接上
- **没做**：转角谁更准没有真值（三者每次转弯差 ~2°）；机器人上每帧 9~26ms（单核 ~30%），可以调 `lag`、iSAM2 重线性化参数

### 人多时 lio 退化（11-01 用户反馈，还没处理，没录数据）
现在的 lio 在人多时容易坏的几处（看代码得出，没在人群里实测过）：
- 雷达离地约 0.8m，正好扫人的躯干；人一多，墙被挡掉一大半
- 动态点过滤 `dyn_max_ratio` 0.3：动态点超过 30% 就当运动预测错了、**整帧不过滤**——人多恰好就是这种时候
- 站着不动的人不算动态，会被写进关键帧（scan-to-keyframe），人走开后这一块就对不上
- ICP 偏离预测超过 0.1m / 0.08rad 就拒绝，被拒帧只信 yaw、平移不测；连续被拒 10 帧重置关键帧。人群里会一串串被拒，位置就停住或跳
- lio 的 yaw 预测用的还是固件 `/robot/yaw`（静止会漂、转弯后带偏）
- `/lio_odom` 的协方差是固定值，没有按 ICP 的退化方向给，因子图 / EKF 不知道哪个方向不可信
计划：先在人多的地方录一段 bag（`/scan /robot/imu /vio/yaw /lio_odom /imu_odom/still`）能回放复现，再按影响大小改

## 2026-10-30：底盘新固件 IMU 数据实测、去噪、惯性积分

底盘 MCU 已刷新固件（`~/Downloads/上位机通信接口文档.md` v1.0）：**921600 8N1，下行 19B 不变，上行 42B @1kHz**（Yaw、Yaw_Speed、Pitch、Roll、Acc[3]、Gyro[3]）。

- 新固件下旧 bridge（115200、上行 10B）一帧都收不到，`/robot/yaw` 没有发布者。**已改，见下面「bridge 改新协议」**
- 接口文档 11.1 节有 6 个示例帧多一个字节（20B），6.3 节伪代码还按 10B 上行写，已在本机那份改正（原文件 `.md.bak`）
- 脚本（不依赖 ROS，要独占串口，先停 base）：
  - `robot_bridge/scripts/imu_dump.py`：只发 EN=0 心跳（车不会动），解析上行，每秒打印统计，`--csv` 存每帧，`--selftest` 用文档示例帧自测
  - `robot_bridge/scripts/imu_analyze.py`：离线分析 CSV（numpy），自动切静止段，输出去噪前后、各级处理后积分的对比
- 数据：机器人 `~/imu_static.csv`（静止 60s）、`~/imu_run1.csv`（300s：4 个朝向各静止、原地转、135~198s 遥控开、最后静止），本机拷在 `/tmp/imu_data/`（重启会丢）

### 数据特点（实测）

| 项目 | 结果 |
|---|---|
| 链路 | 1000Hz，300s 内 CRC 错 0 |
| 陀螺零偏 x/y/z | −0.30 / +0.50 / −0.003 °/s；分辨率 0.03125°/s |
| 静止噪声 std | 陀螺 0.16/0.12/0.11 °/s；加速度 0.01~0.02 m/s² |
| 噪声频段 | 约 70% 在 10~50Hz（峰在 21~22Hz、30Hz）；相邻采样相关 0.99，1kHz 是过采样，有效带宽几十 Hz |
| 单点尖峰 | 陀螺静止时偶尔一帧跳 ±7.8°/s（250 LSB）下一帧就回来，300s 里 gz 12 次，gx/gy 各 1~2 次 |
| 倾角 | 绕 x +3.58°、绕 y −2.12°（共约 4.2°）。5 个朝向静止拟合：**全是 IMU 安装倾角，地面倾角 ≈0**（残差 0.03°），所以一个固定旋转就能调平 |
| \|g\| | 9.784 |

**「IMU 垃圾」主要是固件的姿态融合，不是传感器本身**：
- 固件 Pitch/Roll 转完弯后错 3~4°（真值 +3.5°，转完显示 −0.76°、−0.63°），要几十秒才慢慢回来
- 同时固件 Yaw 在**车静止时**还在走：71~84s 这段 14s 走了 +6.1°，陀螺积分只有 +0.04°。104~123s 也走了 +1.0°
- 300s 总转角：固件 Yaw −718.3°（顺时针为正），自己积分陀螺比它多约 12°。其中约 7° 是上面静止时固件自己走的，另外约 5° 出在转动过程里，**没有真值（雷达那时停着），分不清是陀螺比例误差还是固件的问题**
- 原始 Gyro[2] 静止时很稳：零偏扣掉后静止段积分只有 0.01~0.76°

### 处理链（`imu_analyze.py`，都是因果的，可搬进 bridge 在线跑）

1. 去单点尖峰：和前后两点都差 >3°/s、前后两点彼此接近，就换成前后均值（只晚 1 帧）
2. 减陀螺零偏：第一段静止的均值
3. 2 阶 Butterworth 低通 10Hz（biquad）
4. 姿态：四元数积分陀螺，初始姿态由重力方向给（调水平）；Mahony 修正（kp=1/s，\|a\|≈g 时用加速度计把 roll/pitch 拉回，不动 yaw）
5. 里程计：加速度转世界系减 g → 积分速度、位置；ZUPT（\|ω\|<0.5°/s 且 \|\|a\|−g\|<0.05 连续 50ms 速度清零）

去噪前后（静止段，`imu_run1.csv`）：

| 通道 | 前 std | 后 std | 前 峰峰 | 后 峰峰 |
|---|---|---|---|---|
| gx °/s | 0.159 | 0.102 | 4.92 | 2.28 |
| gy °/s | 0.120 | 0.081 | 2.79 | 1.08 |
| gz °/s | 0.107 | 0.074 | 1.60 | 1.24 |
| ax m/s² | 0.0133 | 0.0075 | 0.80 | 0.18 |
| ay m/s² | 0.0200 | 0.0150 | 0.73 | 0.42 |
| az m/s² | 0.0089 | 0.0056 | 0.27 | 0.06 |

运动段 gz 峰值 193.4 → 193.3°/s、总转角 −730.95° → −730.97°：10Hz 低通不吃转动信号。

惯性积分（每段静止末尾比：倾角误差 = 算出的重力方向 vs 加速度计；位置 = 水平漂移，真值是车只在原地转，135~198s 遥控开过）：

| 方案 | 倾角误差最大 | 位置漂移 @19s | @65s | @135s | @299s |
|---|---|---|---|---|---|
| 原始（当水平、g=9.81） | 76° | 240m | 5.2km | 21km | 112km |
| + 调水平 | 73° | 118m | 3.8km | 15km | 89km |
| + 减零偏 | 10.7° | 5.8m | 452m | 5.9km | 33km |
| + 去尖峰 + 低通 | 10.7° | 5.8m | 451m | 5.9km | 33km |
| + Mahony 倾角修正 | **0.10°** | 0.6m | 36m | 105m | 233m |
| + ZUPT | 0.10° | 0.00003m | 0.75m | 1.15m | 23m |

结论：
- **姿态能用**：调水平 + 减零偏 + Mahony 后倾角误差 ≤0.1°（固件 3~4°）；yaw 用去尖峰、减零偏后的 Gyro[2] 积分，静止不漂（固件会漂）
- **位置不能单靠 IMU**：最好的组合在原地转、静止为主的 300s 里还漂 23m，主要是 135~198s 那 60s 运动里漂的。加速度二次积分误差随时间平方涨，只能给 lio_ekf 当辅助（静止检测 / ZUPT、短时间预测），不能当里程计
- 低通对积分几乎没影响（积分本身就是低通），对静止检测、控制反馈有用
- **没做**：拿雷达当真值验陀螺比例（base 跑着时 `ros2 bag record /robot/imu /lio_odom` 录一段转圈的，比两边转角）

### bridge 改新协议 + IMU 积分里程计（10-30）

- `common.hpp`：`PcUpFrame` 42B；`UpFrameParser`（CRC 不过丢 1 字节重新对齐、滤掉 NaN/Inf）；`UpFrameAverager`（N 帧平均，Yaw 取最后一帧）。`serial.yaml` 波特率 921600
- `robot_bridge_node`：
  - `/robot/yaw`、`/robot/yaw_speed` 照旧（10 帧平均 → 100Hz，`yaw_avg_frames`），下游 EKF / lio 不用改。**这还是固件融合的 Yaw，转弯后会带偏、静止时会走**，以后要换成自己积分的陀螺
  - 新话题 `/robot/imu`（`sensor_msgs/Imu`，SensorDataQoS，`imu_link` 系，5 帧平均 → 200Hz，`imu_avg_frames`）：原始陀螺（rad/s）和加速度，**不带姿态**（`orientation_covariance[0] = -1`），协方差按静止实测
  - 时间戳：帧里没有时间，同一批到达的帧按 1ms 往前推，保证单调
- 新节点 `imu_odom_node`（`robot.launch.py` 跟 base 一起起）：订阅 `/robot/imu`，处理和 `imu_analyze.py` 一样（开机静止 2s 标零偏、调水平，四元数积分，Mahony 修倾角，ZUPT），发 `/imu_odom`（`nav_msgs/Odometry` 50Hz，`imu_odom` → `imu_link`）和 `/imu_odom/still`（Bool，静止状态变化时发）。服务 `/imu_odom/reset` 重新标定。**不发 TF、不进 EKF**
  - 开机 2s 内车要静止（有人推车会重新开始标定）
  - `imu_link` 和车头的 yaw 关系没标，位置方向只在 imu 自己的系里有意义
- 单测 `test/test_imu.cpp` 7 个（文档示例帧、重新对齐、分块到达、平均、标定调平、标定期间被推、yaw 积分 + ZUPT、匀加速积分），加上 `test_cmd_control` 共 18 个全过
- 拿 `imu_run1.csv` 喂 C++ 实现回放（200Hz，`/tmp/imu_replay/replay.cpp`）：yaw 和 Python 一致；静止段倾角误差 0.74°（只用前 2s 标定，Python 版是全部静止段，所以更好）；300s 后位置漂 61m（Python 23m，差别同样在标定段长短），只能当参考

## 2026-10-27：开机自启、每人打一次招呼、定位丢失滴滴 + 原地转

### 开机自启（已装、重启验证过）
- systemd **用户服务** `web/max_nav_robot.service`（linger 已开，开机不用登录），`web/install_service.sh [--now|--remove]` 安装；改了 .service 要重跑。日志仍在 `/tmp/max_ui.log`
- `redeploy.sh` 检测到服务已启用就改走 `systemctl --user stop/start`（不然服务外再起一个后端抢 8000）
- 用户服务的原因：重启不要 sudo；PulseAudio 在用户会话里。开机到网页能开约 30~60s

### 10-27 实测问题（13:26~13:28）
- 只打一次招呼：第一轮打完 24s 用户就取消了（`cooldown` 20s 挡着）；第二轮打完 11s 后定位丢失，丢失/恢复期间遇人状态机不 tick
- 定位丢失后恢复不了：打完招呼（人在 1.4m）继续巡逻 10s 内点率掉到 0.26 → lost；之后外扩搜索每次都搜满 40m（**19s/次**，132 万个位姿），全图最好只有 0.38~0.45 < `recover_score` 0.5，5 分钟没恢复。机器人在原地，局部 0.5m 圈也只有 0.4 左右，原因没查清（人围着挡激光？），40m 半径太浪费 CPU，可以考虑限到 8m

### 改动（13:57 已上机器人编译、重启；**没实测**）
- 打招呼按 person_tracker 轨迹 id 去重（`greeter.py`）：画面里多个人时挑最近的、没打过的，`/person/approach` 新字段 `target_id` 指定走向这条轨迹（`robot_interfaces` 改了，要重编 `robot_interfaces person_locator`）；中途 tracker 换成打过的人不算锁定。轨迹丢了再出现是新 id，会再打。`greet.hold` 8→**10s**（打完等待），`cooldown` 20→3s
- 巡逻中定位丢失（`mission.py` + `config.yaml` 的 `lost:`）：每 `beep_interval` 10s 播 `web/voice/beep.wav`（滴滴，`voice.py` 找不到 `<名字>_<语言>.wav` 就用 `<名字>.wav`）；原地转 `turns` 1 圈（`turn_speed` 0.4rad/s，约 16s，`ros_link.turn()` 10Hz 发 `/cmd_vel`），转完还没恢复就停着继续滴。恢复 / 巡逻取消 / 急停时停转停滴。没在巡逻时丢失不滴不转
- `map_localizer` 外扩搜索确认：两次搜索之间机器人在转，原来按 map→base 比一致永远对不上；候选改存 map→odom，确认时按里程计推到当前时刻再比
- 测试：后端 116 个、person_locator 34 个、`test_global_search` 6 个全过
- 上机器人：`bash rsync.sh`，机器人上 `setsid nohup bash ~/max_robot/ros_ws/src/web/redeploy.sh robot_interfaces person_locator robot_nav > ~/max_robot/redeploy.log 2>&1 < /dev/null &`
- 实测要看：几个人站在路线上各打一次、打完等 10s 继续巡逻、同一个人不再打；遮激光让定位丢失 → 滴滴 + 原地转一圈（人在旁边、遥控器在手）

### 部署后（14:10 检查，没查完）
- 13:51 第一次 redeploy 失败：ssh 里命令敲了两遍，两个 colcon 同时编 `robot_interfaces`，生成文件被写坏（`JSONDecodeError: Expecting ',' delimiter`）。**redeploy 只起一个**，进度看 `cat ~/max_robot/redeploy.log` 到「完成」
- 13:53 重跑成功（3 个包 3min56s），13:57:39 服务起来，网页 200
- 14:09 检查：服务 active，rosbridge / points / camera / led / person 在跑，**但 base（robot_bridge、sllidar、lio_slam、lio_ekf）不在进程列表**，状态机一直「定位 无数据」；`/tmp/max_ui.log` 里有两次 `RCLError: failed to initialize wait set: the given context is not valid`（没看到是哪个进程的）
- 紧接着机器人 ping 不通、ssh `kex_exchange_identification: Connection closed`，像是在重启或断电，原因没查
- 下一步：机器人回来后 `uptime` 看是不是重启过；网页状态页看 base 进程日志（或 `grep -B3 -A6 Traceback /tmp/max_ui.log`）；base 起不来先在状态页手动重启 base 看报错。重启过的话时间会回到 2000-01-01（没 RTC），要 `sudo date -s`

## 2026-10-26 23:20：打招呼时 LED、语音没出来

- 23:15 实测：任务日志 `[搜索] 看到人脸 2.4m` → `[打招呼] 距离 1.9m` → 8s 后 `继续`，流程对，但屏和语音都没出来
- LED：`/led/state` 一直 `连接失败: Device ... was not found`。BlueZ 里还挂着到屏的旧连接（`bluetoothctl info` 显示 `Connected: yes`）——之前重启时 led_node 被强杀，连接没断，屏被占着不广播。手动 `bluetoothctl disconnect` 后马上连上。**修复**：`led_node` 连接失败时查 `bluetoothctl info`，是 `Connected: yes` 就先断掉再重连
- 语音：`paplay` 本身正常（退出码 0），但 USB 声卡 sink 音量只有 **20%**（-42dB），听不见。**修复**：`voice.py` 播放前 `pactl set-sink-volume <device> <volume>%`，`config.yaml` 的 `voice.volume`（默认 100，-1 = 不动）。单测 1 个，后端 111 个全过

## 2026-10-26 晚：巡逻遇人实测 1 —— 看到人后不走过去、反而开走

- 现象（21:50 第一次实测，人在 2.3m）：任务日志 `[搜索] 看到人脸 2.3m，走过去` → 3s 后 `[空闲] 目标丢了` → 巡逻继续去「客厅」，用户感觉在远离。1s 后又 `暂停（定位丢失）`
- 原因：person 日志里只有 `approach 已取消`，没有 `锁定 #..`，也没发导航目标。`/person/approach` 刚开始时 person_tracker 还在 searching（要在 `face_within` 1.5s 内再看到这张脸才锁定，检测只有 2.3Hz、257ms/帧），`/person/state` 里还没有 `target`；greeter 把「还没锁定」也算成「目标丢了」，3s（`lost_timeout`）就取消 approach、恢复巡逻。机器人那 3s 只是停下，之后的移动是巡逻往下一个点开
- 修复（`greeter.py`）：锁定过目标以后才按 `lost_timeout` 判丢；锁定前等 person_tracker 自己的 `search_timeout`（5s，失败时 approach 返回 failed），再加 `greet.lock_timeout`（8s）兜底。单测 2 个（共 109 个全过）
- **没解决**：如果 5s 内一直没再看到脸（人转身、检测太慢），还是会放弃继续巡逻；可以把 `person_tracker.yaml` 的 `face_within` 调到 3s。定位丢失是另一个问题，没查

## 2026-10-26 晚：person / led 开机自启 + 自检

- `config.yaml` 的 `autostart` 加了 `led`、`person`（之前要在状态页手动起）。person 常驻约占 1 个核
- 状态页「自检」新增：
  - USB 声卡：`serial_devices.speaker` = `/dev/snd/by-id/usb-_HECATE_G1200-00`（权限不够提示加 audio 组）
  - 人脸检测：模型文件（`person_tracker.yaml` 的 `model_path` + `_outputs.json`、`face_model`）→ 进程在跑 → 1s 内有 `/person/state` → `face_model` 已加载 → `det.hz` ≥ 0.5，显示检测频率和耗时
  - LED 屏：有蓝牙适配器 → 没被 rfkill 屏蔽 → 进程在跑 → `/led/state` `connected`；连不上时显示 led_node 报的错
- `ros_link` 多订阅 `/led/state`（transient local），加 `person_info()`、`led_state()`；单测 `tests/test_diag.py` 2 个，后端共 107 个全过

## 2026-10-26 晚：巡逻路线参数文件

- `~/max_robot/patrol.yaml`（`config.yaml` 的 `patrol_file`，每台一份，不进仓库）按**点位名**写路线：`maps: {<地图名>: {routes: [{name, points, loop}]}}`，示例 `backend/patrol.example.yaml`
- `backend/patrol_file.py`：后端启动时同步所有地图，`stack.start_nav`（起导航 / 切地图）时再同步那张，所以改了文件重新进导航就生效。同名路线以文件为准，网页 / API 建的其他路线不动，文件里删掉的路线不会删。点名找不到、地图不存在只写日志（「巡逻路线 ... 没生成」）
- **只生成路线，不自动开始巡逻**（用户选的）：`POST /api/v1/tasks {"type": "patrol", "route": "家里一圈"}`
- 网页「任务」页签顶上「巡逻」一行：选路线（当前导航地图的，记住上次选的）→「一键巡逻」；巡逻中换成「停止巡逻」（cancel 巡逻任务）。没开导航显示「先开导航」，地图没路线提示去写 patrol.yaml。**没在浏览器里实际点过**
- 机器人上已放一份：`map_20261014_181452` 的「家里一圈」= 客厅 → 厨房 → 卧室 → 家，循环。只有这张图有点位；`map_20261022_181620`（10-26 用来导航的）一个点都没有，要先在网页上标点再写进文件
- 单测 `tests/test_patrol_file.py` 3 个，后端共 101 个全过

## 2026-10-26 晚：piper TTS 固定话语

- 需求：打招呼时用 USB 声卡说一句固定的话，中英两种模式。中文「你好，我是麦斯。你可以对我说：你好麦斯，开始对话。」（7.7s），英文 "Hello, I am Max. You can say, hello Max, to start a conversation with me."
- **机器人上不跑 piper**（板子负载已经 11~12）：本机预先合成 wav，跟仓库一起 rsync
  - `web/voice/phrases.yaml`：话语和音色；`web/voice/gen_voice.py` 合成 `<名字>_<语言>.wav`（现在是 `greet_zh.wav` / `greet_en.wav`，已进仓库）；`length_scale` 调语速（>1 变慢），现在中文 1.25、英文 1.0。**用户最后定了用英文原速**（`voice.lang: en`），中文 chaowen / xiao_ya 都试听过，没选
  - 本机环境：仓库根 `.venv_piper`（piper-tts 1.8.0 + pyyaml、unicode-rbnf、sentence-stream、transformers，已加进 .gitignore）；音色在 `~/max_robot/piper_voices/`（hf-mirror 下载）。改话语：改 phrases.yaml → `.venv_piper/bin/python ros_ws/src/web/voice/gen_voice.py --play` → rsync
  - 中文用 `zh_CN-chaowen-medium`（男声，CC0）。**huayan 走 espeak 音素，中文发音很怪，用户否了**；xiao_ya（女声）数据集只许非商用
  - chaowen / xiao_ya 是拼音音素，要 g2pW：`g2pw.tar.gz`（hf-mirror 的 piper-checkpoints 数据集）解压到 `piper_voices/g2pW/`，再从 `g2pW==0.1.1` 的 wheel 里取 `bopomofo_to_pinyin_wo_tune_dict.json`、`char_bopomofo_dict.json`、`bert-base-chinese_s2t_dict.txt` 放进同一目录（不装这个包，它依赖 torch）。分词器 bert-base-chinese 第一次从 hf-mirror 下到 `~/.cache/huggingface`
  - 坑：本机 `ALL_PROXY=socks://...` 会让 transformers 下载报 `Unknown scheme for proxy URL`，脚本里已去掉；报 `wave.Error: # channels not specified` 是合成前就出错了，往上翻真正的异常
- 后端 `voice.py`：起一个播放子进程，不等结束，上一句没播完先停掉；默认 `paplay`（PulseAudio），`device` 填 sink 名，也可以换成 `aplay -q` + `plughw:CARD=...`。没有 `XDG_RUNTIME_DIR`（setsid nohup 从 ssh 起的后端）时补 `/run/user/<uid>`
- `config.yaml`：`voice:`（`enabled`、`lang: zh|en`（现在 en）、`player`、`device`）；`greet.voice: greet`（进 greet 时播 `greet_<lang>.wav`，`""` = 不播）
- 试播：`cd ros_ws/src/web/backend && python3 voice.py greet en`
- 单测 `tests/test_voice.py` 3 个 + `test_greeter.py` 加 1 个
- 机器人上：USB 声卡已插（`/dev/snd/by-id/usb-_HECATE_G1200-00`，ALSA card 1 `G1200`），`voice.device` 按 by-id 绑定 sink `alsa_output.usb-_HECATE_G1200-00.analog-stereo`；声卡拔了 paplay 会失败，后端日志有「语音播放退出码」

## 2026-10-26 深夜：CPU 开销、稳定性

现象：导航时点云对不上地图（score 0.13）、nav2 拒绝目标、ros2 命令行卡住。根因都是板子过载（load 10~25）和重启留下的 FastDDS 残留。

| 改动 | 效果（机器人实测） |
|---|---|
| lio ICP 关键帧缓存：`ICPSequence` 只在换关键帧时 `setMap`（法向量 + kd-tree），以前每帧对同一个关键帧重建 | 单帧匹配本机 9.1→1.4ms（-84%），`test_lio_deskew` 里有对比计时 |
| `scan_to_dp` 去掉 `std::execution::par_unseq`（几百个点，TBB 调度比计算贵） | — |
| lio 只处理最新一帧（积压的旧帧丢掉，DEBUG 日志） | odom 延迟 1.3~3s → 0.12s |
| lio 进程 `OMP_NUM_THREADS=1`、`OMP_WAIT_POLICY=PASSIVE`（`robot.launch.py`）：libpointmatcher 默认 8 个 OpenMP 线程各自旋 10% | **lio 95% → 9% CPU** |
| 相机 640x480（`camera.yaml`）+ 只按 `publish_rate` 10Hz 发布 | camera_node 100% → 33% |
| nav2 `bt_navigator.default_server_timeout` 20→1000ms | 负载高时 bt_navigator 不再卡 inactive |
| 降速：MPPI `vx_max` 0.25→0.18、`wz_max` 0.8→0.5、原地转 0.6→0.5；`controller_frequency` 10→5Hz（`model_dt` 0.2、`time_steps` 20，预测仍 4s） | MPPI 计算量减半，每帧位移/转角小，lio、定位跟得上（没实测导航） |
| 周期日志关掉（`[IMU]` `[RX]` `[CMD]` `ICP ok` 等改 DEBUG），只打丢失相关：`ICP 开始被拒` / `ICP 恢复` / `reset keyframe` / 定位状态切换 / 外扩搜索结果 | — |
| 任务层：nav2 拒绝目标 / action server 不在线时巡逻暂停 5s 重试同一个点，不再一路跳过 | — |
| 定位阈值：`min_inlier_ratio` 0.5→0.4，判丢失还要被拒这串的平均内点率 < `lost_score` 0.3，恢复门限 0.6→0.5（现场正常跟踪 0.42~0.58） | — |

- **相机换了 640x480，原来 1280x720 的标定不能用了**：要在网页相机窗口重新标定；没标之前 person_tracker 按 `fallback_hfov_deg`（70°）估内参，人的方位不准
- **重启用 `web/redeploy.sh`**（停后端 → 停残留进程 → 可选编译 `-j4` → 清 `/dev/shm/fastrtps_*` → 起后端），ssh 里要 `setsid nohup ... &`。后端收到 SIGINT 60s 都退不干净，不清共享内存的话新节点之间发现不了（命令行卡住、`/map` 没发布者）
- 机器人 23:3x 自己重启过一次（时间回到 2000-01-01：没 RTC、NTP 没生效，查不到原因；用本机时间 `date -s` 设回去了）；后端没有开机自启
- 当时还没解决：rosbridge（网页开着时 ~100%，网页 `/tf` 订阅没节流）、person_tracker 80%

## 2026-10-26 晚：动态点过滤、定位丢失后外扩重定位、任务总状态机

### 动态点过滤 `robot_nav/src/common/dynamic_filter.hpp`

- 和约 0.3s 前的一帧比（相邻两帧只隔 0.1s，人顺着身体方向走时两帧点还重叠，看不出动）：历史帧按里程计增量链变换到当前车体系，当前点到历史帧最近点距离 > `speed·dt + margin` 就算动态，再沿扫描顺序扩张到同一物体（相邻 < 0.12m）
- 动态点 > `max_ratio`(30%) 说明运动预测错了，本帧不过滤；刚露出来的背景只会被丢 ~0.3s
- 用在两处：`lio_slam_node`（ICP 前把动态点 range 置 +inf，**不能用 NaN**：`scan_to_dp` 只判 `r<min||r>max`，NaN 会漏过去；关键帧也不含动态点）和 `map_localizer_node`（匹配和评分前去掉）
- 参数（两个节点同名）：`dyn_enable` `dyn_speed`(0.5m/s) `dyn_margin`(0.06m) `dyn_ref_dt`(0.3s) `dyn_max_ratio`(0.3)。lio 在 `config/lio_slam.yaml`，localizer 没有 yaml，默认值在代码里
- lio 日志每 3s 打一次 `dynamic points dropped: n/total`；localizer 的动态比例在 `/localizer/state` 的 `dynamic`

### 定位丢失 → 外扩重定位 `map_localizer`

- 状态机（`/localizer/state`，String JSON 2Hz：`state` `score` `rejects` `dynamic` `recover{score,radius,confirming}` `why`）：
  - `tracking` ──连续 `lost_after_rejects`(20 帧≈2s) 被拒──▶ `lost` ──（`auto_recover`）──▶ `recovering`
  - `recovering`：每帧先按预测做普通匹配，内点率 ≥ `recover_score`(0.6) 直接回 `tracking`（短暂遮挡）；否则每 `recover_interval`(1s) 做一次**从最后可信位姿开始一圈圈往外扩**的搜索（`global_search.hpp`，半径 0.5/1/2/4/8/16/40m，每圈位置步长 0.15m × 360° yaw 步长 5°，粗评分 top 8 再 GN 精配；某一圈内点率 ≥ 0.6 就停，不再外扩）。**连续两次搜到的位姿一致**（0.3m / 10°）才采用 → `tracking`
  - 收到 `/initialpose` 任何状态都回 `tracking`；服务 `/localizer/relocalize`（Trigger）手动进 `recovering`
  - 候选位置只取地图已知空闲格、离墙 ≥0.15m
- 实测正常跟踪的内点率 0.51~0.58（10-26，score 门限 `min_inlier_ratio` 0.5），所以恢复门限定 0.6；**真实地图上的搜索耗时、误报率没测**，单测在合成 10x8m 房间：近处第 1 圈 5ms，3m 外 60ms，乱点不误报
- 单测 `test/test_global_search.cpp`（搜索 3 个 + 动态过滤 3 个）

### 任务总状态机 `web/backend/mission.py`

- 状态：空闲 / 巡逻 / 丢失 / 恢复 / 人脸（greeter search，走向人）/ 等待（greeter greet，屏显示 hello）/ 暂停（其他原因的 waiting）
- 定位 `lost`/`recovering` → 取消遇人、`pause_patrol("lost")`（导航停下）；回到 `tracking` → `resume_patrol()`。`task_runner` 里 `wait_reason=lost` 不走 `wait_timeout` 自动继续
- greeter 现在由 mission 驱动：定位丢失/恢复中不 tick
- **每 3s 打一行当前状态**：后端输出 `[状态机] ...`（`/tmp/max_ui.log`）+ 网页「任务」页签单独一栏「状态机（每 3s）」，不混进事件日志；状态变化（`状态机 巡逻 → 丢失` 等）进任务日志
- 例：`[巡逻 12s] | 巡逻 running 2/5 → 门口 | 定位 tracking 0.55 动态 3% | 遇人 空闲`
- 单测 `tests/test_mission.py` 4 个，后端共 105 个全过

## 2026-10-26：EKF 修复、外参标定、人脸、LED 巡逻打招呼、任务日志

### 一、定位「静止都会飞」：EKF 融合了两个参考系不同的 yaw

- 现象：机器人静止，网页上位姿来回抖。探针实测（10s，1Hz）：`/lio_odom` yaw 稳在 16.9°，`/robot/yaw`（MCU）稳在 -86.7°，`/lio_ekf_odom` yaw 却在 -80.3 ~ -82.6° 之间跳，map→base yaw 跟着 ±1°
- 原因：`lio_ekf.hpp` 的 `update_yaw` 把 MCU 绝对 yaw 直接当观测，`update_lio` 又用 lio 自己参考系的 yaw，两者差 104°（lio 重启过、MCU 没断电就会这样）。100Hz 的 MCU 观测和 10Hz 的 lio 观测轮流把 yaw 往两边拉
- 修复：初始化（`set_state`）后第一帧 MCU yaw 只记偏差 `yaw_off = x_yaw - mcu_yaw`，之后用 `mcu_yaw + yaw_off` 当观测；节点日志打一行 `/robot/yaw aligned to lio frame: offset ... deg`
- 单测 `robot_nav/test/test_lio_ekf.cpp`（3 个：静止 104° 偏差不跳、对齐后跟随 MCU 转动、跨 ±180°），本机过；`test_velocity_kf` 也过
- **已上机器人并复测**（10-26 20:55）：编译、重启后端（base 跟着重启）后静止 12s，`/lio_ekf_odom` yaw 波动 0.01°（修复前 2.3°），位置抖动约 1cm。重启后要重新开导航、给初始位姿
- 当时板子 load 11~12（8 核）：`lio_slam` 163%、`person_tracker` 110%、`camera_node` 95%、rosbridge 95%。`/scan` 10Hz、`/lio_odom` 16Hz、`/lio_ekf_odom` 23Hz 都正常，不是掉帧

### 二、相机-雷达外参标定（只标相机 yaw）

- `person_locator/extcal.py`：每帧画面里只有一个人时，记 (框中心 u, 相机算的方位 θc, 激光里那个人的方位 θl)，都在 base_link 下。修正量 = median(θl−θc)，3×MAD 外剔除；人左右覆盖 ≥20° 时再用针孔模型 `u−cx = fx·tan(ψ−θl)` 粗估 fx，和当前内参差 25% 以上就提示重标内参。单测 `test/test_extcal.py` 7 个
- 节点：`/person/extcal_start`、`/person/extcal_solve`、`/person/extcal_save`（std_srvs/Trigger）；结果写 `~/max_robot/calib/camera_extrinsic.yaml`，**`robot.launch.py` 启动时读里面的 yaw** 放进 `base_link→camera_link`（文件没有或坏了就当 0）。保存后要重启 base
- 网页「人员跟随」下面「相机-雷达外参」：开始采集 / 停止并计算 / 保存，显示样本数、跳过原因、方位覆盖直方图、yaw、残差、fx 粗估
- 用法：机器人不动，画面里只站一个人，1~5m 处左右慢慢走到覆盖格基本变绿。不需要开导航（采样走 base_link，不经过 map）

### 三、人脸检测 + 巡逻遇人打招呼

- `person_locator/face.py`：OpenCV `FaceDetectorYN`（YuNet `face_detection_yunet_2023mar.onnx`，要 OpenCV ≥4.8，机器人是 4.11；本机系统 Python 的 4.5.4 跑不了）。**只在人体框上半部分里找**：整张 640x360 要 80~90ms，裁剪后约 17ms。模型在机器人 `~/max_robot/models/`，不在 git 里（opencv_zoo 下载，sha256 `8f2383e4...52fa4`）
- `person_tracker`：参数 `face_model`、`face_conf`、`require_face`（默认 true，approach 只锁最近 `face_within`=1.5s 内看到过脸的人）。`/person/state` 加了 `boxes`（归一化的人体框/人脸框，1s 内的）、轨迹的 `face_age`、`det.faces`/`face_ms`。检测统计挪到 map TF 之前，没开导航也能看到检测在跑
- 到达人面前时发 `/person/arrived`（String JSON），给语音用
- 网页：相机窗口预览叠检测框（绿=人、红=正脸、黄=侧脸），旁边「启动检测/停止检测」直接起停 `person` 进程（不在 autostart，用户要求先当调试选项）；「人员跟随」面板标题旁也有同样按钮
- 后端 `greeter.py`（巡逻遇人状态机，`config.yaml` 的 `greet:`）：
  - idle：巡逻中看到人脸且 ≤ `detect_distance`(5m) → search：暂停巡逻、发 `/person/approach`（停在 `approach_distance` 1.5m），屏不变
  - search：跟踪距离 ≤ `greet_distance`(2m) → greet（**这一段不要求看到脸**，近处人脸拍不全，用激光+跟踪的锁定目标距离）；目标丢 3s / approach 结束还没进 2m / 40s 超时 → 回 idle 继续巡逻
  - greet：LED 显示 `text`（`hello i am max`），`hold` 8s 后屏换回眼睛、取消 approach、恢复巡逻；之后 `cooldown` 20s 不再触发；中途用户取消巡逻也会收尾
  - `ros_link.py` 加了 `/person/approach` action 客户端、`/led/text`、`/led/eyes` 发布；`task_runner` 加 `pause_patrol` / `resume_patrol`
- 网页新页签「任务」（`TaskLogPanel.vue`，接口 `GET /api/tasklog?since=`）：上面是当前巡逻/前台任务和遇人状态机，下面是只记任务逻辑的日志（`tasklog.py`，巡逻开始/暂停/继续/完成、搜索、打招呼、放弃原因、急停），不会被 ROS 节点输出刷掉
- 实测步骤：状态页起 `led`、`nav`、`person` → 开一条巡逻路线 → 人站在路线附近 → 「任务」页签应依次出现 搜索 → 打招呼 → 空闲（继续巡逻），屏 眼睛 → hello i am max → 眼睛

### 四、LED

- `ledctl.eyes_gif()`：32x16 蓝色双眼，眨眼、左右看，循环（约 10KB）；`led_cli eyes [--color r,g,b]`
- `led_node`：新话题 `/led/eyes`（Empty）；参数 `idle: eyes`（连上屏先显示眼睛；改成 `""` 就不管屏上原来的内容）、`eyes_color`
- 后端进程列表加了 `led`（不在 autostart）
- 机器人上第一次用要做的都做了：`sudo rfkill unblock bluetooth` + `bluetoothctl power on`（**重启后又被软屏蔽过一次没确认，10-26 重启后看是 unblocked**）、`pip3 install --user bleak==3.0.2`、`~/max_robot/fonts/cusong16.ttf`
- 坑：本机 10-25 调试留下的 `led_node` 一直占着屏，机器人报 `Device ... was not found`；屏同一时间只能连一台

### 五、网页其他

- 去掉了地图上的「轨迹」图层（前端每帧往数组里存位姿，最多 5000 个点，用户嫌乱、开销大）；`rviz.launch.py` / `rviz_sim.launch.py` 去掉了 `odom_path_node`（累积 `/lio_odom_path`、`/lio_ekf_path`）
- Nav2 的 `/plan`、`/local_plan` 还在显示（不累积）

### 六、网络

- 机器人无线：热点「罗莳远」优先级 20（DHCP）；TP-LINK_BF09(_5G) 自动获取、优先级 0。热点配置里原来多挂了个 `192.168.10.33/24`，和有线同网段会把有线搞断，已删
- 本机 `rsync.sh` / `fetch_arm64_deps.sh` 默认 `ROBOT` = 有线 192.168.10.42
- 10-26 下午机器人断电重启过一次（有线 ARP 不回、扫段只有本机），之后恢复

### 七、其他发现

- 语音模块（亚博 Speech_Lib，CH340 串口 `1a86:7522`）是离线固定命令词：`speech_read()` 只返回命令词 ID，`void_write(id)` 只能播芯片里预存的第 id 条音频；改词条要去厂家平台重新生成固件烧录。`ROS2源码.zip`（项目根，未进 git）是亚博 X3/R2 小车的工作空间，只有调用代码，没有 Speech_Lib 本身。用户说语音具体待定
- `rviz.launch.py` 里 laser TF 没有 yaw 90°，和 `robot.launch.py` 不一致，两个同时跑会冲突（没改）
- 机器人上 `pytest` 坏了（`_pytest.scope` 缺失），板上只能做 import 检查

## 2026-10-25：蓝牙 LED 软屏 `led_display`

屏：16×32 全彩点阵软屏，蓝牙名 `LED 16*32-D932FE-L`，地址 `7D:39:31:D9:32:FE`，官方 App「LEDCanvas」（安卓包名 `com.led.ledcanvas`，主板是杰理蓝牙芯片）。网上没有公开协议，**协议是反编译 LEDCanvas v1.6.3 安卓包（jadx）得到的**，关键代码在 App 的 `com.led.ledcanvas.ble.{BleManager,BleSendManager,ImageAgreement}`。

### 协议

- BLE，不用配对、不用密码。**同一时间只能连一台**，手机 App 连着时电脑/机器人连不上
- 服务 `C820`：`C821` 写命令、`C822` 写大块数据（write without response）、`C823` notify 回复
- 服务 `AE00`（`AE01`/`AE02`）是杰理 OTA，刷固件用，**代码里不碰，别往里写**
- 每条命令 = 负载 + CRC16/MODBUS（初值 0xFFFF、多项式 0xA001），**CRC 大端**。例：亮度 30 = `00 01 01 1e 7c d0`
- 常用命令（负载，不含 CRC）：亮度 `00 01 01 <1..100>`；开关屏 `00 03 00 01 <0/1>`（加 CRC 后补 0 到 16 字节）；速度 `00 02 00 01 <v>`（同样补到 16 字节）；旋转 `51 01 01 <0/1>`；时钟 `0e 01 0a <样式> <24h> <显示日期> <年 u16> <月-1> <日-1> <时> <分> <秒>`。App 里还有 `50 01 01 01`（重置）、`52 ...`（设密码），**没测、库里没做，别乱发**
- 图片、动画、文字都是**直接发 32×16 的 GIF 文件**，屏自己解码（App 自带素材就是 32×16 GIF）：
  1. `C821` 发 `08 02 05 <slot> <GIF 的 CRC32C u32 大端>`，slot 0 = 立即显示
  2. 屏回 `08 02 xx 01` = 开始传；`xx xx xx 03` = 屏上已经是这张，不用传
  3. `C822` 逐包发：`01 08 02 | 总长 u32 | 序号 u16 | 本包长 u16 | 数据 | CRC16`，**每包等屏回 `01 01 .. .. .. 01` 再发下一包**
  4. 最后一包确认后 `C821` 发 `01 02 01 01`，屏回 `01 02 01 01` 成功；第 4 字节 >1 是校验错误
- 每包数据长度 = ATT MTU − 26（和 App 一致）。BlueZ 协商到 517，每包 491 字节，34KB 的 GIF 71 包、几秒发完。**bleak 在 BlueZ 上不先 `_acquire_mtu()` 会一直报 MTU=23**，每包只剩 7 字节，库里已处理

### 代码 `ros_ws/src/led_display`（ament_python）

- `led_display/ledctl.py`：协议库，**不依赖 ROS**，`LedPanel` 异步类（`brightness`、`power`、`speed`、`rotate`、`clock`、`send_gif`、`show_image`、`show_text`）；`prepare_gif` 把任意图片/GIF 转成 32×16（`contain` 留黑边 / `cover` 裁剪铺满 / `stretch`），`text_gif` 文字渲染成 GIF，宽于 32 像素就从右往左滚动
- `led_display/cli.py`：`ros2 run led_display led_cli text "你好" --color 0,255,0`、`brightness 50`、`gif <文件> --fit cover`、`power off`、`clock`；`-v` 打印收发字节
- `led_display/led_node.py`：常驻节点，保持长连接、断了 5s 重连
  - 订阅 `/led/text`（String，纯文字或 JSON `{"text": "...", "color": [r,g,b]}`）、`/led/gif`（String，机器人上的文件路径）、`/led/brightness`（UInt8）、`/led/power`（Bool）
  - 发布 `/led/state`（String JSON `{connected, showing, error}`，transient local）
  - 上传一张要 1~3s，期间来多条只发最新的
  - 参数 `config/led.yaml`：`address`、`font_path`、`color`、`brightness`、`reconnect_interval`、`verbose`
- 给巡航用（STAGE2）：识别到人后 `ros2 topic pub --once /led/text std_msgs/msg/String "{data: '欢迎光临'}"`，或者节点里发同样的消息
- 字体：`cusong16.ttf` 是 LEDCanvas 安装包里的 16 点阵宋体，16 像素高最清楚。**有版权、仓库是公开的，没放进 git**；放到 `~/max_robot/fonts/cusong16.ttf`（本机已放）。找不到时按顺序退回 wqy-microhei / Noto Sans CJK / DroidSansFallback，都没有就报错。从安装包取：`unzip -j LEDCanvas-*.apk assets/fonts/cusong16.ttf -d ~/max_robot/fonts/`
- 依赖：`python3-pil`（apt）、`bleak`（pip，本机系统 Python 装的是 `pip3 install --user bleak==3.0.2`）

### 测试

- 单测 7 个（CRC、命令字节、分包、GIF 尺寸、文字滚动），全过：`cd ros_ws/src/led_display && PYTHONPATH=. /usr/bin/python3 -m pytest test/`
- 本机连真屏测过：亮度、发 192×192 的 GIF（转成 32×16、50 帧、34KB）、「hello 你好」滚动、`led_node` 收 `/led/text` + `/led/brightness` 后 `/led/state` 显示 `connected: true`
- **没测**：开关屏、速度、旋转、时钟、`/led/gif`、长时间挂着断线重连

### 上机器人（还没做）

10-25 机器人 192.168.1.124 能 ping 通但 ssh 超时，没上去看。上机器人前要先确认：
1. 机器人有没有蓝牙：`ls /sys/class/bluetooth`、`systemctl is-active bluetooth`、`bluetoothctl show`。RDK X5 没有就插 USB 蓝牙棒
2. 装依赖：`pip3 install --user bleak==3.0.2`（机器人是 Python 3.10，bleak 3.x 支持）、`sudo apt install python3-pil`
3. 拷字体到机器人 `~/max_robot/fonts/`
4. rsync，`make_remote.sh --packages-select led_display`，先 `ros2 run led_display led_cli -v brightness 30` 测通再起节点
5. 要的话加进网页后端 `config.yaml` 的进程列表（参照 `person`）

### 坑

- **扫不到任何蓝牙设备**（周围设备也一个都没有）：适配器卡在 discovering 状态，`bluetoothctl power off && bluetoothctl power on` 就好
- 屏和 BlueZ 连着时不再广播，`BleakScanner` 扫不到，库里会退回按地址直接连
- `package.xml` 注释里不能出现 `--`（XML 不允许），否则 colcon 把包识别成普通 python 包，不生成 ament 索引，`ros2 run` 报 `Package not found`
- 10-25 本机先做的独立版在 `~/ledctl`（自带 venv），和仓库里的 `ledctl.py` 一样，以仓库为准

## 2026-10-23：本地 /api/v1 与任务层

> 设计 `docs/superpowers/specs/2026-10-23-robot-api-v1-design.md`，实施计划 `docs/superpowers/plans/2026-10-23-robot-api-v1.md`（Task 1~9 已完成并提交，Task 10 上机验证没做）。**全部只在本机测过，还没 rsync 到机器人。**

### 做了什么

- **机器人身份**：`~/max_robot/robot.yaml`（`robot_id`、`name`、`api_tokens`），**不在仓库里**（rsync `--delete` 会覆盖仓库里的配置）。没有这个文件时后端照常起，`robot_id` 为 `unset-<hostname>`、`configured: false`。网页状态页「机器人身份」可设 id、名字、生成 / 删除 token（token 只在生成时显示一次）。文件权限 0600；文件坏了不会被覆盖写回
- **`/api/v1`**：统一返回 `{"ok": true, "data": ...}` / `{"ok": false, "code", "msg"}`，调用方看 `code`；认证 `Authorization: Bearer <token>` 或网页 cookie；所有返回带 `robot_id`。接口列表和错误码见 spec 第 5 节
- **任务层**（`backend/task_runner.py`，纯 Python 状态机）：`goto`（多点依次）、`guide`（限速单点，默认 0.15m/s）、`patrol`（按路线巡航，可 wait / resume，等待期间可插 goto/guide 子任务）。同时只有一个前台任务；下发前检查导航是否在跑、建图模式、定位分数、`map_id`、急停
- **ROS 连接**（`backend/ros_link.py`）：后端进程内的 rclpy 节点，用 NavigateToPose action 发导航、拿结果，取代原来子进程 `ros2 action send_goal`；限速发 `/speed_limit`（`nav2_msgs/SpeedLimit`）
- **地图标识**：`map_id` = 地图名，`version` = yaml+pgm 的 sha1 前 12 位。巡航路线存在 `<地图名>.annot.json` 的 `routes` 字段。切地图时结束正在跑的任务
- **软件急停**：`robot_bridge` 订阅 `/robot/estop`（Bool，transient local），true 时输出 0、平滑状态清零。后端 `POST /api/v1/estop` 取消所有任务并拒绝新任务，要手动 `/estop/release`；急停状态存文件，后端重启后仍在。ROS 没连上时急停接口报错（不会假装成功）。网页状态页可急停 / 解除。**只是软件保护，不替代遥控器和硬件急停**
- **旧接口**（`/api/points_goto`、`/api/nav/waypoints`、`/api/nav/cancel`）保留，内部改走任务层；网页上航点导航现在也是逐个单点 NavigateToPose，状态页不再出现「航点:」
- 事件推送 `WS /api/v1/events?token=<token>`：1Hz 状态 + `task_state`、`progress`、`person_found`、`waiting`、`resumed`、`wait_timeout`、`estop`

给上层（语音、平板、云）最常用的调用：

```bash
R=http://192.168.1.124:8000; H="Authorization: Bearer <token>"
curl -s -H "$H" -H 'Content-Type: application/json' -X POST $R/api/v1/guide -d '{"point": "A会议室"}'   # 返回 task_id
curl -s -H "$H" $R/api/v1/tasks/<task_id>     # 状态、剩余距离、预计时间
curl -s -H "$H" -X POST $R/api/v1/estop
```

### 配置（`backend/config.yaml` 的 `tasks:`）

- `min_score: 0.0`：定位分数门限，**0 = 不检查**，要上车看 `/localizer/score` 正常值后再定
- `wait_on_person: false`：巡航中发现人自动停下等待，人员检测没实测前**默认关**
- `guide_speed 0.15`、`person_distance 3.0`、`wait_timeout 120`、`person_cooldown 30`

### 测试

- 本机：`bash ros_ws/src/web/backend/tests/run.sh`（干净环境 + ROS + 仓库根 `.venv_web`；第一次要建 venv，命令在 run.sh 注释里），10-23 晚 88 个全过；`robot_bridge` 急停 gtest 在 `test_cmd_control`
- 上机验证（**全部没做**，会让机器人动，人要在场、遥控器在手边）：plan Task 10 Step 1~8
  1. rsync、`make_remote.sh --packages-select robot_bridge`、重启后端，日志里没有「任务层连不上 ROS」
  2. 状态页设 `robot_id`（spec 里举例用 `max-001`，还没正式定；设了就不能再改，上云后 MQTT 账号和 topic 都用它）、生成 token；`~/max_robot/robot.yaml` 权限 `-rw-------`
  3. 旧功能回归：点名导航、点航点、取消、切地图
  4. curl 下发 goto，`/api/v1/events` 看到 running → succeeded
  5. guide 限速：实际线速度应 ≤0.18。**超很多说明 Humble 的 MPPI 不认 `/speed_limit`**，改在 `ros_link.set_speed_limit` 里用 `ros2 param set /controller_server FollowPath.vx_max`
  6. 巡航：建路线 → patrol → wait → 插 guide → resume → cancel
  7. 急停：立即停车、任务 canceled、新任务返回 `ESTOPPED`、网页手动 cmd_vel 也不动；重启后端后仍急停；release 后起步平缓
  8. 看 `/localizer/score` 正常值和跟丢时的值，定 `min_score`

### 已知缺口

- ROS 服务 `/points/goto` 和 `/person/approach` 直接发导航，不经过任务层，任务层不知道它们发的目标（急停仍会让 bridge 停车）
- 剩余时间按「剩余距离 / 限速」粗估
- 后端重启时正在跑的任务直接中断

## 2026-10-23：云连通测试（进行中）

已定：**在自己的 ECS 上用 docker 自建 EMQX**（不用阿里云 IoT 平台）；目前只有一台机器人；云上**不做**实时视频和远程遥控。

ECS：阿里云华东1（杭州），实例 `i-bp126b3r9xltdbiti0d3`，Ubuntu 22.04，2 核 4G，40G ESSD，公网 IP **120.26.9.98**（非弹性 IP，释放重建会变），私网 172.23.98.134，100Mbps 峰值按流量计费，已装 docker 扩展。10-23 新建，**还没登录过**。

10-23 测试结果：
- 本机 → ECS：ping 通，0 丢包，延迟 31~121ms（平均 58）；端口只有 22 通，80/443/1883/8883/8083/18083 都不通（EMQX 没装 / 安全组没放行）
- 本机 ssh `root@120.26.9.98` 报 `Permission denied (publickey)`：ECS 上没有本机公钥
- 机器人 → ECS：没测成，当时机器人两个 IP（192.168.1.124 / 192.168.10.42）都连不上

下一步：
1. 控制台「远程连接」(Workbench) 登进去，把本机 `~/.ssh/id_ed25519.pub` 加进 `~/.ssh/authorized_keys`，确认用户名（root 还是 ecs-user）
2. ECS 上 docker 起 EMQX；安全组放行 TCP 1883（调试）/ 8883（正式，TLS），管理后台 18083 只放行自己的 IP
3. 机器人开机，ping、连 1883，然后机器人和 ECS 用 topic `robot/max-001/...` 互发一条消息；看机器人上有没有 `mosquitto_pub` / `paho-mqtt`
4. 再写云端的 spec（cloud_agent 只调本地 `/api/v1`，见 10-22 第一节「上云」）

还没定：MQTT 认证方式（用户名密码 / 每台证书）、TLS 证书来源、ECS 要不要换成弹性公网 IP 或绑域名、云端后端用什么写

## 2026-10-22：底盘控制闭环、速度估计、lio 去畸变、网页功能

> 本节改动已在 `745b9f1 等待模型ing` 提交，已 rsync 到机器人并编译、重启生效。

### 网络（先看这个）

- 机器人自带 Wi-Fi，已连路由器 `TP-LINK_BF09_5G`，**无线 IP 192.168.1.124**；有线 eth0 是 192.168.10.42
- 网页后端监听 0.0.0.0:8000，所以 Win 主机、平板连同一个 Wi-Fi 后直接开 `http://192.168.1.124:8000` 就行，**不用再拖网线**
- 拖着网线跑会被线拽住：10-22 实测同一指令速度忽快忽慢、后退测出正速度，都是线的问题
- 路由器 DHCP 最好给机器人绑定固定 IP；ssh/rsync 走无线时把 `rsync.sh` 和下面命令里的 IP 换成 192.168.1.124

### 改了什么

**底盘控制（`robot_bridge`）**
- `src/cmd_control.hpp`（新，纯函数，有单测）：
  - 前馈从直线改成实测 (u, 稳态速度) 查表：`cmd_wz_table_u/v`、`cmd_vx_table_u/v`。转向表是 10-14 阶跃实测点，前进表还是旧线性模型取的点，**待稳态实测替换**
  - 转向前馈分两种：原地转保留起步死区补偿；前进中（|vx|≥`cmd_moving_v_full`=0.1）不抬死区，小转向按比例输出，边走边转连续
  - 角速度 PI 闭环：陀螺 yaw_speed 反馈（扣 bias，轻 EMA），叠加在前馈上，`cmd_wz_closed_loop` 开关，陀螺 0.2s 无数据自动退回纯前馈
  - 线速度没有快反馈：用 `/lio_ekf_odom` 速度慢慢修正前馈增益 k，前进/后退各一个（底盘前后不对称：0.2m/s 指令前进 0.17、后退 0.23），k∈[0.8,1.3]；实测速度 < 指令×30% 视为失速（遥控接管/卡住），不调 k
  - 速度平滑改为 S 曲线（加速度 + 加加速度限制）：`cmd_vx_acc 0.4 / dec 0.6 / jerk 1.5`，`cmd_wz_acc 1.2 / dec 1.8 / jerk 5`
- 所有控制参数可 `ros2 param set /robot_bridge_node ...` 在线改
- 调参话题 `/robot/cmd_debug`（Float32MultiArray，50Hz，有订阅才发）：`[target_vx, cur_vx, meas_vx, u_vx, k_vx, target_wz, cur_wz, meas_wz, u_wz, i_wz]`

**速度估计（`lio_ekf_node`）**
- **之前 `/lio_ekf_odom` 的 twist 全是 0**，而 Nav2 controller 的 odom 就是它，MPPI 一直以为车是静止的
- 新增 `VelocityKf`（`lio_ekf.hpp`）：odom 系匀速 KF，只吃 lio 位置，dt 用扫描时间戳；输出车体系 twist.linear，twist.angular.z 用陀螺
- `q_vel_acc=0.05`：仿真里速度噪声 0.04m/s、阶跃滞后约 0.2s；稳态速度标准差约 0.1（bridge 用 0.15 做门限）
- lio 被拒帧（只转 yaw、平移没测）用 `pose.covariance[0]=1e6` 标记，速度估计跳过

**lio 高速跟踪（`lio_slam_node`）**
- 扫描去畸变 `Deskew`（`lio_math.hpp`）：雷达一圈 0.1s，1rad/s 时一帧首尾差 5.7°，4m 处错开 0.4m。按点的采集时刻用匀速模型补偿。合成测试（0.35m/s + 1rad/s）：去畸变前 ICP 误差 3cm/2.4°，去畸变后≈0
- **`deskew_reversed: true` 是按 sllidar 驱动反转数组推断的，没实测**。原地快转时墙反而更糊就改 false 对比
- 运动中（>0.05m/s）预测加匀速平移；静止不加（会把 ICP 噪声正反馈成漂移）；被拒帧速度每帧衰减 0.7
- 关键帧点集只算一次缓存

**Nav2（`nav2_params.yaml`）**
- 慢但顺：`vx_max 0.25`、`wz_max 0.8`，`ax_max/ax_min/az_max` 与 bridge 一致
- RotationShim `angular_dist_threshold` 0.6→1.0rad：只有大偏差才原地转，其余边走边转；原地转速 0.6
- MPPI 采样噪声 `vx_std 0.15 / wz_std 0.3`，加 `TwirlingCritic`（weight 10）抑制左右摆

**网页**
- 顶栏「速度」：目标/实际速度曲线（线速度、角速度两张图，蓝=目标、橙=实际），时间窗 10/30/60s、暂停、导出 CSV
- 相机和速度曲线改为地图与右侧面板之间的停靠栏，左边缘拖宽度
- 地图工具栏加 ⟲ / ⟳ 旋转 90°、点角度复位、Alt+滚轮 5° 细调；只改显示，发出的坐标仍是 map 系
- 控制页「导航」加点名搜索框：回车（同名或唯一匹配）或点列表项直接导航
- **标注/点位改存地图旁 `<地图名>.annot.json`**，地图目录拷走标注跟着走；旧 `~/max_robot/annotations/` 文件仍能读，下次保存写到新位置；地图目录不可写时退回旧目录

### 测试情况

- 本机单测：`robot_bridge/test_cmd_control` 8 个、`robot_nav` 的 `test_velocity_kf` / `test_lio_deskew` / `test_scan_matcher_2d` 共 10 个，全过
- 实车阶跃（脚本在机器人 `/tmp/motion_test.py`，重启会丢）：只有第一轮可信（之后网线缠上）：转向 0.3/0.6/1.0 开环 0.39/0.59/1.05，闭环 0.32/0.59/1.02
- **没实车验证的**：S 曲线平滑和边走边转的手感、去畸变方向、新 Nav2 参数、点名导航、标注存到地图旁
- 低速原地转（0.3rad/s）贴着死区，有黏滑，闭环追不满，可能要加大 `cmd_wz_ki` 或把原地转最低速度抬到能稳定转的值

### 已知问题

- controller_server 一直报 `Extrapolation Error ... map → base_footprint`（TF 比请求时刻晚约 57ms），lio TF 用的是扫描时间戳。`transform_tolerance` 0.5 兜住了，没影响控制，以后可以处理
- 遥控器优先级最高，没关时 MCU 不执行 PC 指令：表现为 bridge 日志里指令正常、实测速度 0

### 下一步：Win 主机 / 平板交互接口

> 10-23 已按这里的范围做成本地 `/api/v1`（见上面 10-23 第一节），API token 也做了。下面是当时定范围的记录；第 4 条人员定位结果的数据还没接。

已定：
- 传输：复用机器人 FastAPI 后端，加一组 `/api/v1` 接口。HTTP 请求/应答，WebSocket 推送状态和导航进度。网页、Win、平板共用
- 网络：机器人 Wi-Fi，Win 和平板连同一路由器
- 第一版功能：
  1. 点位查询 + 按名导航：列出/搜索点位；单点或多点依次导航；返回结果（到达/失败/取消）和进度（剩余距离、预计时间）
  2. 状态与控制：位姿、模式和地图、是否在导航、定位是否可靠（`/localizer/score`）；取消导航、急停
  3. 点位管理：新增/修改/删除，含"把当前位置存成点"
  4. 人员定位结果：先定格式（人的方位角、距离、置信度、时间戳），等 person_locator 第 3 步做完再接数据

还要定：
- 认证：网页现在是 cookie 登录；给 Win/平板建议加固定 API token（请求头带，配在 `config.yaml`），内网够用
- Win 端用什么语言、要不要写客户端示例（用户说先不写）
- 已有可复用的：`GET/POST/PATCH/DELETE /api/points`、`POST /api/points_goto`、`GET /api/status`、`POST /api/nav/cancel`；ROS 侧 `/points/{list,get,set,delete,goto}`。缺导航结果/进度回传（现在 points_goto 发出就返回）、急停、统一的错误码

### 再往后：上云（只是方案，没写代码）

需求：云端管理地图数据，下发 xy 目标点或控制指令。

**连接：机器人主动连云。** 机器人在路由器 NAT 后面，云连不进来。机器人上起一个常驻 `cloud_agent` 进程，开机主动连云并保持长连接。推荐 MQTT over TLS（每台机器人一套证书或密钥），可以用阿里云 IoT / 华为 IoTDA / AWS IoT，也可以自建 EMQX / Mosquitto：断线重连、QoS1 不丢、遗嘱消息报掉线，4G 弱网也能用。如果云端是自己写的后端，也可以改成机器人主动连 WebSocket，道理一样。

**指令和数据分开走：**

| 内容 | 通道 | 要点 |
|---|---|---|
| 目标点、按点名导航、取消、暂停 | MQTT 下行 | 带 `cmd_id`（去重）和有效期（过期不执行）；机器人先回 ack，导航结束再回结果 |
| 位姿、状态、导航进度、电量 | MQTT 上行 | 约 1Hz；不要把 `/scan`、`/tf` 推上云 |
| 地图（pgm / yaml / posegraph / annot.json） | HTTPS 对象存储，预签名 URL | 几 MB 不走 MQTT；MQTT 里只发"有新地图 + 版本 + 下载地址" |
| 遥控 | 尽量不走云 | 延迟 100~500ms 还会抖。必须做的话，保留 bridge 的 0.5s cmd_vel 超时停车 |

**坐标要和地图版本绑定（最容易踩的坑）。** xy 只在某一张地图里有意义，重新建图后原点和朝向都会变。
- 每张地图有 `map_id` + 版本（文件哈希）
- 下发 xy 必须带 `map_id@version`，和机器人当前地图对不上就拒绝并报错
- 优先按点名下发（"去 A 点"），由机器人本地查坐标。点位已经和地图存在一起（`<地图名>.annot.json`），正好配合

**安全判断留在本地，云只能"请求"：**
- 本地急停和遥控器优先级永远最高
- 定位不可靠（`/localizer/score` 低）时拒绝执行导航
- 云下发的速度上限只能比本地配置低
- 断网时，正在执行的任务按配置继续或原地停；恢复后补报结果

**和 Win / 平板共用一层。** `cloud_agent` 不直接操作 ROS，只调用本地 `/api/v1`。网页、Win、平板、云四个入口用同一套指令和状态逻辑。所以顺序是：**先做本地 `/api/v1`，云只是多一个 MQTT↔HTTP 转发器**。

开发阶段要从外网调试，可以先用 Tailscale / ZeroTier 组网直接访问网页和 ssh，只用于调试，不要当正式方案。

10-23 已确认：在自己的 ECS 上自建 EMQX；目前只有一台机器人；云上不做实时视频和远程遥控。进展见 10-23 第二节。

## 2026-10-22：BPU 模型 v2 + 人员跟踪 / 走到人面前

> 核心代码（detector/geometry/tracker/person_tracker_node、ApproachPerson.action）在 `ce97711 人脸识别`；之后加的网页调试、`/person/state`、approach_client、单测、相机外参在 `615cdad`。都已 rsync 到机器人，`robot_interfaces`、`person_locator` 已编译。模型细节见 `ros_ws/src/person_locator/MODEL_HANDOFF.md`

### 模型（调试版）

- 用网页连拍的 122 张照片重新校准，出了 v2：`~/rdk_x5_mapper/yolo26/model_output/`，第一版（棋盘图校准）留在 `model_output_v1_chessboard/`
- 板上对比浮点 ONNX（122 张，score≥0.35）：

  | | 召回 | 多检 | 框中心水平偏差 均值/P95 |
  |---|---|---|---|
  | v1 棋盘图 | 95/97 | 132 | 2.4 / 6.1px |
  | v2 真实照片 | 92/97 | 1 | 3.4 / 8.6px |

  v2 漏的都是原模型就只有 0.4~0.55 分的糊图、画面边缘的人。**这一版只用来调通流程，正式版要在实际工作环境拍照重新校准**（照片只有一个人、一种光照）
- 已装到机器人：`~/max_robot/models/yolo26s_seg_bpu.bin` + `yolo26s_seg_bpu_outputs.json`（v1/v2 对比用的副本在 `models/v1`、`models/v2`）
- 速度（`hrt_model_exec perf` profile）：整模型 117ms，其中 BPU 只有 24ms；两个注意力层的 Softmax 在 CPU 上算（15+15ms），前后量化/反量化约 43ms，子图间搬数据约 13ms
- v3：`~/rdk_x5_mapper/yolo26/config_v3.yaml` 用 `node_info` 把两个 Softmax 放到 BPU（int16），输出到 `model_output_v3/`。`node_info` 放在 `calibration_parameters` 下报 `Wrong key`，已挪到 `model_parameters` 下，**还没跑**。命令：
  ```bash
  sudo docker run --rm -v ~/rdk_x5_mapper:/workspace openexplorer/ai_toolchain_ubuntu_20_x5_cpu:v1.2.8-py310 bash -c \
    'cd /workspace/yolo26 && hb_mapper makertbin --model-type onnx --config config_v3.yaml > /dev/null 2>&1; grep -iE "Wrong key|SchemaError|Softmax" hb_mapper_makertbin.log | tail -4; tail -1 hb_mapper_makertbin.log' \
    && sudo chown -R $USER:$USER ~/rdk_x5_mapper/yolo26
  ```
  还报错就去容器里 horizon_nn 源码 grep `node_info` 看 schema 写法
- 原来的 `rdk_x5_mapper` 容器已经没了，现在都用 `docker run --rm` 临时起（镜像还在）

### 人员跟踪节点 `person_tracker`

`ros2 run person_locator person_tracker --ros-args --params-file .../config/person_tracker.yaml`，网页后端进程名 `person`（不在 autostart，状态页手动启动）。要 camera、base、导航都在跑（跟踪系是 `map`）

- 定位：检测框左右边缘去畸变 → 方位扇形（框宽 ×0.6）→ 激光扇形内距离取 20% 分位 → 所在激光簇的质心往后推 0.12m（激光只打到前表面）→ 人在 map 下的位置
- 跟踪（`tracker.py`）：匀速卡尔曼。轨迹只由相机检测创建；之后激光簇（宽 0.1~1.0m）也能更新，所以人走远检测不到时还能跟。丢失条件：2s 没任何更新；或者人在相机视野内 5m 以内，相机却 3s 没看到（防止轨迹漂到柱子上）
- 锁定：开始时锁离机器人最近的人，中途有更近的人也不换；目标丢了再锁当前最近的
- 相机外参：相机在雷达正上方 0.72m，`base_link→camera_link` 改为 `0.25 0 0.62`（robot/rviz launch）。**相机和雷达的相对 yaw 默认 0，没标定过**
- 检测只取 person 通道、不算 mask（`detector.py`），1280x720 的 jpeg 按 1/2 直接解码成 640x360，省掉缩放。板上和批量测试结果一致（21 张框数全对，偏差中位 6.6px）
- 实测板子负载很高（load 16，导航全开），检测约 180ms/帧、4Hz

### 走到人面前 `/person/approach`

- action `robot_interfaces/action/ApproachPerson`：goal `distance`（默认 3m）、`timeout`、`search_timeout`（默认 5s 内要看到人）；feedback `state`（searching / approaching / arrived / lost）、目标 id、人的位置和距离
- 目标点在「机器人→人」连线上离人 distance 处，车头朝人；已经在 distance 以内就原地转向人，不后退
- 参数 `face_front`（运行中可改，每次开始时读）：
  - `false`：导航中人移动超过 0.5m 就更新目标点
  - `true`：锁定后用前 3 次相机观测平均出人的位置并**记住**，直到这次导航结束都按记住的位置走。人的朝向现在假设为面朝机器人（只有人体框，没有人脸/朝向）；以后换人脸或 pose 模型只改 `_facing()`
- 调用方式：
  - 命令行：`ros2 run person_locator approach_person --distance 3`
  - Python：`from person_locator.approach_client import approach_person; ok, msg = approach_person(node, 3.0)`（node 要在 executor 里 spin）
  - ROS：`ros2 action send_goal /person/approach robot_interfaces/action/ApproachPerson "{distance: 3.0}" --feedback`
  - 网页调试用服务：`/person/approach_start`、`/person/approach_cancel`（std_srvs/Trigger，按当前参数）
- 中途目标丢了会继续开往最后的目标点，结果里注明

### 网页调试

- 控制页「人员跟随」：face_front 开关、停在离人多远、开始/取消、状态、记住的位置、检测频率/耗时/测到距离的框数、轨迹列表
- 地图图层「人员跟踪」：橙圈=轨迹、绿圈=锁定的目标、**红点=记住的位置**（导航结束后变淡保留，方便对比）、粉箭头=导航目标
- 数据来源 `/person/state`（std_msgs/String JSON，5Hz）；参数通过 `/person_tracker/set_parameters` 改。RViz 可看 `/person/markers`

### 实测步骤（还没做过）

1. 网页状态页启动 `person`，控制页「人员跟随」显示「在线」
2. 人站在机器人前 2~4m：轨迹列表应出现一个人，「测到距离」不为 0，地图上橙圈和激光点里的人重合
3. 「测到距离」一直是 0：多半是方位不对，激光扇形没扫到人。先查相机内参（fx=2770 对应只有 26° 视场，不像真的）和相机相对雷达的 yaw
4. 橙圈和激光里的人左右错开：调 `robot.launch.py` 里相机的 yaw
5. 点「开始」，看能不能停在人前 3m、车头朝人；再分别试 face_front 开/关、人走动、人走出画面

### 测试

- 纯逻辑单测 23 个（几何、跟踪、解码），全过：`cd ros_ws/src/person_locator && PYTHONPATH=. /usr/bin/python3 -m pytest test/`（用系统 python，不要用 conda 的）
- 本机和机器人都编译通过，节点在机器人上跑了几分钟没出错（期间修了 Marker 字段类型导致的崩溃）

## 2026-10-21：网页相机窗口 + 真机在线标定

目标：做相机真机标定（人员定位第 1 步）。机器人上没有显示器，所以把标定流程搬进网页，在相机浮窗里操作。

### 已完成

- 相机设备按 by-id 固定：`/dev/v4l/by-id/usb-AX_USB2.0_AX_USB2.0-video-index0`（index1 是元数据节点，打不开图像）。实测 MJPG 1280x720 约 26fps。串口原本就是 by-id，没改
- `person_locator/camera_node.py`：MJPG 原始码流直接转发，不解码
  - `/camera/image_raw/compressed`：全分辨率
  - `/camera/preview/compressed`：1/2 分辨率、10Hz，有订阅者才编码，给网页用
  - `/camera/camera_info`：`~/max_robot/calib/camera_info.yaml` 存在才发，文件变了自动重载
  - 读帧失败约 1s 会自动重开相机
- `person_locator/calib_node.py`：在线标定，复用 `calibrate.py` 的算法
  - `/calib/preview/compressed`：叠加角点和已覆盖区域
  - `/calib/status`：JSON，2Hz
  - 服务 `/calib/{capture,calibrate,save,reset}`（Trigger）和 `/calib/auto`（SetBool）
  - 标定在后台线程跑；保存时先写 tmp 再 rename，旧文件留 `.bak`，原图存到 `~/max_robot/calib/images/`
- `person_locator/config/camera.yaml`：两个节点的参数，棋盘 8x11 内角点、25mm
- `calibrate.py`：`check_pose_diversity` 改为返回 `(ok, msgs)`，命令行用法不变
- web 后端
  - `config.yaml` 新增进程 `camera`、`calib`，`camera` 加入 autostart
  - 自检里加了相机设备
  - `stack.py` 用 `STANDALONE` 统一管理可单独启动和重启的进程
- web 前端
  - 新增 `components/CameraWindow.vue`：可拖动、可缩放的浮窗，有「预览 / 标定」两种模式，标定模式下有采集、自动、标定、保存、清空按钮，结果显示 RMS、fx/fy/cx/cy、D、视场和警告
  - 顶栏加「相机」按钮；`lib/ros.js` 加 `callService`；状态页能重启 camera/calib
  - 已 `npm run build`
- 已 rsync 到机器人，`make_remote.sh --packages-select person_locator robot_interfaces` 编译通过
- 后端已在机器人上用 `setsid nohup bash ros_ws/src/web/start.sh > /tmp/max_ui.log` 起来，uvicorn 和 camera_node 进程都在

### 未验证 / 待做

1. ~~网页相机预览、标定、保存~~：用户已在实机上标完；结果已拷回 `person_locator/config/camera_info.yaml`，**但 fx=2770、RMS 1.07 可疑**，详见 `ros_ws/src/person_locator/MODEL_HANDOFF.md` 第四节
2. 之后新增：网页相机「拍照 / 连拍 / 下载 zip」，存到 `~/max_robot/captures/`（camera_node `/camera/snapshot` + 后端 `routers/captures.py`），实机测过
3. **模型部分（YOLO26-seg 转 X5 BPU）单独写在 `ros_ws/src/person_locator/MODEL_HANDOFF.md`**，接手模型先看那份。~~第一版用棋盘图校准~~：10-22 已用真实照片出了 v2 并上板，见上面 10-22 第二节
5. calib_node 的 CPU 占用没测过（每帧都要全尺寸解码加找角点）。卡的话降低处理帧率，或者只在 1/2 图上检测
6. ~~相机外参是假值~~：10-22 按实测改为雷达正上方 0.72m（`0.25 0 0.62`）；**相对 yaw 还没标**
7. ~~本轮和上一轮的改动都还没 git commit~~：已在 `30915ed camera` 提交
8. ~~人员定位第 2、3 步~~：10-22 完成第一版（YOLO26s-seg 人体检测 + 激光取距离 + 跟踪 + 走到人面前），见上面

### 远程操作的坑

- 本机 ssh/scp 会加载 miniconda 的 OpenSSL 报 version mismatch，要用 `env -u LD_LIBRARY_PATH PATH=/usr/bin:/bin /usr/bin/ssh sunrise@192.168.10.42 ...`（rsync.sh 里已经这样处理了）
- ssh 里后台起服务要 `setsid nohup ... < /dev/null &`，否则 ssh 会一直挂着不退出

## 接手后第一件事

10-23 之前的代码都已提交（`git status` 里 `ros_ws/src/3rdparty/` 下的 libpointmatcher、pangolin、spdlog 未跟踪，不是项目改动，别加进去）。10-25 新增的 `ros_ws/src/led_display/` 和本文件的改动**还没提交**；仓库根的 `Weixin Image_*.png` 是需求截图，也没跟踪。要做的是把 10-23 的代码同步上机器人：

```bash
# 本机（rsync.sh 里是有线 IP 192.168.10.42，走 Wi-Fi 时改成 192.168.1.124）
cd /home/lsy/cs_project/robot && bash rsync.sh
# 机器人：cd ~/max_robot/ros_ws && bash make_remote.sh --packages-select robot_bridge
# 机器人上重启后端：pgrep -f "uvicorn main:app" 拿 PID 再 kill（不要 pkill -f），然后
#   setsid nohup bash ~/max_robot/ros_ws/src/web/start.sh > /tmp/max_ui.log 2>&1 < /dev/null &
```

然后按 10-23 第一节「上机验证」逐项测。10-23 晚机器人两个 IP 都连不上，开机后先确认 IP（`ip -br addr`），Wi-Fi 的 IP 可能因 DHCP 变了。

登录：用户名 `max_robot`，密码默认也是 `max_robot`（`web/backend/config.yaml` 的 `auth.password`，部署前要改）。

## 实机待验证清单（10-15 那批）

1. ~~建图保存~~、~~点位~~、~~rosbridge 只听本机~~、~~自动初始位姿~~：后来实际用过，没再报问题
2. **导航摇摆**：参数 10-22 又改过（RotationShim 阈值 1.0rad、TwirlingCritic），见 10-22 第一节
3. **性能**：`/map`、`/scan` 走后端 WebSocket 代理在 ARM 上卡不卡，没专门测过

## 10-15 那两轮改了什么（存档）

### 建图保存失败
`web/backend/routers/stack.py`：原来判断 `data=0`，SaveMap 实际返回 `result=0`，导致成功也报失败，posegraph 也没存。已改为 `result=0`，超时 20s → 45s，serialize_map 失败只写日志。

### 导航时"左转一下右转一下"
原因：大角度转向时 MPPI 采样少（600 条、单次迭代），叠加 bridge 转向死区（小角速度被抬到约 0.45rad/s）和 0.1~0.35s 指令滞后，wz 正负来回跳。
改法：`robot_nav/config/nav2_params.yaml` 中 `FollowPath` 改为 `RotationShimController`，`primary_controller` 为 MPPI，偏差超过 0.6rad 先以 0.8rad/s 原地转正。MPPI 参数未动。

### 绘图标注与点位
- 存储：`~/max_robot/annotations/<地图名>_<hash>.json`，每张地图一个文件，含 `shapes` 和 `points`。`web/backend/annot_store.py` 负责读写（fcntl 文件锁，网页和 ROS 节点共用）
- 形状：直线、箭头、折线、多边形、矩形、圆、手绘、文字；只做标注，**不影响导航**
- 前端：`lib/annot.js`（状态、自动保存、撤销）、`lib/draw.js`（渲染/命中测试）、`components/AnnotPanel.vue`（标注页）、`MapView.vue`（绘图/标点/选择/擦除工具）
- REST：`GET/POST /api/points`、`GET/PATCH/DELETE /api/points/{名字或id}`、`POST /api/points_goto {"names": [...]}`、`GET /api/annotations`、`PUT /api/annotations/shapes`
- ROS：新包 `ros_ws/src/robot_interfaces`（`NamedPoint.msg` + 5 个 srv），节点 `web/ros_nodes/points_server.py`，服务 `/points/{list,get,set,delete,goto}`。`map` 留空 = 当前导航地图。由后端 `autostart` 里的 `points` 进程拉起
- 详细用法见 `ros_ws/src/web/README.md`

## Web UI 结构速览

```
web/
  start.sh                 一键启动（只起后端，其余由后端按 config.yaml autostart 拉起）
  max_nav_robot.service    systemd 模板
  backend/
    config.yaml            端口、登录、地图目录、进程命令、autostart
    main.py                FastAPI 入口 + 登录中间件
    auth.py                HMAC cookie 登录（密钥每次启动随机）
    process_mgr.py         进程组管理、日志缓冲、一次性 ros2 命令
    maps.py / state.py     地图搜索、默认地图/初始位姿持久化
    annot_store.py         标注与点位存储
    routers/               stack(模式/地图/导航) annotations commands diag rosproxy(/ros 代理)
    static/                前端构建产物（npm run build 输出）
  frontend/src/            Vue 3 源码（lib/person.js + components/PersonPanel.vue：人员跟随调试）
  ros_nodes/points_server.py
```

改前端后：`cd ros_ws/src/web/frontend && npm install && npm run build`，再 rsync。

## 已知坑

- **本机 colcon 会被 miniconda 的 Python 3.14 劫持**，生成的 ROS 接口 import 报 `rosidl_typesupport_c` 错。编译接口包要用干净环境：
  `env -i HOME=$HOME PATH=/usr/bin:/bin bash -c 'source /opt/ros/humble/setup.bash && colcon build --packages-select robot_interfaces'`
- ssh 里 `pkill -f xxx` 会把 ssh 命令自己杀掉，用 PID 或脚本文件
- `timeout ros2 launch` 超时后子节点会变孤儿继续占串口（雷达报 `SL_RESULT_OPERATION_TIMEOUT`）。网页后端按进程组停止，不会有这个问题
- 串口用 by-id 路径，ttyUSB0/1 上电会对调
- 雷达 x 轴朝车体左侧，`base_link→laser` yaw=+90°；MCU `Wz>0` 是顺时针，bridge `cmd_wz_sign=-1`
- 安全：走明文 HTTP，只适合内网，不要把 8000 映射到公网；密码记得改。`/person/approach_start` 也走这个代理，能让机器人动，同样只能内网用
- 本机跑 Python 单测用 `/usr/bin/python3`：conda 环境里 cv2 和 numpy 2 不兼容
- 机器人上 `pkill -f person_tracker` 会把 ssh 自己杀掉，用 `pgrep -f lib/person_locator/person_tracker` 拿 PID 再 kill

## 遗留 / 以后可做

- 雷达点云稀少时 ICP 退化、里程计漂移（老问题，未处理）
- 形状目前纯标注；以后要"禁行区"可以把多边形写进 costmap（keepout filter）
- 网页没有 HTTPS；机器人后端重启需重新登录
