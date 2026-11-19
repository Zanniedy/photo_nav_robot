# robot_vio

朝天相机、底盘 IMU 与激光里程计融合。在线节点为 `fusion_odom_node`，离线工具为 `vio_replay`。

## IMU 异常值拒绝

在线融合与离线回放共用估计器入口，在初始化、零偏估计和预积分前检查每帧 IMU：

| 参数 | 默认值 | 含义 |
| --- | ---: | --- |
| `imu_max_linear_acc` | 5.0 m/s² | 去除估计重力后的三轴运动加速度模长上限 |
| `imu_max_gyro_norm` | 1.0 rad/s | 三轴角速度向量模长上限，约 57.3°/s |

初始化后，用最近优化姿态和已接受的陀螺数据传播重力方向，仅对门控计算去重力加速度；
实际预积分仍使用含重力的原始有效测量，不会重复去重力。
初始化前尚无可信重力方向，只检查 `abs(norm(acc) - 9.81) <= 5`；这只是必要条件，不能区分所有水平加速与倾斜，启动时仍须静止。
任一门限超限、时间戳或任一测量分量为 NaN/Inf、时间戳不大于上一有效帧时，整帧拒绝。
等于上限的有效帧仍接受；拒绝不更新最新有效 IMU，也不裁剪异常值或写入零测量。
原始 `/robot/imu` 话题和底盘控制链路不变，此处只保护 `robot_vio` 的融合输入。
参数在 `config/fusion_odom.yaml` 中配置，必须为有限正数，在线修改后需重启融合节点；
离线可用 `imu_max_linear_acc=5 imu_max_gyro_norm=1` 覆盖。

累计拒绝数通过 `/fusion/state` 的 `imu_rejected` 输出，并有节流告警；离线回放在结束时打印计数。
默认值按当前机器人的运动限值设置，不是 IMU 标定结果，也不能消除阈值内的零偏或漂移。
角速度门限参照当前导航配置的 1 rad/s 上限；若修改底盘工作范围，应同步调整并重新验证。
拒绝造成的采样间隔沿用原预积分策略；本改动不提供连续断流后的恢复或定位健康保证。

## 离线学习型前端实验

本实验只修改离线回放入口，不改变在线节点、导航输出、默认配置或因子图算法。

三个对照前端：

| 名称 | 检测与跟踪 | 后端 |
| --- | --- | --- |
| `klt` | 原有 C++ 角点检测、KLT、往返检查和 RANSAC | 原有 GTSAM 估计器 |
| `xfeat` | 预训练 XFeat，逐帧描述子互近邻匹配、余弦相似度门限、RANSAC | 同上 |
| `xfeat_klt` | XFeat 补点，KLT 连续跟踪；8×8 网格、15px 最小间隔 | 同上 |

XFeat 来自 [verlab/accelerated_features](https://github.com/verlab/accelerated_features)，依赖仓库许可证为 Apache-2.0。
本次使用提交 `e92685f57f8318b18725c5c8c0bd28c7fe188d9a` 的 `weights/xfeat.pt`，没有训练或微调。
代码和权重放在仓库外，不作为本项目原创实现提交。生成器不会联网下载，也不会打开相机或发送运动指令。

### 环境与模型

需要 Python 的 PyTorch、NumPy、OpenCV、PyYAML、tqdm；汇总绘图另需 Matplotlib。
本次使用 `/usr/bin/python3`，CPU 推理，PyTorch 2.4.1、OpenCV 4.7.0、NumPy 1.21.5。
C++ 回放使用现有 ROS 2 / GTSAM / OpenCV 构建环境；本次 C++ OpenCV 为 4.5.4。

```bash
MODEL_DIR=/tmp/robot-xfeat
git clone https://github.com/verlab/accelerated_features.git "$MODEL_DIR"
git -C "$MODEL_DIR" checkout e92685f57f8318b18725c5c8c0bd28c7fe188d9a

source /opt/ros/humble/setup.bash
cd ros_ws
colcon build --packages-select robot_vio
cd ..
```

### 导出与回放

以下命令在仓库根目录执行。`DATA` 必须包含已转换的 IMU、里程计 CSV、`frames.csv` 和 `frames/*.jpg`。
标定与外参读取 `config/fusion_odom.yaml`；内参文件仍在每台机器自己的 `~/max_robot/calib/`。
输出目录必须是新目录，避免覆盖已有实验。

```bash
DATA="$HOME/max_robot/vio_data/run3"
OUT="$PWD/ros_ws/log/xfeat_trial/run3"
CONFIG=ros_ws/src/processing/robot_vio/config/fusion_odom.yaml

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 \
  ros_ws/src/processing/robot_vio/scripts/xfeat_tracks.py "$DATA" \
  --repo "$MODEL_DIR" --output "$OUT/xfeat" --top-k 192

OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 \
  ros_ws/src/processing/robot_vio/scripts/xfeat_tracks.py "$DATA" \
  --repo "$MODEL_DIR" --output "$OUT/xfeat_klt" --top-k 192 --tracking klt

for FRONTEND in klt xfeat xfeat_klt; do
  EXTRA=()
  if [ "$FRONTEND" != klt ]; then EXTRA+=("features_dir=$OUT/$FRONTEND/tracks"); fi
  for MODE in lio visual_imu; do
    USE_LIO=true
    if [ "$MODE" = visual_imu ]; then USE_LIO=false; fi
    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 ros_ws/build/robot_vio/vio_replay \
      "$DATA" "$CONFIG" "${EXTRA[@]}" "use_lio=$USE_LIO" \
      opencv_threads=1 seed=7 loop_enable=false \
      "output_csv=$OUT/${FRONTEND}_${MODE}.csv" > "$OUT/${FRONTEND}_${MODE}.log" 2>&1
  done
done

MPLCONFIGDIR=/tmp/robot-vio-matplotlib /usr/bin/python3 \
  ros_ws/src/processing/robot_vio/scripts/summarize_frontends.py "$PWD/ros_ws/log/xfeat_trial"
```

录制下一段数据时不要直接照搬“停止融合节点后开车”的旧脚本流程：融合节点可能正是导航 TF 的唯一发布者。
应先停止自主任务，并明确录制时底盘控制、里程计和 TF 的独立来源。

### 文件协议与诊断

- `tracks/000123.csv`：对应原始图像序号，表头 `id,x,y,age`；坐标为原始畸变像素，C++ 使用相同内参去畸变。
- 特征 ID 跨帧保持；丢失后重新检测分配新 ID。无点帧仍写表头，缺少文件则回放失败，不静默伪装为无特征。
- `metadata.json`：记录模型来源、提交、权重校验和、配置、版本及导出参数。
- `frontend.csv`：真实的 Python 特征提取、匹配、轨迹维护耗时；不含解码与文件写入。
- `output_csv=...`：避免覆盖原始数据目录的 `vio_replay.csv`。
- `*.csv.frontend.csv`：逐帧记录点数、延续轨迹数、轨迹年龄、关键帧、重置及耗时，包括尚未完成初始化的帧。
- `summary.json` / `summary.csv`：关键帧地标、视觉因子、重置、前端平均/中位/P95 耗时。
- `trajectories.png`：按重置分段的轨迹图，不是真值精度图。

若导出使用 `--frame-skip N`，回放也必须设置 `frame_skip=N`。
外部特征回放显示的 `frontend_ms` 只是 CSV 读取与去畸变开销，不包含网络推理；汇总器会改用生成器的真实耗时。
混合版并非每帧运行网络，必须同时看平均值、P95 和调用比例，不能只用低延迟的中位数宣称实时。

### 测试

```bash
/usr/bin/python3 -m pytest -q -p no:cacheprovider ros_ws/src/processing/robot_vio/test/test_xfeat_tracks.py
ros_ws/build/robot_vio/test_feature_tracks
ros_ws/build/robot_vio/test_vio_estimator
```

这些测试不下载模型。首次实验结论见 [2026-11-06 实验记录](../../../../docs/xfeat-2026-11-06.md)。
