#!/usr/bin/env bash
# 开环 [-1, 1] 映射与底盘动力学数据集专用录包脚本
#
# 完整录制：
#   1) 控制量（带主机时间戳）:
#        /robot/cmd_raw_u   开环直通原始摇杆量 (u_vy, u_wz ∈ [-1, 1])
#        /cmd_vel           闭环速度指令 (vx, wz)
#        /localization_gate/input_cmd_vel  规划 MPC 下发给 gate 的原始速度指令
#        /robot/cmd_debug   robot_bridge 50Hz 实际下发给 MCU 的精确 u_vx/u_wz/meas_wz 等 10 字段
#        /robot/chassis_state  快慢双层 6D EKF 状态/扰动/在线延迟与能力边界 (16 字段)
#        /planning/mpc_debug   MPC 追踪参考、误差、扰动与求解耗时诊断 (16 字段)
#        /planning/local_path  MINCO 局部参考轨迹
#   2) IMU 与角速度:
#        /robot/imu         200Hz 底盘原始 IMU（3 轴加速度 + 3 轴角速度）
#        /robot/yaw         100Hz 扣零偏航向角
#        /robot/yaw_speed   100Hz 陀螺角速度
#        /input/imu         时间规范化 IMU
#   3) 雷达数据:
#        /sensors/raw/lidar 10Hz MID-70 原始 CustomMsg
#        /input/lidar       10Hz 时间规范化 PointCloud2
#        /input/status      时间锚定与丢帧诊断
#   4) 实际位姿/速度与标定外参:
#        /processing/odometry  zhao_lio 实时位姿 + 线速度 + 角速度（若未起 LIO，拉回本机用 zhao_lio_replay 亦可离线恢复）
#        /tf  /tf_static       含整车 3D 杆臂标定外参
#
# 用法示例：
#   bash ~/max_robot/record_openloop_bag.sh --tag openloop_v1
#   bash ~/max_robot/record_openloop_bag.sh --tag openloop_v1 --duration 180 --note "地砖 电量85% Max_robot_root开环"

set -euo pipefail

TAG="openloop"
OUT_ROOT="${HOME}/max_robot/bags"
DURATION=0
SKIP_CHECK=false
STORAGE="sqlite3"
NOTE=""
GEOMETRY_FILE=""
CALIBRATION_FILE="${HOME}/max_robot/config/extrinsics_valid.yaml"

usage() {
  cat <<'EOF'
用法: record_openloop_bag.sh [选项]

选项:
  --tag <名称>             包名标签（默认: openloop）
  --out-dir <目录>         输出根目录（默认: ~/max_robot/bags）
  --duration <秒>          自动停止时长，0 表示一直录直到 Ctrl+C（默认: 0）
  --storage <sqlite3|mcap> rosbag 存储后端（默认: sqlite3）
  --note <备注>            写入 meta.json 的工况备注（如地面材质、电量）
  --skip-check             跳过录前话题体检
  -h, --help               显示本帮助
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --tag)              TAG="$2"; shift 2 ;;
    --out-dir)          OUT_ROOT="$2"; shift 2 ;;
    --duration)         DURATION="$2"; shift 2 ;;
    --storage)          STORAGE="$2"; shift 2 ;;
    --geometry-file)    GEOMETRY_FILE="$2"; shift 2 ;;
    --calibration-file) CALIBRATION_FILE="$2"; shift 2 ;;
    --note)             NOTE="$2"; shift 2 ;;
    --skip-check)       SKIP_CHECK=true; shift ;;
    -h|--help)          usage; exit 0 ;;
    *)
      echo "[错误] 未知参数: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
set +u
if [[ -f "${HOME}/max_robot/env_mid70.sh" ]]; then
  # shellcheck disable=SC1091
  source "${HOME}/max_robot/env_mid70.sh"
elif [[ -f "/opt/ros/humble/setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "/opt/ros/humble/setup.bash"
  for ws_setup in \
    "${SCRIPT_DIR}/../ros_ws/install_mid70/setup.bash" \
    "${SCRIPT_DIR}/../ros_ws/install/setup.bash"; do
    if [[ -f "${ws_setup}" ]]; then
      # shellcheck disable=SC1090
      source "${ws_setup}"
    fi
  done
fi
set -u

if ! command -v ros2 >/dev/null 2>&1; then
  echo "[错误] 未找到 ros2 命令，请先 source ROS 2 环境。" >&2
  exit 1
fi

TOPICS=(
  # 控制量与自适应 6D EKF / MPC 闭环诊断
  "/robot/cmd_raw_u"
  "/cmd_vel"
  "/localization_gate/input_cmd_vel"
  "/robot/cmd_debug"
  "/robot/chassis_state"
  "/planning/mpc_debug"
  "/planning/local_path"
  # IMU 与角速度
  "/robot/imu"
  "/robot/yaw"
  "/robot/yaw_speed"
  "/input/imu"
  # 雷达数据
  "/sensors/raw/lidar"
  "/input/lidar"
  "/input/status"
  # 实际运动量与外参 TF
  "/processing/odometry"
  "/tf"
  "/tf_static"
)

if [[ "${SKIP_CHECK}" != "true" ]]; then
  echo "[体检] 正在检查核心传感器与控制调试话题..."
  for t in "/robot/imu" "/robot/yaw_speed" "/sensors/raw/lidar" "/input/imu" "/input/lidar" "/robot/cmd_debug"; do
    if ! timeout 12s ros2 topic echo --once --no-arr --qos-reliability best_effort "${t}" >/dev/null 2>&1; then
      echo "[警告] 12 秒内未收到 ${t} 的实际消息帧！" >&2
      echo "       请确认 max-robot-gateway.service 已运行（sudo systemctl status max-robot-gateway.service）。" >&2
      echo "       如确认无需等待，可加 --skip-check 跳过体检。" >&2
      exit 1
    fi
    echo "  ✓ ${t} 正常"
  done
  if ros2 topic list 2>/dev/null | grep -qx "/robot/chassis_state"; then
    echo "  ✓ /robot/chassis_state 在线（6D EKF 扰动/延迟/在线能力将一并录包）"
  fi
  if ros2 topic list 2>/dev/null | grep -qx "/processing/odometry"; then
    echo "  ✓ /processing/odometry 在线（实时 LIO 位姿与速度将一并录包）"
  else
    echo "  ℹ /processing/odometry 当前未开（无妨：本包已完整录制 /input/imu + /input/lidar，离线回放 zhao_lio_replay 可精确还原实际速度与位姿）"
  fi
fi

STAMP="$(date +%Y%m%d_%H%M%S)"
SAFE_TAG="$(printf '%s' "${TAG}" | tr -cs 'A-Za-z0-9._-' '_')"
RUN_DIR="${OUT_ROOT%/}/openloop_${SAFE_TAG}_${STAMP}"
BAG_DIR="${RUN_DIR}/bag"
SNAP_DIR="${RUN_DIR}/config_snapshot"
mkdir -p "${SNAP_DIR}"

if [[ -z "${GEOMETRY_FILE}" ]]; then
  for cand in \
    "${HOME}/max_robot/config/vehicle_geometry.yaml" \
    "${SCRIPT_DIR}/../ros_ws/src/bringup/robot_bringup/config/vehicle_geometry.yaml"; do
    if [[ -f "${cand}" ]]; then
      GEOMETRY_FILE="${cand}"
      break
    fi
  done
fi

COPIED_CONFIGS=()
for cfg in "${GEOMETRY_FILE}" "${CALIBRATION_FILE}"; do
  if [[ -n "${cfg}" && -f "${cfg}" ]]; then
    cp -f "${cfg}" "${SNAP_DIR}/$(basename "${cfg}")"
    COPIED_CONFIGS+=("$(basename "${cfg}")")
  fi
done

python3 - "${RUN_DIR}/meta.json" "${SAFE_TAG}" "${STAMP}" "${STORAGE}" "${DURATION}" "${NOTE}" "${TOPICS[*]}" "${COPIED_CONFIGS[*]:-}" <<'PY'
import json, socket, sys, time
out_path, tag, stamp, storage, duration, note, topics_s, cfgs_s = sys.argv[1:9]
meta = {
    "tag": tag,
    "started_at": stamp,
    "started_unix": round(time.time(), 3),
    "hostname": socket.gethostname(),
    "dataset_type": "openloop_control_and_sensors",
    "storage": storage,
    "duration_limit_s": float(duration),
    "note": note,
    "topics": topics_s.split() if topics_s.strip() else [],
    "config_snapshots": cfgs_s.split() if cfgs_s.strip() else [],
}
with open(out_path, "w", encoding="utf-8") as f:
    json.dump(meta, f, ensure_ascii=False, indent=2)
PY

echo "================================================================"
echo "  开环控制 + 传感器全量录包开始"
echo "  输出目录 : ${RUN_DIR}"
echo "  控制话题 : /robot/cmd_raw_u  /cmd_vel  /robot/cmd_debug"
echo "  角速度/IMU: /robot/imu  /robot/yaw  /robot/yaw_speed  /input/imu"
echo "  雷达/里程: /sensors/raw/lidar  /input/lidar  /processing/odometry  /tf*"
echo "  配置快照 : ${COPIED_CONFIGS[*]:-无}"
echo "  停止方式 : 按 Ctrl+C 安全落盘"
echo "================================================================"

RECORD_PID=""
cleanup() {
  if [[ -n "${RECORD_PID}" ]] && kill -0 "${RECORD_PID}" 2>/dev/null; then
    echo ""
    echo "[收尾] 正在通知 ros2 bag 安全落盘..."
    kill -INT "${RECORD_PID}" 2>/dev/null || true
    wait "${RECORD_PID}" 2>/dev/null || true
  fi
}
trap cleanup INT TERM

ros2 bag record -s "${STORAGE}" -o "${BAG_DIR}" "${TOPICS[@]}" &
RECORD_PID=$!

if [[ "${DURATION}" -gt 0 ]]; then
  (
    sleep "${DURATION}"
    if kill -0 "${RECORD_PID}" 2>/dev/null; then
      echo ""
      echo "[定时] 已达 ${DURATION}s，自动停止录制..."
      kill -INT "${RECORD_PID}" 2>/dev/null || true
    fi
  ) &
  TIMER_PID=$!
  wait "${RECORD_PID}" || true
  kill "${TIMER_PID}" 2>/dev/null || true
else
  wait "${RECORD_PID}" || true
fi

trap - INT TERM

echo ""
echo "==================== 录包摘要 ===================="
if [[ -d "${BAG_DIR}" ]]; then
  ros2 bag info "${BAG_DIR}" || true
  echo "保存路径: ${RUN_DIR}"
else
  echo "[警告] 未生成 bag 目录，请检查上方 ros2 bag record 输出。" >&2
  exit 1
fi
