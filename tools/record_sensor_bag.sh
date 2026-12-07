#!/usr/bin/env bash
# 遥控标定/整车建模专用录包脚本（仅录 IMU 与雷达数据，不录任何控制指令）
#
# 默认录制话题：
#   /robot/imu          底盘 MCU 原始 IMU
#   /sensors/raw/lidar  MID-70 原始 Livox CustomMsg
#   /input/imu          robot_input 时间规范化 IMU
#   /input/lidar        robot_input 时间规范化 PointCloud2
#   /input/status       时间映射与跳变诊断
#   /tf_static          当前生效的整车几何/杆臂静态外参
#
# 明确排除：/cmd_vel、/localization_gate/input_cmd_vel、/robot/cmd_debug 等控制话题（适配遥控器直控）。
#
# 用法示例：
#   bash tools/record_sensor_bag.sh --tag spin_2loops
#   bash tools/record_sensor_bag.sh --tag spin_check --with-odom --duration 90
#   bash tools/record_sensor_bag.sh --tag raw_calib --raw-only --note "原地左2圈+右2圈+直线2m"

set -euo pipefail

TAG="teleop"
OUT_ROOT="${HOME}/max_robot/bags"
DURATION=0
WITH_ODOM=false
RAW_ONLY=false
SKIP_CHECK=false
STORAGE="sqlite3"
NOTE=""
GEOMETRY_FILE=""
CALIBRATION_FILE="${HOME}/max_robot/config/extrinsics_valid.yaml"

usage() {
  cat <<'EOF'
用法: record_sensor_bag.sh [选项]

选项:
  --tag <名称>             包名标签（默认: teleop，例如 spin_calib / straight / figure8）
  --out-dir <目录>         输出根目录（默认: ~/max_robot/bags）
  --duration <秒>          自动停止时长，0 表示一直录直到 Ctrl+C（默认: 0）
  --with-odom              额外录制 /processing/odometry 与 /tf（便于对比杆臂补偿效果）
  --raw-only               精简模式，仅录 /robot/imu、/sensors/raw/lidar、/tf_static
  --storage <sqlite3|mcap> rosbag 存储后端（默认: sqlite3）
  --geometry-file <路径>   指定要一同备份快照的 vehicle_geometry.yaml
  --calibration-file <路径> 指定要一同备份快照的 extrinsics_valid.yaml
  --note <备注>            写入 meta.json 的操作备注
  --skip-check             跳过录前话题在线体检
  -h, --help               显示本帮助
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --tag)              TAG="$2"; shift 2 ;;
    --out-dir)          OUT_ROOT="$2"; shift 2 ;;
    --duration)         DURATION="$2"; shift 2 ;;
    --with-odom)        WITH_ODOM=true; shift ;;
    --raw-only)         RAW_ONLY=true; shift ;;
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

# 1. 自动加载 ROS 2 与项目工作空间环境（板端优先 env_mid70.sh，本机回退 ros_ws/install*）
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

# 2. 组装录制话题列表（绝不包含控制指令话题）
TOPICS=(
  "/robot/imu"
  "/sensors/raw/lidar"
)
if [[ "${RAW_ONLY}" != "true" ]]; then
  TOPICS+=(
    "/input/imu"
    "/input/lidar"
    "/input/status"
  )
fi
TOPICS+=("/tf_static")

if [[ "${WITH_ODOM}" == "true" ]]; then
  TOPICS+=(
    "/processing/odometry"
    "/tf"
  )
fi

# 3. 录前话题在线检查（防遥控跑完才发现没录到 IMU 或雷达）
if [[ "${SKIP_CHECK}" != "true" ]]; then
  echo "[体检] 正在检查在线传感器话题..."
  ACTIVE_TOPICS="$(ros2 topic list 2>/dev/null || true)"
  MISSING=()
  for t in "/robot/imu" "/sensors/raw/lidar"; do
    if ! grep -qx "${t}" <<<"${ACTIVE_TOPICS}"; then
      MISSING+=("${t}")
    fi
  done
  if [[ ${#MISSING[@]} -gt 0 ]]; then
    echo "[警告] 以下核心传感器话题当前未发现发布者: ${MISSING[*]}" >&2
    echo "       提示 1: 请先启动第 1 层底座 mid70_hardware.launch.py（含雷达驱动与 robot_bridge）。" >&2
    echo "       提示 2: 遥控器接管底盘时优先级高于 PC，robot_bridge 仍需运行以维持 MCU 上报 /robot/imu。" >&2
    echo "       如确定话题稍后才出现，可加 --skip-check 强制开始录制。" >&2
    exit 1
  fi

  # 快速确认核心传感器话题确有数据流出（用 best_effort QoS 同时兼容 RELIABLE 与 SensorDataQoS）
  CHECK_TOPICS=("/robot/imu" "/sensors/raw/lidar")
  if [[ "${RAW_ONLY}" != "true" ]]; then
    CHECK_TOPICS+=("/input/imu" "/input/lidar")
  fi
  for t in "${CHECK_TOPICS[@]}"; do
    if ! timeout 12s ros2 topic echo --once --no-arr --qos-reliability best_effort "${t}" >/dev/null 2>&1; then
      echo "[警告] 12 秒内未收到 ${t} 的实际消息帧！" >&2
      if [[ "${t}" == "/robot/imu" || "${t}" == "/input/imu" ]]; then
        echo "       请检查底盘串口与 robot_bridge 是否正常发心跳（MCU 不收心跳不上报 IMU）。" >&2
      else
        echo "       请检查 MID-70 供电、网线（192.168.10.20）、livox 驱动及 robot_input 时间锚定状态。" >&2
      fi
      echo "       如确认无需等待，可加 --skip-check 跳过体检。" >&2
      exit 1
    fi
    echo "  ✓ ${t} 数据流正常"
  done
fi

# 4. 准备输出目录与整车几何配置快照
STAMP="$(date +%Y%m%d_%H%M%S)"
SAFE_TAG="$(printf '%s' "${TAG}" | tr -cs 'A-Za-z0-9._-' '_')"
RUN_DIR="${OUT_ROOT%/}/calib_${SAFE_TAG}_${STAMP}"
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
    "control_mode": "rc_teleop_no_cmd_vel",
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
echo "  遥控传感器录包开始（不录控制指令）"
echo "  输出目录 : ${RUN_DIR}"
echo "  录制话题 : ${TOPICS[*]}"
echo "  配置快照 : ${COPIED_CONFIGS[*]:-无}"
if [[ "${DURATION}" -gt 0 ]]; then
  echo "  时长限制 : ${DURATION} 秒（也可随时按 Ctrl+C 提前结束）"
else
  echo "  停止方式 : 按 Ctrl+C 优雅落盘"
fi
echo "  推荐动作 : 1) 先静止 5s（估重力与零偏）"
echo "             2) 遥控慢速原地左转 2 圈 + 右转 2 圈（标杆臂）"
echo "             3) 遥控纯直线前进/后退各 2m（校航向偏角）"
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

RECORD_CMD=(ros2 bag record -s "${STORAGE}" -o "${BAG_DIR}" "${TOPICS[@]}")
"${RECORD_CMD[@]}" &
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
