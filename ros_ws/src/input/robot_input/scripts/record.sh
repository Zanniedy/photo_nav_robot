#!/usr/bin/env bash
set -Ee

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
WS_ROOT=$(cd -- "$SCRIPT_DIR/../../../.." && pwd)
ROS_SETUP=${ROS_SETUP:-/opt/ros/humble/setup.bash}
INSTALL_SETUP=${INSTALL_SETUP:-}
DRIVER_CONFIG=${MID70_DRIVER_CONFIG:-}
LAUNCH_LOG=${MID70_LAUNCH_LOG:-/tmp/mid70_record_launch.log}
LAUNCH_PID=
STARTED_BRIDGE=0

usage() {
    cat <<'EOF'
用法：
  MID70_DRIVER_CONFIG=/path/to/mid70.json ./record.sh [录制脚本参数]

示例：
  MID70_DRIVER_CONFIG=~/max_robot/mid70.json ./record.sh
  MID70_DRIVER_CONFIG=~/max_robot/mid70.json ./record.sh --duration 600
  MID70_DRIVER_CONFIG=~/max_robot/mid70.json ./record.sh --topic-set raw

该脚本会启动 MID-70 驱动、robot_input 和 rosbag 录制。
如果 robot_bridge 已在运行，则不会重复打开底盘串口；否则会启动桥接节点。
EOF
}

if [[ ${1:-} == "-h" || ${1:-} == "--help" ]]; then
    usage
    exit 0
fi

if [[ -z "$DRIVER_CONFIG" && $# -gt 0 && ${1:0:1} != "-" ]]; then
    DRIVER_CONFIG=$1
    shift
fi

if [[ -z "$DRIVER_CONFIG" ]]; then
    for candidate in \
        "$HOME/mid70_nav_x5_20261114_1355/mid70.device.json" \
        "$HOME/max_robot/mid70.json"; do
        if [[ -f "$candidate" ]]; then
            DRIVER_CONFIG=$candidate
            break
        fi
    done
fi

if [[ -z "$DRIVER_CONFIG" ]]; then
    echo "找不到 MID-70 配置文件，请设置 MID70_DRIVER_CONFIG。" >&2
    usage >&2
    exit 2
fi

DRIVER_CONFIG=${DRIVER_CONFIG/#\~/$HOME}
if [[ ! -f "$DRIVER_CONFIG" ]]; then
    echo "MID-70 配置文件不存在：$DRIVER_CONFIG" >&2
    exit 2
fi
if grep -q 'REPLACE_WITH_MID70_CODE' "$DRIVER_CONFIG"; then
    echo "MID-70 配置仍是占位文件，请填写真实 broadcast_code：$DRIVER_CONFIG" >&2
    exit 2
fi

if [[ ! -f "$ROS_SETUP" ]]; then
    echo "ROS 环境文件不存在：$ROS_SETUP" >&2
    exit 2
fi
source "$ROS_SETUP"
if [[ -n "$INSTALL_SETUP" && -f "$INSTALL_SETUP" ]]; then
    source "$INSTALL_SETUP"
elif [[ -f "$WS_ROOT/install_mid70/setup.bash" ]]; then
    source "$WS_ROOT/install_mid70/setup.bash"
elif [[ -f "$WS_ROOT/install/setup.bash" ]]; then
    source "$WS_ROOT/install/setup.bash"
else
    echo "工作区安装环境不存在：$INSTALL_SETUP" >&2
    echo "请先构建 ros_ws，或设置 INSTALL_SETUP 指向现有 setup.bash。" >&2
    exit 2
fi
set -u

if ! pgrep -f '[r]obot_bridge_node' >/dev/null 2>&1; then
    START_BRIDGE=true
    STARTED_BRIDGE=1
    if [[ -f "$WS_ROOT/install/robot_bridge/share/robot_bridge/package.bash" ]]; then
        set +u
        source "$WS_ROOT/install/robot_bridge/share/robot_bridge/package.bash"
        set -u
    elif ! ros2 pkg prefix robot_bridge >/dev/null 2>&1; then
        echo "找不到 robot_bridge 安装包，无法产生 MCU IMU；请先启动 robot_bridge 或编译 robot_bridge。" >&2
        exit 2
    fi
else
    START_BRIDGE=false
fi

cleanup() {
    local status=$?
    if [[ -n "$LAUNCH_PID" ]] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
        echo "停止本次启动的 MID-70 采集链路..."
        kill -INT -- "-$LAUNCH_PID" 2>/dev/null || true
        for _ in {1..20}; do
            kill -0 "$LAUNCH_PID" 2>/dev/null || break
            sleep 1
        done
        if kill -0 "$LAUNCH_PID" 2>/dev/null; then
            kill -TERM -- "-$LAUNCH_PID" 2>/dev/null || true
        fi
        wait "$LAUNCH_PID" 2>/dev/null || true
    fi
    exit "$status"
}
trap cleanup EXIT INT TERM

echo "启动 MID-70 和输入链路..."
echo "  driver_config=$DRIVER_CONFIG"
echo "  start_bridge=$START_BRIDGE"
echo "  launch_log=$LAUNCH_LOG"

setsid ros2 launch robot_bringup mid70.launch.py \
    start_lidar:=true \
    driver_config:="$DRIVER_CONFIG" \
    start_bridge:="$START_BRIDGE" \
    confirm_chassis_io:="$START_BRIDGE" \
    >"$LAUNCH_LOG" 2>&1 &
LAUNCH_PID=$!

sleep 3
if ! kill -0 "$LAUNCH_PID" 2>/dev/null; then
    echo "MID-70 启动失败，查看日志：$LAUNCH_LOG" >&2
    exit 1
fi

echo "启动 rosbag 录制（默认 600 秒）..."
/usr/bin/python3 "$SCRIPT_DIR/record_mid70_bag.py" "$@"
