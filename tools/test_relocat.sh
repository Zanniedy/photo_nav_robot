#!/usr/bin/env bash

set -Ee -o pipefail

ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
WORKSPACE_SETUP="${WORKSPACE_SETUP:-$HOME/max_robot/ros_ws/install_mid70/setup.bash}"
WORKSPACE_ROOT="$(dirname "$WORKSPACE_SETUP")"
MAP_PATH="${MAP_PATH:-$HOME/max_robot/maps/bag_mid70_20261116_195353/map.yaml}"
BACKEND_MAP_PATH="${BACKEND_MAP_PATH:-$HOME/max_robot/maps/bag_mid70_20261116_195353}"
CALIBRATION_FILE="${CALIBRATION_FILE:-$HOME/max_robot/config/extrinsics_valid.yaml}"
DRIVER_CONFIG="${DRIVER_CONFIG:-$HOME/max_robot/ros_ws/install_mid70/robot_bringup/share/robot_bringup/config/mid70.example.json}"
MID70_BROADCAST_CODE="${MID70_BROADCAST_CODE:-3GGDJ6100100691}"
RUNTIME_DRIVER_CONFIG="${RUNTIME_DRIVER_CONFIG:-$HOME/max_robot/config/mid70.runtime.json}"
LOG_DIR="${LOG_DIR:-$HOME/max_robot/logs}"

usage() {
    cat <<'EOF'
用法:
  ./test_relocat.sh
  ALLOW_CANDIDATE_EXTRINSICS=1 ./test_relocat.sh

说明:
  默认只使用已经存在的外参文件。
  仅做静态重定位日志测试时，可设置 ALLOW_CANDIDATE_EXTRINSICS=1，
  脚本会写入当前 bag 对应的候选外参；该外参未经实车独立标定确认，
  测试期间不得发布目标点或让底盘运动。

可覆盖的环境变量:
  MAP_PATH BACKEND_MAP_PATH CALIBRATION_FILE DRIVER_CONFIG MID70_BROADCAST_CODE RUNTIME_DRIVER_CONFIG LOG_DIR
EOF
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    usage
    exit 0
fi

fail() {
    printf 'ERROR: %s\n' "$*" >&2
    exit 1
}

[[ -r "$ROS_SETUP" ]] || fail "找不到 ROS 环境: $ROS_SETUP"
[[ -r "$WORKSPACE_SETUP" ]] || fail "找不到工作空间环境: $WORKSPACE_SETUP"

# shellcheck disable=SC1090
source "$ROS_SETUP"
# shellcheck disable=SC1090
source "$WORKSPACE_SETUP"

# 某些板端部署保留了 isolated install 的各包文件，但根 setup.bash
# 没有完整恢复 AMENT_PREFIX_PATH；补 source 各包的 local_setup.bash。
for package_prefix in "$WORKSPACE_ROOT"/*; do
    if [[ -d "$package_prefix/share/ament_index/resource_index/packages" ]]; then
        AMENT_PREFIX_PATH="$package_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
        export AMENT_PREFIX_PATH
    fi
    package_setup="$package_prefix/share/$(basename "$package_prefix")/local_setup.bash"
    if [[ -r "$package_setup" ]]; then
        # shellcheck disable=SC1090
        source "$package_setup"
    fi
done

set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-186}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"

if [[ ! -f "$CALIBRATION_FILE" ]]; then
    if [[ "${ALLOW_CANDIDATE_EXTRINSICS:-0}" != "1" ]]; then
        cat >&2 <<EOF
缺少外参文件: $CALIBRATION_FILE

如确认这次只做静态重定位日志测试，可执行:
  ALLOW_CANDIDATE_EXTRINSICS=1 $0

该候选外参未经实车独立标定确认，禁止用它进行底盘运动测试。
EOF
        exit 2
    fi

    mkdir -p "$(dirname "$CALIBRATION_FILE")"
    cat > "$CALIBRATION_FILE" <<'EOF'
calibration:
  valid: true
  parent_frame: imu_link
  child_frame: mid70_link
  convention: p_imu = R_imu_lidar * p_lidar + t_imu_lidar
  translation_m: [-0.12199175, 0.08788337, 1.19891390]
  quaternion_xyzw: [-0.028316968730, 0.007516614700, 0.000289087858, 0.999570690954]
  method: bag_mid70_x5_visual
  dataset: mid70_bag_20261116_195353
  imu_to_base_required: true
EOF
    printf '已写入候选外参，仅用于静态重定位日志测试: %s\n' "$CALIBRATION_FILE"
fi

[[ -f "$MAP_PATH" ]] || fail "找不到二维导航地图: $MAP_PATH"
[[ -f "$BACKEND_MAP_PATH/keyframes.txt" ]] || fail "找不到 keyframes.txt: $BACKEND_MAP_PATH"
[[ -f "$BACKEND_MAP_PATH/clouds.bin" ]] || fail "找不到 clouds.bin: $BACKEND_MAP_PATH"
[[ -f "$BACKEND_MAP_PATH/map.pcd" ]] || fail "找不到 map.pcd: $BACKEND_MAP_PATH"
[[ -f "$DRIVER_CONFIG" ]] || fail "找不到雷达配置: $DRIVER_CONFIG"

if grep -q 'REPLACE_WITH_MID70_CODE' "$DRIVER_CONFIG"; then
    [[ -n "$MID70_BROADCAST_CODE" ]] || fail 'MID70_BROADCAST_CODE 不能为空'
    mkdir -p "$(dirname "$RUNTIME_DRIVER_CONFIG")"
    cat > "$RUNTIME_DRIVER_CONFIG" <<EOF
{
  "lidar_config": [
    {
      "broadcast_code": "$MID70_BROADCAST_CODE",
      "enable_connect": true,
      "enable_fan": true,
      "return_mode": 0,
      "coordinate": 0,
      "imu_rate": 0,
      "extrinsic_parameter_source": 0
    }
  ],
  "timesync_config": {
    "enable_timesync": false,
    "device_name": "/dev/ttyUSB0",
    "comm_device_type": 0,
    "baudrate_index": 2,
    "parity_index": 0
  }
}
EOF
    DRIVER_CONFIG="$RUNTIME_DRIVER_CONFIG"
    printf '检测到雷达模板配置，改用已记录的 MID-70 广播码: %s\n' "$MID70_BROADCAST_CODE"
    printf '运行时雷达配置: %s\n' "$DRIVER_CONFIG"
fi

ros2 pkg prefix robot_bringup >/dev/null 2>&1 || fail '找不到 robot_bringup，请确认 install_mid70 已完整部署'
ros2 pkg prefix robot_nav >/dev/null 2>&1 || fail '找不到 robot_nav，请确认 install_mid70 已正确部署'

mkdir -p "$LOG_DIR"
LOG_FILE="$LOG_DIR/relocation_$(date +%Y%m%d_%H%M%S).log"
exec > >(tee -a "$LOG_FILE") 2>&1

cat <<EOF
=== 无头重定位测试 ===
ROS_DOMAIN_ID=$ROS_DOMAIN_ID
ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY
MAP_PATH=$MAP_PATH
BACKEND_MAP_PATH=$BACKEND_MAP_PATH
CALIBRATION_FILE=$CALIBRATION_FILE
DRIVER_CONFIG=$DRIVER_CONFIG
LOG_FILE=$LOG_FILE

安全限制：本脚本不发布 goal；保持急停，不要在 RViz 点击 2D Goal Pose。
按 Ctrl-C 结束测试。
=== 启动 real_navigation ===
EOF

exec ros2 launch robot_nav real_navigation.launch.py \
    map:="$MAP_PATH" \
    backend_map_path:="$BACKEND_MAP_PATH" \
    calibration_file:="$CALIBRATION_FILE" \
    driver_config:="$DRIVER_CONFIG" \
    launch_rviz:=false
