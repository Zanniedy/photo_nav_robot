#!/usr/bin/env bash
# 将源码、脚本、配置、APK 与预编译产物同步到 RDK X5 板端（默认仅复制同步，不强制板端编译）。
#
# 用法:
#   bash tools/sync_board_runtime.sh                          # 默认仅复制同步到 sunrise@192.168.10.42（不编译、不杀服务）
#   bash tools/sync_board_runtime.sh sunrise@10.178.114.227   # 指定板端地址，仅复制同步
#   bash tools/sync_board_runtime.sh --restart                # 复制同步后重启 max-robot-gateway.service
#   bash tools/sync_board_runtime.sh --build                  # 复制后停服并在板端全量编译 C++/Python 包
#   bash tools/sync_board_runtime.sh --build-pkgs "robot_planner_mpc"  # 仅编译指定包
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BOARD_TARGET="${BOARD_TARGET:-sunrise@192.168.10.42}"
REMOTE_ROOT="${REMOTE_ROOT:-~/max_robot}"
DO_BUILD=false
DO_RESTART=false
BUILD_PKGS="robot_bringup robot_bridge robot_planner_mpc robot_control robot_remote zhao_lio_backend zhao_lio_ros2"

usage() {
  cat <<'EOF'
用法: sync_board_runtime.sh [选项] [user@host]

默认行为：仅复制同步源码/脚本/配置与 Python/launch 到板端现有安装前缀，**不触发板端编译**。

选项:
  --build                 同步后停服、清 FastDDS 共享内存并在板端执行 colcon build
  --build-pkgs "<列表>"   启用 --build 且仅编译空格分隔的指定包（如 "robot_planner_mpc"）
  --restart               同步（或编译）后清理共享内存并重启 max-robot-gateway.service
  -h, --help              显示本帮助
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --build)
      DO_BUILD=true
      shift
      ;;
    --build-pkgs)
      DO_BUILD=true
      BUILD_PKGS="$2"
      shift 2
      ;;
    --restart)
      DO_RESTART=true
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    -*)
      echo "[错误] 未知参数: $1" >&2
      usage >&2
      exit 2
      ;;
    *)
      BOARD_TARGET="$1"
      shift
      ;;
  esac
done

echo "[1/3] 同步活跃源码、脚本与配置到 ${BOARD_TARGET}:${REMOTE_ROOT} (编译=${DO_BUILD}, 重启=${DO_RESTART}) ..."
rsync -az --delete \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/bringup/robot_bringup/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/bringup/robot_bringup/"

rsync -az --delete \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/input/robot_bridge/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/input/robot_bridge/"

rsync -az --delete \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/input/robot_input/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/input/robot_input/"

rsync -az \
  "${REPO_ROOT}/tools/lidar_watchdog.py" \
  "${REPO_ROOT}/tools/start_gateway_service.sh" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/"

rsync -az --delete \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/planning/robot_planner_mpc/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/planning/robot_planner_mpc/"

rsync -az --delete \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/planning/control/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/planning/control/"

rsync -az \
  "${REPO_ROOT}/tools/calibrate_chassis_mapping.py" \
  "${REPO_ROOT}/tools/record_sensor_bag.sh" \
  "${REPO_ROOT}/tools/record_openloop_bag.sh" \
  "${REPO_ROOT}/tools/collect_openloop_dataset.py" \
  "${REPO_ROOT}/tools/analyze_openloop_dataset.py" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/"

# 仅在板端尚未存在 vehicle_geometry.yaml 时初始化一份模板，避免覆盖板端已标定参数
ssh "${BOARD_TARGET}" "mkdir -p ${REMOTE_ROOT}/config"
rsync -az --ignore-existing \
  "${REPO_ROOT}/ros_ws/src/bringup/robot_bringup/config/vehicle_geometry.yaml" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/config/vehicle_geometry.yaml"

rsync -az \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/planning/robot_nav/launch/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/planning/robot_nav/launch/"

rsync -az \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/planning/robot_nav/scripts/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/planning/robot_nav/scripts/"

rsync -az \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/planning/robot_nav/config/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/planning/robot_nav/config/"

rsync -az --delete \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/processing/zhao_lio/zhao_lio_backend/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/processing/zhao_lio/zhao_lio_backend/"

rsync -az --delete \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/processing/zhao_lio/zhao_lio_ros2/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/processing/zhao_lio/zhao_lio_ros2/"

rsync -az \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/processing/person_locator/person_locator/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/processing/person_locator/person_locator/"

rsync -az \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/processing/person_locator/config/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/processing/person_locator/config/"

rsync -az --delete \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/remote/robot_remote/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/remote/robot_remote/"

if [[ -f "${REPO_ROOT}/Max_robot.apk" ]]; then
  rsync -az "${REPO_ROOT}/Max_robot.apk" "${BOARD_TARGET}:${REMOTE_ROOT}/Max_robot.apk"
fi
if [[ -f "${REPO_ROOT}/Max_robot.apk.version" ]]; then
  rsync -az "${REPO_ROOT}/Max_robot.apk.version" "${BOARD_TARGET}:${REMOTE_ROOT}/Max_robot.apk.version"
fi
if [[ -d "${REPO_ROOT}/install_cross_arm64/lib" ]]; then
  echo "  -> 检测到预编译 ARM64 C++ 产物 install_cross_arm64/lib，一并同步 ..."
  ssh "${BOARD_TARGET}" "mkdir -p ${REMOTE_ROOT}/ros_ws/install_cross_stage/lib"
  rsync -az "${REPO_ROOT}/install_cross_arm64/lib/" "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/install_cross_stage/lib/"
fi

if [[ "${DO_BUILD}" == "true" ]]; then
  echo "[2/3] 板端停止旧会话、清理 FastDDS 共享内存并编译 (${BUILD_PKGS}) ..."
else
  echo "[2/3] 仅复制模式：跳过板端编译，热同步 launch / config / Python / 预编译产物 ..."
fi

ssh "${BOARD_TARGET}" "DO_BUILD='${DO_BUILD}' DO_RESTART='${DO_RESTART}' BUILD_PKGS='${BUILD_PKGS}' bash -s" <<'REMOTE_EOF'
set -eo pipefail

stop_ros_runtime() {
  if systemctl is-active --quiet max-robot-gateway.service 2>/dev/null; then
    sudo systemctl stop max-robot-gateway.service || true
  fi
  # 使用字符类避免 pkill -f 误匹配当前 ssh bash 命令行；清理所有底座与会话子进程后再清 FastDDS SHM
  local ROS_PROCS="[r]os2 launch|[r]os2 topic pub.*estop|[m]obile_gateway|[r]obot_bridge_node|[l]ivox_ros2_driver_node|[i]nput_node|[p]ointcloud_to_laserscan|[z]hao_lio_node|[p]lanner_mpc_node|[p]lanner_server|[m]ap_server|[l]ifecycle_manager|[l]ocal_path_controller|[c]ompute_path_to_goal|[l]ocalization_gate|[s]tatic_transform_publisher|[m]ap_3d_to_2d|[c]amera_node|[p]erson_tracker|[l]ed_node"
  pkill -TERM -f "$ROS_PROCS" || true
  sleep 2
  pkill -KILL -f "$ROS_PROCS" || true
  sleep 1
  rm -f /dev/shm/fastrtps* /dev/shm/sem.fastrtps* 2>/dev/null || true
}

if [[ "${DO_BUILD}" == "true" || "${DO_RESTART}" == "true" ]]; then
  stop_ros_runtime
fi

# 若同步了最新交叉编译 ARM64 zhao_lio 库与节点，原子替换进 install_cross8 / install_cross9
if [[ -d "$HOME/max_robot/ros_ws/install_cross_stage/lib" ]]; then
  for cross_prefix in "$HOME/max_robot/ros_ws/install_cross8" "$HOME/max_robot/ros_ws/install_cross9"; do
    mkdir -p "${cross_prefix}/lib/zhao_lio_ros2"
    for so_name in libzhao_lio_core.so libzhao_lio_backend.so; do
      if [[ -f "$HOME/max_robot/ros_ws/install_cross_stage/lib/${so_name}" ]]; then
        cp -f --remove-destination "$HOME/max_robot/ros_ws/install_cross_stage/lib/${so_name}" "${cross_prefix}/lib/${so_name}"
      fi
    done
    if [[ -f "$HOME/max_robot/ros_ws/install_cross_stage/lib/zhao_lio_ros2/zhao_lio_node" ]]; then
      cp -f --remove-destination "$HOME/max_robot/ros_ws/install_cross_stage/lib/zhao_lio_ros2/zhao_lio_node" "${cross_prefix}/lib/zhao_lio_ros2/zhao_lio_node"
      chmod +x "${cross_prefix}/lib/zhao_lio_ros2/zhao_lio_node"
    fi
  done
fi

if [[ "${DO_BUILD}" == "true" ]]; then
  set +u
  source /opt/ros/humble/setup.bash
  if [[ -f "$HOME/max_robot/ros_ws/install_mid70/local_setup.bash" ]]; then
    source "$HOME/max_robot/ros_ws/install_mid70/local_setup.bash"
  fi
  for pkg_dir in "$HOME/max_robot/ros_ws/install_mid70"/*; do
    if [[ -r "$pkg_dir/share/$(basename "$pkg_dir")/local_setup.bash" ]]; then
      source "$pkg_dir/share/$(basename "$pkg_dir")/local_setup.bash"
    fi
  done
  if [[ -f "$HOME/max_robot/ros_ws/install_cross9/local_setup.bash" ]]; then
    source "$HOME/max_robot/ros_ws/install_cross9/local_setup.bash"
  fi
  export CMAKE_PREFIX_PATH="$HOME/max_robot/ros_ws/install_cross9:$HOME/max_robot/ros_ws/install_mid70${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
  set -u

  cd "$HOME/max_robot/ros_ws"
  # shellcheck disable=SC2086
  MAKEFLAGS="-j2" colcon build \
    --parallel-workers 2 \
    --merge-install \
    --allow-overriding ${BUILD_PKGS} \
    --build-base build_runtime \
    --install-base install_runtime \
    --packages-select ${BUILD_PKGS} \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_PCD_TOOLS=OFF
fi

# 免编译热同步：无论是否只编了部分包，都将最新纯脚本/launch/config/Python 同步进 install_runtime 立即生效
if [[ -d "$HOME/max_robot/ros_ws/install_runtime/share/robot_bringup" ]]; then
  rsync -a --exclude='__pycache__' --exclude='*.pyc' \
    "$HOME/max_robot/ros_ws/src/bringup/robot_bringup/launch/" \
    "$HOME/max_robot/ros_ws/install_runtime/share/robot_bringup/launch/"
  rsync -a \
    "$HOME/max_robot/ros_ws/src/bringup/robot_bringup/config/" \
    "$HOME/max_robot/ros_ws/install_runtime/share/robot_bringup/config/"
fi
if [[ -d "$HOME/max_robot/ros_ws/install_runtime/share/robot_remote" ]]; then
  rsync -a --exclude='__pycache__' --exclude='*.pyc' \
    "$HOME/max_robot/ros_ws/src/remote/robot_remote/launch/" \
    "$HOME/max_robot/ros_ws/install_runtime/share/robot_remote/launch/"
  rsync -a \
    "$HOME/max_robot/ros_ws/src/remote/robot_remote/config/" \
    "$HOME/max_robot/ros_ws/install_runtime/share/robot_remote/config/"
fi
if [[ -d "$HOME/max_robot/ros_ws/install_runtime/lib/python3.10/site-packages/robot_remote" ]]; then
  rsync -a --exclude='__pycache__' --exclude='*.pyc' \
    "$HOME/max_robot/ros_ws/src/remote/robot_remote/robot_remote/" \
    "$HOME/max_robot/ros_ws/install_runtime/lib/python3.10/site-packages/robot_remote/"
fi
if [[ -d "$HOME/max_robot/ros_ws/install_runtime/share/robot_control/config" ]]; then
  rsync -a \
    "$HOME/max_robot/ros_ws/src/planning/control/config/" \
    "$HOME/max_robot/ros_ws/install_runtime/share/robot_control/config/"
fi
if [[ -d "$HOME/max_robot/ros_ws/install_runtime/share/robot_planner_mpc/config" ]]; then
  rsync -a \
    "$HOME/max_robot/ros_ws/src/planning/robot_planner_mpc/config/" \
    "$HOME/max_robot/ros_ws/install_runtime/share/robot_planner_mpc/config/"
fi

# 将 robot_nav 与 zhao_lio_ros2 最新 Python 脚本、配置与 launch 同步进板端既有安装前缀，免重编 C++
for legacy_prefix in "$HOME/max_robot/ros_ws/install_runtime" "$HOME/max_robot/ros_ws/install_cross9" "$HOME/max_robot/ros_ws/install_cross8" "$HOME/max_robot/ros_ws/install_mid70" "$HOME/max_robot/ros_ws/install_mid70/robot_nav" "$HOME/max_robot/ros_ws/install_mid70/zhao_lio_ros2" "$HOME/max_robot/ros_ws/install_mid70/robot_bringup"; do
  if [[ -d "${legacy_prefix}/share/robot_bringup/launch" ]]; then
    rsync -a --exclude='__pycache__' --exclude='*.pyc' \
      "$HOME/max_robot/ros_ws/src/bringup/robot_bringup/launch/" "${legacy_prefix}/share/robot_bringup/launch/"
  fi
  if [[ -d "${legacy_prefix}/share/robot_bringup/config" ]]; then
    rsync -a \
      "$HOME/max_robot/ros_ws/src/bringup/robot_bringup/config/" "${legacy_prefix}/share/robot_bringup/config/"
  fi
  if [[ -d "${legacy_prefix}/share/zhao_lio_ros2/config" ]]; then
    rsync -a "$HOME/max_robot/ros_ws/src/processing/zhao_lio/zhao_lio_ros2/config/" "${legacy_prefix}/share/zhao_lio_ros2/config/"
  fi
  if [[ -d "${legacy_prefix}/share/robot_nav/launch" ]]; then
    rsync -a "$HOME/max_robot/ros_ws/src/planning/robot_nav/launch/" "${legacy_prefix}/share/robot_nav/launch/"
  fi
  if [[ -d "${legacy_prefix}/share/robot_nav/config" ]]; then
    rsync -a "$HOME/max_robot/ros_ws/src/planning/robot_nav/config/" "${legacy_prefix}/share/robot_nav/config/"
  fi
  if [[ -d "${legacy_prefix}/lib/robot_nav" ]]; then
    for py_script in "$HOME/max_robot/ros_ws/src/planning/robot_nav/scripts/"*.py; do
      dst_script="${legacy_prefix}/lib/robot_nav/$(basename "$py_script")"
      if [[ ! "$py_script" -ef "$dst_script" ]]; then
        cp -f --remove-destination "$py_script" "$dst_script"
      fi
      chmod +x "$dst_script"
    done
  fi
done

# 将 robot_input 与 person_locator 最新 Python 模块同步进板端既有安装前缀
if [[ -d "$HOME/max_robot/ros_ws/install_mid70/robot_input/lib/python3.10/site-packages/robot_input" ]]; then
  rsync -a --exclude='__pycache__' --exclude='*.pyc' \
    "$HOME/max_robot/ros_ws/src/input/robot_input/robot_input/" \
    "$HOME/max_robot/ros_ws/install_mid70/robot_input/lib/python3.10/site-packages/robot_input/"
fi
chmod +x \
  "$HOME/max_robot/lidar_watchdog.py" \
  "$HOME/max_robot/start_gateway_service.sh" \
  "$HOME/max_robot/record_sensor_bag.sh" 2>/dev/null || true

# 将 person_locator 最新动态点云匹配模块与配置同步进板端既有安装前缀
if [[ -d "$HOME/max_robot/ros_ws/install_mid70/person_locator/lib/python3.10/site-packages/person_locator" ]]; then
  rsync -a --exclude='__pycache__' --exclude='*.pyc' \
    "$HOME/max_robot/ros_ws/src/processing/person_locator/person_locator/" \
    "$HOME/max_robot/ros_ws/install_mid70/person_locator/lib/python3.10/site-packages/person_locator/"
fi
if [[ -d "$HOME/max_robot/ros_ws/install_mid70/person_locator/share/person_locator/config" ]]; then
  rsync -a "$HOME/max_robot/ros_ws/src/processing/person_locator/config/" \
    "$HOME/max_robot/ros_ws/install_mid70/person_locator/share/person_locator/config/"
fi

cat > "$HOME/max_robot/env_mid70.sh" <<'ENV_EOF'
_env_mid70_had_u=0
if [[ $- == *u* ]]; then
  _env_mid70_had_u=1
  set +u
fi

source /opt/ros/humble/setup.bash
if [[ -f "$HOME/max_robot/ros_ws/install_mid70/local_setup.bash" ]]; then
  source "$HOME/max_robot/ros_ws/install_mid70/local_setup.bash"
fi
for pkg_dir in "$HOME/max_robot/ros_ws/install_mid70"/*; do
  if [[ -d "$pkg_dir/share/ament_index/resource_index/packages" ]]; then
    export AMENT_PREFIX_PATH="$pkg_dir${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
  fi
  if [[ -d "$pkg_dir/lib/python3.10/site-packages" ]]; then
    export PYTHONPATH="$pkg_dir/lib/python3.10/site-packages${PYTHONPATH:+:$PYTHONPATH}"
  fi
  if [[ -r "$pkg_dir/share/$(basename "$pkg_dir")/local_setup.bash" ]]; then
    source "$pkg_dir/share/$(basename "$pkg_dir")/local_setup.bash"
  fi
done
for ov in install_map_3d_to_2d install_cross8 install_cross9 install_runtime; do
  ov_path="$HOME/max_robot/ros_ws/$ov"
  if [[ ! -d "$ov_path" && -d "$HOME/max_robot/$ov" ]]; then
    ov_path="$HOME/max_robot/$ov"
  fi
  if [[ -d "$ov_path" ]]; then
    if [[ -f "$ov_path/local_setup.bash" ]]; then
      source "$ov_path/local_setup.bash"
    fi
    export AMENT_PREFIX_PATH="$ov_path${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
    export CMAKE_PREFIX_PATH="$ov_path${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
    export LD_LIBRARY_PATH="$ov_path/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    if [[ -d "$ov_path/bin" ]]; then
      export PATH="$ov_path/bin${PATH:+:$PATH}"
    fi
    if [[ -d "$ov_path/lib/python3.10/site-packages" ]]; then
      export PYTHONPATH="$ov_path/lib/python3.10/site-packages${PYTHONPATH:+:$PYTHONPATH}"
    fi
  fi
done
export OMP_NUM_THREADS=1
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-186}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"

if (( _env_mid70_had_u )); then
  set -u
fi
unset _env_mid70_had_u
ENV_EOF
chmod +x "$HOME/max_robot/env_mid70.sh"

if [[ "${DO_RESTART}" == "true" ]]; then
  if systemctl list-unit-files max-robot-gateway.service >/dev/null 2>&1; then
    sudo systemctl start max-robot-gateway.service
    echo "[服务] 已重启 max-robot-gateway.service"
  fi
fi
REMOTE_EOF

echo "[3/3] 板端同步完成！（默认仅复制未编译；如需编译 C++ 请加 --build 或 --build-pkgs）"
