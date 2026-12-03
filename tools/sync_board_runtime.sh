#!/usr/bin/env bash
# 将三层同源 Launch、robot_control、robot_nav 脚本与 robot_remote 手机网关同步并安装到 RDK X5 板端。
# 用法:
#   bash tools/sync_board_runtime.sh                     # 默认目标 sunrise@192.168.10.42
#   BOARD_TARGET=sunrise@10.178.114.227 bash tools/sync_board_runtime.sh
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BOARD_TARGET="${1:-${BOARD_TARGET:-sunrise@192.168.10.42}}"
REMOTE_ROOT="${REMOTE_ROOT:-~/max_robot}"

echo "[1/3] 同步活跃源码与 APK 到 ${BOARD_TARGET}:${REMOTE_ROOT} ..."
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
  "${BOARD_TARGET}:${REMOTE_ROOT}/calibrate_chassis_mapping.py"

rsync -az \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/planning/robot_nav/launch/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/planning/robot_nav/launch/"

rsync -az \
  --exclude='__pycache__' --exclude='.pytest_cache' --exclude='*.pyc' \
  "${REPO_ROOT}/ros_ws/src/planning/robot_nav/scripts/" \
  "${BOARD_TARGET}:${REMOTE_ROOT}/ros_ws/src/planning/robot_nav/scripts/"

rsync -az \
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

echo "[2/3] 板端停止旧会话、清理 FastDDS 共享内存并构建 install_runtime overlay ..."
ssh "${BOARD_TARGET}" 'bash -s' <<'REMOTE_EOF'
set -eo pipefail

# 若已安装开机自启 systemd 服务，先优雅停止避免构建期间被自动拉起
if systemctl is-active --quiet max-robot-gateway.service 2>/dev/null; then
  sudo systemctl stop max-robot-gateway.service || true
fi

# 使用字符类避免 pkill -f 误匹配当前 ssh bash 命令行；清理所有底座与会话子进程后再清 FastDDS SHM
ROS_PROCS="[r]os2 launch|[r]os2 topic pub.*estop|[m]obile_gateway|[r]obot_bridge_node|[l]ivox_ros2_driver_node|[i]nput_node|[p]ointcloud_to_laserscan|[z]hao_lio_node|[p]lanner_mpc_node|[p]lanner_server|[m]ap_server|[l]ifecycle_manager|[l]ocal_path_controller|[c]ompute_path_to_goal|[l]ocalization_gate|[s]tatic_transform_publisher|[m]ap_3d_to_2d|[c]amera_node|[p]erson_tracker|[l]ed_node"
pkill -TERM -f "$ROS_PROCS" || true
sleep 2
pkill -KILL -f "$ROS_PROCS" || true
sleep 1
rm -f /dev/shm/fastrtps* /dev/shm/sem.fastrtps* 2>/dev/null || true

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
MAKEFLAGS="-j2" colcon build \
  --parallel-workers 2 \
  --merge-install \
  --allow-overriding robot_bringup robot_bridge robot_planner_mpc robot_control robot_remote zhao_lio_backend zhao_lio_ros2 \
  --build-base build_runtime \
  --install-base install_runtime \
  --packages-select robot_bringup robot_bridge robot_planner_mpc robot_control robot_remote zhao_lio_backend zhao_lio_ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_PCD_TOOLS=OFF

# 将 robot_nav 最新 Python 脚本、配置与 launch 同步进板端既有 robot_nav 安装前缀，免重编 C++
for legacy_prefix in "$HOME/max_robot/ros_ws/install_cross9" "$HOME/max_robot/ros_ws/install_cross8" "$HOME/max_robot/ros_ws/install_mid70" "$HOME/max_robot/ros_ws/install_mid70/robot_nav" "$HOME/max_robot/ros_ws/install_mid70/zhao_lio_ros2"; do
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
chmod +x "$HOME/max_robot/lidar_watchdog.py" "$HOME/max_robot/start_gateway_service.sh" 2>/dev/null || true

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
REMOTE_EOF

echo "[3/3] 板端同步与构建完成！现在板端只需先执行: source ~/max_robot/env_mid70.sh"
