#!/usr/bin/env bash
# 清理残留 ROS 进程与 FastDDS 共享内存，避免单点 SIGKILL 导致 /scan 降频卡死。
set -u

ROS_PATTERNS=(
  "mobile_gateway"
  "robot_bridge_node"
  "livox_ros2_driver_node"
  "livox_ros_driver2_node"
  "input_node"
  "pointcloud_to_laserscan_direct.py"
  "pointcloud_to_laserscan_node"
  "led_node"
  "zhao_lio_node"
  "localization_gate_node"
  "planner_mpc_node"
  "camera_node"
  "person_tracker"
  "static_transform_publisher"
  "nav_session.launch.py"
  "mapping_session.launch.py"
  "relocalization.launch.py"
  "mid70_hardware.launch.py"
)

for p in "${ROS_PATTERNS[@]}"; do
  pkill -INT -f "$p" 2>/dev/null || true
done

# 最多等待 4 秒让各 ROS 节点优雅退出
for _ in $(seq 1 8); do
  alive=0
  for p in "${ROS_PATTERNS[@]}"; do
    if pgrep -f "$p" >/dev/null 2>&1; then
      alive=1
      break
    fi
  done
  if [ "$alive" -eq 0 ]; then
    break
  fi
  sleep 0.5
done

# 若仍有顽固残留，统一清理后再清 FastDDS SHM
for p in "${ROS_PATTERNS[@]}"; do
  pkill -KILL -f "$p" 2>/dev/null || true
done
sleep 0.3

rm -f /dev/shm/fastrtps* /dev/shm/sem.fastrtps* 2>/dev/null || true
exit 0
