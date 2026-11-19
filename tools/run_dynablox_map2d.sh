#!/usr/bin/env bash
set -e
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
run="$root/experiments/dynablox_mid70_20261117"
exec 9>"$run/map2d.lock"
if ! flock -n 9; then
  echo "Dynablox 3D-to-2D viewer is already running." >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
source "$root/install_map_3d_to_2d/local_setup.bash"
export ROS_DOMAIN_ID=182
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$run/map2d_ros_logs"
printf '%s\n' "$$" > "$run/map2d.pid"
exec ros2 launch "$run/map2d.launch.py" "$@"
