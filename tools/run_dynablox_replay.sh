#!/usr/bin/env bash
set -e
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
run="$root/experiments/dynablox_mid70_20261117"
mkdir -p "$run"
exec 9>"$run/replay.lock"
if ! flock -n 9; then
  echo "Dynablox replay is already running; stop that instance first." >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
source "$root/install_zhao_lio_x5/setup.bash"
source "$root/install_dynablox/local_setup.bash"
export ROS_DOMAIN_ID=182
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR="$run/ros_logs"
printf '%s\n' "$$" > "$run/replay.pid"
exec ros2 launch dynablox_ros2 replay.launch.py "$@"
