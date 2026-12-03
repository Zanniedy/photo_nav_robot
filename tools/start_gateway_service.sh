#!/usr/bin/env bash
# Max Robot 开机自启主入口（由 max-robot-gateway.service 调用）
set -euo pipefail

export HOME="${HOME:-/home/sunrise}"
export USER="${USER:-sunrise}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/1000}"
export PYTHONUNBUFFERED=1

ENV_FILE="${HOME}/max_robot/env_mid70.sh"
if [ ! -f "$ENV_FILE" ]; then
  echo "[开机自启] 错误：未找到环境脚本 $ENV_FILE" >&2
  exit 1
fi

# 等待底盘串口就绪（冷启动 USB 枚举最多等 15 秒）
CHASSIS_DEV="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"
for i in $(seq 1 15); do
  if [ -e "$CHASSIS_DEV" ] || [ -e "/dev/ttyUSB0" ]; then
    echo "[开机自启] 检测到串口设备就绪 (${i}s)"
    break
  fi
  sleep 1
done

# 等待 Mid-70 所在网口 eth0 IPv4 就绪（最多等 15 秒）
for i in $(seq 1 15); do
  if ip -4 addr show dev eth0 2>/dev/null | grep -q "192\.168\.10\."; then
    echo "[开机自启] 检测到 eth0 雷达网段就绪 (${i}s)"
    break
  fi
  sleep 1
done

# RDK X5 无后备 RTC 电池，冷启动初始时间为 2000-01-01；
# 若在 ROS 启动后 ntpd 跳变 26 年，会导致 rclpy ROS_TIME 定时器卡死。
# 检测到初始年份 < 2025 时，优先主动发 SNTP 请求在几十毫秒内完成校时（最多等 15 秒）；
# 纯离线环境超时后直接放行，不阻塞开机。
fast_sntp_sync() {
  python3 - <<'PY' 2>/dev/null || return 1
import socket, struct, sys
for host in ("ntp.aliyun.com", "ntp.tencent.com", "cn.pool.ntp.org", "pool.ntp.org"):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.settimeout(1.5)
    try:
        s.sendto(b"\x1b" + 47 * b"\0", (host, 123))
        data, _ = s.recvfrom(48)
        epoch = struct.unpack("!12I", data)[10] - 2208988800
        if epoch > 1735689600:  # >= 2025-01-01
            print(epoch)
            sys.exit(0)
    except Exception:
        pass
    finally:
        s.close()
sys.exit(1)
PY
}

CUR_YEAR="$(date +%Y)"
if [ "$CUR_YEAR" -lt 2025 ]; then
  echo "[开机自启] 检测到冷启动初始时钟 ($(date '+%Y-%m-%d %H:%M:%S'))，尝试快速 SNTP 校时..."
  for i in $(seq 1 15); do
    if [ "$(date +%Y)" -ge 2025 ]; then
      echo "[开机自启] 系统时钟已同步: $(date '+%Y-%m-%d %H:%M:%S') (${i}s)"
      break
    fi
    if [ -n "$(ip route show default 2>/dev/null)" ]; then
      if EPOCH="$(fast_sntp_sync)" && [ -n "$EPOCH" ]; then
        if sudo -n date -s "@${EPOCH}" >/dev/null 2>&1; then
          echo "[开机自启] 快速 SNTP 校时成功: $(date '+%Y-%m-%d %H:%M:%S') (${i}s)"
          break
        fi
      fi
    fi
    sleep 1
  done
  if [ "$(date +%Y)" -lt 2025 ]; then
    echo "[开机自启] 未能联网校时，按离线模式继续启动 ($(date '+%Y-%m-%d %H:%M:%S'))"
  fi
fi

# 若板端存在 PulseAudio / USB 音箱，尝试唤醒用户音频会话以便播报打招呼语音
if [ -x /usr/bin/pactl ] && [ -d "$XDG_RUNTIME_DIR" ]; then
  pactl info >/dev/null 2>&1 || true
fi

# 加载板端 ROS 2 + 运行时 Overlay 环境
set +u
source "$ENV_FILE"
set -u

get_clock_offset() {
  local wall mono
  wall="$(date +%s)"
  mono="$(cut -d. -f1 /proc/uptime)"
  echo $((wall - mono))
}

BOOT_OFFSET="$(get_clock_offset)"
STOPPING=0
CHILD_PID=""
WATCHDOG_PID=""

handle_signal() {
  STOPPING=1
  if [ -n "$WATCHDOG_PID" ]; then
    kill -TERM "$WATCHDOG_PID" 2>/dev/null || true
  fi
  if [ -n "$CHILD_PID" ]; then
    kill -TERM "$CHILD_PID" 2>/dev/null || true
  fi
}
trap handle_signal INT TERM

echo "[开机自启] 启动 Max Robot 硬件驱动 + 网关服务 (端口 :8765，系统时间 $(date '+%Y-%m-%d %H:%M:%S'))..."
ros2 launch robot_remote mobile_gateway.launch.py \
  start_lidar:=true \
  start_bridge:=true \
  confirm_chassis_io:=true &
CHILD_PID=$!

# 伴随启动轻量 MID-70 雷达断流自动保护守护脚本（掉线自动恢复/重拉）
if [ -f "${HOME}/max_robot/lidar_watchdog.py" ]; then
  python3 "${HOME}/max_robot/lidar_watchdog.py" \
    --env-script "$ENV_FILE" \
    --allow-service-restart &
  WATCHDOG_PID=$!
fi

# 运行期时钟跳变看门狗：若离线开机后中途联网触发 NTP 大幅校时 (>30s)，自动优雅退出交由 systemd 重启
while kill -0 "$CHILD_PID" 2>/dev/null; do
  sleep 2 &
  SLEEP_PID=$!
  wait "$SLEEP_PID" 2>/dev/null || true

  if [ "$STOPPING" -eq 1 ]; then
    break
  fi
  if ! kill -0 "$CHILD_PID" 2>/dev/null; then
    break
  fi

  NOW_OFFSET="$(get_clock_offset)"
  DRIFT=$((NOW_OFFSET - BOOT_OFFSET))
  ABS_DRIFT="${DRIFT#-}"
  if [ "$ABS_DRIFT" -gt 30 ]; then
    echo "[开机自启] 检测到运行期系统时钟跳变 (${DRIFT}s -> $(date '+%Y-%m-%d %H:%M:%S'))，优雅重启 ROS 服务..." >&2
    kill -TERM "$CHILD_PID" 2>/dev/null || true
    for _ in $(seq 1 20); do
      if ! kill -0 "$CHILD_PID" 2>/dev/null; then
        break
      fi
      sleep 0.5
    done
    exit 75
  fi
done

set +e
if [ -n "$WATCHDOG_PID" ]; then
  kill -TERM "$WATCHDOG_PID" 2>/dev/null || true
fi
wait "$CHILD_PID"
RC=$?
set -e
exit "$RC"
