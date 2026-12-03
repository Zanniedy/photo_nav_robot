#!/usr/bin/env bash
# 一键安装并启用 Max Robot 开机自启 systemd 服务（max-robot-gateway.service）
#
# 用法：
#   1. 从开发机一键远程安装到板端：
#      bash tools/install_autostart_service.sh sunrise@192.168.1.130
#   2. 直接在板端本机安装：
#      bash tools/install_autostart_service.sh --local
#
# 常用管理命令（板端）：
#   sudo systemctl status  max-robot-gateway
#   sudo systemctl restart max-robot-gateway
#   sudo systemctl stop    max-robot-gateway
#   sudo systemctl disable max-robot-gateway
#   journalctl -u max-robot-gateway -f

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET="${1:-sunrise@192.168.1.130}"
SERVICE_NAME="max-robot-gateway.service"

install_local() {
  local dest_dir="${HOME}/max_robot"
  mkdir -p "$dest_dir"
  install -m 0755 "${SCRIPT_DIR}/cleanup_ros_env.sh" "${dest_dir}/cleanup_ros_env.sh"
  install -m 0755 "${SCRIPT_DIR}/start_gateway_service.sh" "${dest_dir}/start_gateway_service.sh"
  # 停用历史遗留的旧版用户级 Web UI 自启服务（避免每 5s 崩溃重启及误清 FastDDS SHM）
  XDG_RUNTIME_DIR="/run/user/$(id -u)" systemctl --user disable --now max_nav_robot.service 2>/dev/null || true
  sudo install -m 0644 "${SCRIPT_DIR}/${SERVICE_NAME}" "/etc/systemd/system/${SERVICE_NAME}"
  sudo systemctl daemon-reload
  sudo systemctl enable "${SERVICE_NAME}"
  sudo systemctl restart "${SERVICE_NAME}"
  sleep 2
  sudo systemctl --no-pager -l status "${SERVICE_NAME}" || true
}

if [ "$TARGET" = "--local" ]; then
  install_local
  exit 0
fi

echo "[1/3] 上传开机自启脚本与 systemd 服务定义到 ${TARGET}..."
ssh "$TARGET" "mkdir -p ~/max_robot"
scp -q \
  "${SCRIPT_DIR}/cleanup_ros_env.sh" \
  "${SCRIPT_DIR}/start_gateway_service.sh" \
  "${SCRIPT_DIR}/${SERVICE_NAME}" \
  "${TARGET}:~/max_robot/"

echo "[2/3] 清理遗留旧服务并注册启用 ${SERVICE_NAME}..."
ssh "$TARGET" "set -e
  XDG_RUNTIME_DIR=/run/user/\$(id -u) systemctl --user disable --now max_nav_robot.service 2>/dev/null || true
  chmod +x ~/max_robot/cleanup_ros_env.sh ~/max_robot/start_gateway_service.sh
  sudo mv ~/max_robot/${SERVICE_NAME} /etc/systemd/system/${SERVICE_NAME}
  sudo chmod 0644 /etc/systemd/system/${SERVICE_NAME}
  sudo systemctl daemon-reload
  sudo systemctl enable ${SERVICE_NAME}
  sudo systemctl restart ${SERVICE_NAME}
"

echo "[3/3] 检查服务运行状态..."
ssh "$TARGET" "sleep 4; systemctl is-enabled ${SERVICE_NAME}; systemctl is-active ${SERVICE_NAME}; sudo systemctl --no-pager -n 15 status ${SERVICE_NAME} || true"
