#!/bin/bash
# 机器人上执行一次：把 max_nav_robot.service 装成 systemd 用户服务，开机（不用登录）自动起 start.sh
#   bash ~/max_robot/ros_ws/src/application/web/install_service.sh            # 安装并启用（下次开机生效）
#   bash ~/max_robot/ros_ws/src/application/web/install_service.sh --now      # 同时马上起（会先停掉手动起的后端）
#   bash ~/max_robot/ros_ws/src/application/web/install_service.sh --remove   # 卸载
# 用用户服务而不是系统服务：redeploy.sh 重启不用 sudo；PulseAudio（语音）在用户会话里
set -eu
HERE="$(cd "$(dirname "$0")" && pwd)"
UNIT=max_nav_robot.service
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"

if [ "${1:-}" = "--remove" ]; then
  systemctl --user disable --now "$UNIT" || true
  rm -f "$HOME/.config/systemd/user/$UNIT"
  systemctl --user daemon-reload
  echo "已卸载（linger 没关，要关：sudo loginctl disable-linger $USER）"
  exit 0
fi

# linger：没人登录时用户的 systemd 也在跑，开机就起用户服务
if [ "$(loginctl show-user "$USER" -p Linger --value 2>/dev/null)" != "yes" ]; then
  echo "开 linger（要 sudo）"
  sudo loginctl enable-linger "$USER"
fi

mkdir -p "$HOME/.config/systemd/user"
# 拷贝而不是软链接：rsync 改了仓库里的文件不会悄悄改掉正在用的服务，改了要重新跑本脚本
cp "$HERE/$UNIT" "$HOME/.config/systemd/user/$UNIT"
systemctl --user daemon-reload
systemctl --user enable "$UNIT"

if [ "${1:-}" = "--now" ]; then
  # 手动起的后端会占 8000 端口，交给 redeploy.sh 停干净再由服务起来
  bash "$HERE/redeploy.sh"
fi
systemctl --user --no-pager status "$UNIT" | head -5 || true
