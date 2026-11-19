#!/bin/bash
# 默认走有线；临时走无线（手机热点，DHCP 地址会变）：ROBOT=sunrise@<ip> bash rsync.sh
REMOTE="${ROBOT:-sunrise@192.168.10.42}"
if [ "${CONFIRM_LAYOUT_MIGRATION:-0}" != "1" ]; then
    echo "mid70 分支已调整目录；请先停止旧服务并备份远端，再设置 CONFIRM_LAYOUT_MIGRATION=1。"
    echo "此脚本使用 --delete，部署后须重新编译和安装 Web service；不会自动迁移正在运行的服务。"
    exit 2
fi
_ENV="env -i HOME=/home/lsy PATH=/usr/bin:/usr/sbin:/bin:/sbin LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu"
RSYNC="$_ENV rsync -avz --progress --delete"
SSH="$_ENV ssh"

# ros_ws src + 脚本
# 本机 C1 驱动是软链接，排除掉，由下面单独同步实体目录；
# 不排除的话远端会变成悬空软链接，第二步 mkdir 失败
$RSYNC --exclude /src/input/drivers/sllidar_ros2 --exclude node_modules --exclude .git \
    /home/lsy/cs_project/robot/ros_ws/src \
    /home/lsy/cs_project/robot/ros_ws/make.sh \
    /home/lsy/cs_project/robot/ros_ws/make_remote.sh \
    $REMOTE:~/max_robot/ros_ws/

# sllidar 实体目录（--delete 自动清理远端多余文件，无需先 ssh rm）
$RSYNC \
    /home/lsy/cs_project/open_source/ros2_2d_slam/src/sllidar_ros2-main/ \
    $REMOTE:~/max_robot/ros_ws/src/input/drivers/sllidar_ros2/
