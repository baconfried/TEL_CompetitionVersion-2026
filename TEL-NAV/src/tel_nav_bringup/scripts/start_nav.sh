#!/bin/bash
# tel-nav.service 執行的指令：載入 ROS、工作區、ros.env，啟動整套定位避障程式（nav.launch.py）。
# 比賽要改的開關（avoid_balls 等）在 config/nav_options.env（第 6 部分）。
# 手動測試時先停掉服務（sudo systemctl stop tel-nav.service），再：
#   bash start_nav.sh               # 跟服務一樣
#   bash start_nav.sh lidar:=false  # 不開 LiDAR（後面給的 launch 參數蓋掉 nav_options.env 的）
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
CONFIG="$(dirname "${BASH_SOURCE[0]}")/../config"
set -a; . "$CONFIG/ros.env"; set +a
AVOID_BALLS=true
[ -f "$CONFIG/nav_options.env" ] && . "$CONFIG/nav_options.env"
exec ros2 launch tel_nav_bringup nav.launch.py "avoid_balls:=$AVOID_BALLS" "$@"
