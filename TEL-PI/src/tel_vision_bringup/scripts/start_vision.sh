#!/bin/bash
# tel-vision.service 執行的指令：載入 ROS、工作區、ros.env，啟動整套視覺程式（vision.launch.py）。
# 手動測試時先停掉服務（sudo systemctl stop tel-vision.service），再：
#   bash start_vision.sh                       # 連 roboRIO
#   bash start_vision.sh nt_server:=127.0.0.1  # 連同一片 Pi 上的假 roboRIO
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -a; . "$(dirname "${BASH_SOURCE[0]}")/../config/ros.env"; set +a
exec ros2 launch tel_vision_bringup vision.launch.py "$@"
