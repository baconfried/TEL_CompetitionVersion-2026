#!/bin/bash
# 賽前檢查（VS Code「Pi：賽前檢查」）：服務、節點（沒有重複、沒有測試用的）、lifecycle、NT（roboRIO、heartbeat、時鐘漂移）、
# LiDAR（USB、/scan 的頻率）、掃描沒有假點（對得上地圖、車子旁邊、場地裡、costmap 的起點）、AMCL 位姿、溫度、CPU 頻率、
# SD 卡。每項 OK／NG／注意；沒接 roboRIO、LiDAR 時印「沒接」（不是程式壞了），跟著沒辦法檢查的印「--」。有 NG 或有東西
# 沒接時結束碼是 1。約 10 秒（沒接 roboRIO 時多等 3 秒連線）。
#   bash prematch_check.sh                        roboRIO（10.69.98.2）
#   bash prematch_check.sh --nt-server 127.0.0.1  沒有 roboRIO、用假的 roboRIO 試這支程式時（prematch_test.sh）
# 檢查的內容在 tel_nav_bringup/prematch_check.py 開頭；程式看不到的（風扇、線、電源、LiDAR）在 README.md「賽前檢查」。
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
# 跟節點同一個 ROS_DOMAIN_ID、同樣只在本機，才看得到它們
set -a; . "$(dirname "${BASH_SOURCE[0]}")/../config/ros.env"; set +a
exec "$HOME/ros2_ws/install/tel_nav_bringup/lib/tel_nav_bringup/prematch_check" "$@"
