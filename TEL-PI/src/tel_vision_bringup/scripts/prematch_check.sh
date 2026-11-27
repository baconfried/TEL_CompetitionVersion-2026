#!/bin/bash
# 賽前檢查（VS Code「Pi：賽前檢查」）：服務（含 logind 的 RemoveIPC）、節點（沒有重複、沒有測試用的）、NT（roboRIO、
# heartbeat、時鐘漂移）、相機（USB 3、曝光設定）、YOLO 模型、溫度、CPU 頻率、SD 卡。每項 OK／NG／注意，有 NG 時結束碼
# 是 1。約 10 秒。
#   bash prematch_check.sh                        roboRIO（10.69.98.2）
#   bash prematch_check.sh --nt-server 127.0.0.1  沒有 roboRIO、用 fake_rio 試這支程式時
# 檢查的內容在 tel_vision_bringup/prematch_check.py 開頭；程式看不到的（風扇、線、鏡頭）在 README.md「賽前檢查」。
source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
# 跟節點同一個 ROS_DOMAIN_ID、同樣只在本機，才看得到它們
set -a; . "$(dirname "${BASH_SOURCE[0]}")/../config/ros.env"; set +a
exec "$HOME/ros2_ws/install/tel_vision_bringup/lib/tel_vision_bringup/prematch_check" "$@"
