#!/bin/bash
# 錄 rosbag（計畫書「要記錄的資料」）。
#
#   bash record_bag.sh            /tel/ 底下的所有 topic：vision_bridge 收送的資料、/tel/server_time_offset，
#                                 LED 的結果和每一幀的明細（/tel/vision/designated、/tel/vision/led_debug），
#                                 YOLO 偏角（第 4 部分的 topic 也放在 /tel/ 底下，會自動錄到）
#   bash record_bag.sh --images   再加壓縮過的彩色影像和 camera_info：/camera/camera/color/image_raw/compressed、
#                                 /camera/camera/color/camera_info（vision.launch.py 的相機 namespace、名稱都是 camera）。
#                                 練習時錄；駁二現場一定要錄一份，也是 YOLO 的資料
#
# 存到 Pi 的 ~/bags/，在終端機按 Ctrl+C 結束。SD 卡只剩約 9 GB，含影像的錄完就搬到電腦。
# Pi 沒有 RTC 電池，資料夾名稱的日期時間不一定準；要跟 roboRIO 的紀錄對齊時看 bag 裡的 /tel/server_time_offset。
source /opt/ros/jazzy/setup.bash
[ -f "$HOME/ros2_ws/install/setup.bash" ] && source "$HOME/ros2_ws/install/setup.bash"
# 跟節點同一個 ROS_DOMAIN_ID、同樣只在本機，才錄得到
set -a; . "$(dirname "${BASH_SOURCE[0]}")/../config/ros.env"; set +a
set -eo pipefail

regex='^/tel/.*'
case "${1:-}" in
  "") ;;
  --images) regex='^/tel/.*|^/camera/.*/color/(image_raw/compressed|camera_info)$' ;;
  *) echo "用法：bash record_bag.sh [--images]" >&2; exit 2 ;;
esac

bag_dir="$HOME/bags"
mkdir -p "$bag_dir"
free_mb=$(df --output=avail -m "$bag_dir" | tail -n1 | tr -d ' ')
if [ "$free_mb" -lt 1000 ]; then
  echo "SD 卡只剩 ${free_mb} MB，先把 $bag_dir 裡舊的 bag 搬走或刪掉" >&2
  exit 1
fi
out="$bag_dir/tel-vision_$(date +%Y%m%d-%H%M%S)"
echo "錄到 $out（SD 卡剩 ${free_mb} MB），按 Ctrl+C 結束"
exec ros2 bag record -s mcap -e "$regex" -o "$out"
