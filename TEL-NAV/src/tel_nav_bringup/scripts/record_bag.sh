#!/bin/bash
# 錄 rosbag（計畫書「要記錄的資料」、HANDOFF「測試方式」）。
#
#   bash record_bag.sh [--out 資料夾]
#                        /tel/ 底下的所有 topic（nav_bridge 收送的資料、/tel/server_time_offset、對手偵測的結果，
#                        之後每個部分的 topic 也放在 /tel/ 底下，會自動錄到），再加 LiDAR、定位、Nav2 的標準 topic：
#                        /scan（sllidar 原始的）、/scan_filtered、/scan_obstacles、/scan_no_balls（avoid_balls:=false 時）、/amcl_pose、/tf、/tf_static、/odom、/initialpose、/map、/plan、
#                        /cmd_vel*、/goal_pose、兩個 costmap
#                        （不錄 AMCL 的 /particle_cloud：粒子多的時候一小時好幾 GB）。駁二現場一定要錄一份
#
# 存到 Pi 的 ~/bags/，在終端機按 Ctrl+C 結束。
# Pi 沒有 RTC 電池，資料夾名稱的日期時間不一定準；要跟 roboRIO 的紀錄對齊時看 bag 裡的 /tel/server_time_offset。
source /opt/ros/jazzy/setup.bash
[ -f "$HOME/ros2_ws/install/setup.bash" ] && source "$HOME/ros2_ws/install/setup.bash"
# 跟節點同一個 ROS_DOMAIN_ID、同樣只在本機，才錄得到
set -a; . "$(dirname "${BASH_SOURCE[0]}")/../config/ros.env"; set +a
set -eo pipefail

out=""
if [ "$1" = --out ] && [ $# -eq 2 ]; then
  out=$2  # amcl_test.sh --record：存到測試的紀錄資料夾
elif [ $# -gt 0 ]; then
  echo "用法：bash record_bag.sh [--out 資料夾]" >&2
  exit 2
fi
regex='^/tel/.*|^/(scan|scan_filtered|scan_obstacles|scan_no_balls|amcl_pose|tf|tf_static|odom|initialpose|map|plan|goal_pose)$|^/cmd_vel.*|^/(local|global)_costmap/costmap$'

bag_dir="$HOME/bags"
[ -n "$out" ] && bag_dir=$(dirname "$out")
mkdir -p "$bag_dir"
free_mb=$(df --output=avail -m "$bag_dir" | tail -n1 | tr -d ' ')
if [ "$free_mb" -lt 1000 ]; then
  echo "SD 卡只剩 ${free_mb} MB，先把 $bag_dir 裡舊的 bag 搬走或刪掉" >&2
  exit 1
fi
[ -n "$out" ] || out="$bag_dir/tel-nav_$(date +%Y%m%d-%H%M%S)"
echo "錄到 $out（SD 卡剩 ${free_mb} MB），按 Ctrl+C 結束"
exec ros2 bag record -s mcap -e "$regex" -o "$out"
