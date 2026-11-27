#!/bin/bash
# 對手追蹤測試（第 5 部分，還沒接 LiDAR、roboRIO 時）：opponents_test_rio（假的 roboRIO，NT server）＋
# nav.launch.py nt_server:=127.0.0.1 lidar:=false（nav_bridge、定位、Nav2（不送目標）、opponent_tracker：跟比賽時一樣的
# CPU 負擔）＋ fake_scan scenario:=pi_test（opponent_sim.py 的劇本：會動、會停、原地轉的對手 A，只看得到輪子的對手 B，
# 5 顆球），最後印總結。
#
#   bash opponents_test.sh [--no-avoid-balls] [--record]
#
#   --no-avoid-balls   avoid_balls:=false（opponent_tracker 發 /scan_no_balls，costmap 改用它；scan_obstacles 不開），
#                      多量一次 /scan_no_balls 的頻率
#   --record           同時錄 rosbag（record_bag.sh 的 topic，含 /tel/opponents、/tel/opponent_detections、
#                      /tel/sim/opponents），存在紀錄資料夾的 bag/
#
# 約 50 秒：等 nav_bridge 對時 → 上半場停在起始框 6 s（opponent_tracker 不能送）→ 下半場：對手照劇本開、我們的車照
# opponent_sim.PI_TEST_ROBOT_STEPS 開（邊開邊轉、停著 AIM／SHOOT），/tel/opponents 經 nav_bridge 送到假的 roboRIO，
# 跟擷取時間那一刻的真實位置比（位置、速度、在不在動、B 停著不送、假目標、多舊、間隔；opponents_test_rio.py 開頭）。
# 最後印每個節點的 CPU（一個核心的百分比）、溫度。
#
# 先停 tel-nav.service（測完開回來；Ctrl+C 中途停止也會）。最後一行 PASS／FAIL，結束碼 0／1。
# 紀錄存在 ~/e2e/日期時間_opp/（opponents_test_rio.log、fake_scan.log、launch.log、cpu.txt、opponents.csv（每一筆
# /pi/opponents 跟真實位置的比較）；跟 e2e_test.sh 一起只留最近 20 次）。

source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -a; . "$(dirname "${BASH_SOURCE[0]}")/../config/ros.env"; set +a
SCRIPTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

usage() { sed -n '2,/^$/s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; exit 2; }

AVOID_BALLS=true RECORD=false
while [ $# -gt 0 ]; do
  case "$1" in
    --no-avoid-balls) AVOID_BALLS=false; shift ;;
    --record) RECORD=true; shift ;;
    *) echo "不認得：$1" >&2; usage ;;
  esac
done

WS="$HOME/ros2_ws"
LIB="$WS/install/tel_nav_bringup/lib/tel_nav_bringup"
FAKE_SCAN="$LIB/fake_scan"
RIO="$LIB/opponents_test_rio"
TRACKER="$WS/install/tel_opponents/lib/tel_opponents/opponent_tracker"
SERVICE=tel-nav.service
# 定位避障程式、測試程式的行程（跟 e2e_test.sh 一樣）；留下的 ros2 launch 也要關（只關節點的話 launch 會把它們重開）
PROCS='/lib/tel_nav_bridge/|/lib/tel_nav_bringup/|/lib/tel_opponents/|sllidar_node|ros2 launch tel_nav_bringup|/nav2_amcl/amcl|/nav2_map_server/|/nav2_lifecycle_manager/lifecycle_manager|/laser_filters/scan_to_scan_filter_chain|/tf2_ros/static_transform_publisher|/nav2_controller/controller_server|/nav2_planner/planner_server|/nav2_velocity_smoother/velocity_smoother|/nav2_bt_navigator/bt_navigator|ros2 bag record'
for f in "$FAKE_SCAN" "$RIO" "$TRACKER"; do
  [ -x "$f" ] || { echo "找不到 $f：先 VS Code「Pi：傳程式＋編譯」" >&2; exit 2; }
done
TITLE="對手追蹤（合成掃描、劇本 pi_test），$($AVOID_BALLS && echo 'Nav2 繞球（預設）' || echo 'avoid_balls:=false（/scan_no_balls）')"

OUT="$HOME/e2e/$(date +%Y%m%d-%H%M%S)_opp"
mkdir -p "$OUT" || exit 2
ls -1dt "$HOME"/e2e/*/ | tail -n +21 | xargs -r rm -rf --
echo "==== 對手追蹤測試：$TITLE"
echo "紀錄：$OUT"

alive() { local p; for p in "$@"; do kill -0 "$p" 2>/dev/null && echo "$p"; done; }
# 每個節點跑了多久、用了多少 CPU（從 /proc/<pid>/stat 算到小數點；ps 的 times 只到秒）
cpu_report() {
  local name pat pid ticks hz up start
  hz=$(getconf CLK_TCK)
  for name in nav_bridge:/lib/tel_nav_bridge/nav_bridge opponent_tracker:/lib/tel_opponents/opponent_tracker \
              scan_obstacles:/lib/tel_nav_bringup/scan_obstacles amcl:/nav2_amcl/amcl \
              scan_filter:/laser_filters/scan_to_scan scan_stamp:/lib/tel_nav_bringup/scan_stamp \
              controller_server:/nav2_controller/controller_server planner_server:/nav2_planner/planner_server \
              bt_navigator:/nav2_bt_navigator/bt_navigator velocity_smoother:/nav2_velocity_smoother/velocity_smoother \
              lifecycle_watchdog:/lib/tel_nav_bringup/lifecycle_watchdog fake_scan:/lib/tel_nav_bringup/fake_scan; do
    pat=${name#*:}
    pid=$(pgrep -f "$pat" | head -n1)
    [ -n "$pid" ] || continue
    read -r ticks start < <(awk '{print $14 + $15, $22}' "/proc/$pid/stat")
    up=$(awk -v s="$start" -v hz="$hz" '{printf "%.1f", $1 - s / hz}' /proc/uptime)
    awk -v n="${name%%:*}" -v t="$ticks" -v hz="$hz" -v up="$up" \
      'BEGIN { printf "    %-18s 跑了 %5.0f s，CPU %6.1f s（平均約 %5.1f%% 一個核心）\n", n, up, t / hz, 100 * t / hz / up }'
  done
  echo "    整片 Pi：$(awk '{printf "load %s %s %s", $1, $2, $3}' /proc/loadavg)；溫度 $(awk '{printf "%.1f °C", $1 / 1000}' /sys/class/thermal/thermal_zone0/temp 2>/dev/null)"
}
# 送 SIGINT，等到都結束（最多 $1 秒）；還在的送 TERM 再等 5 秒，最後 KILL
stop_pids() {
  local timeout=$1 i; shift
  local pids=($(alive "$@"))
  [ ${#pids[@]} -eq 0 ] && return 0
  kill -INT "${pids[@]}" 2>/dev/null
  for ((i = 0; i < timeout * 2; i++)); do
    pids=($(alive "${pids[@]}")); [ ${#pids[@]} -eq 0 ] && return 0; sleep 0.5
  done
  echo "注意：收到 SIGINT $timeout 秒還沒結束，送 TERM：$(ps -o pid=,args= -p "${pids[*]}" | cut -c1-120)"
  kill -TERM "${pids[@]}" 2>/dev/null
  for ((i = 0; i < 10; i++)); do
    pids=($(alive "${pids[@]}")); [ ${#pids[@]} -eq 0 ] && return 0; sleep 0.5
  done
  echo "注意：還是沒結束，送 KILL：${pids[*]}"
  kill -KILL "${pids[@]}" 2>/dev/null
}
stop_leftovers() {
  local left=($(pgrep -f "$PROCS"))
  [ ${#left[@]} -eq 0 ] && return 0
  echo "注意：$1還有這些在跑，直接關掉："
  pgrep -af "$PROCS" | cut -c1-150
  stop_pids 5 "${left[@]}"
}

WAS_ACTIVE=false STARTED=() CLEANED=false
cleanup() {
  $CLEANED && return
  CLEANED=true
  trap '' INT TERM HUP
  [ ${#STARTED[@]} -gt 0 ] && stop_pids 15 "${STARTED[@]}"
  stop_leftovers "關完之後"
  if $WAS_ACTIVE; then
    sudo systemctl start "$SERVICE"
    echo "$SERVICE 開回來了：$(systemctl is-active "$SERVICE")"
  else
    echo "$SERVICE 本來就沒在跑，沒有開回來（要開：sudo systemctl start $SERVICE）"
  fi
}
trap cleanup EXIT
trap 'echo; echo "中途停止"; exit 130' INT TERM HUP

state=$(systemctl is-active "$SERVICE")
if [ "$state" = active ] || [ "$state" = activating ]; then
  WAS_ACTIVE=true
  echo "停 $SERVICE"
  sudo systemctl stop "$SERVICE"
fi
stop_leftovers "停了服務"

cd "$OUT" || exit 2
set -m
ros2 launch tel_nav_bringup nav.launch.py nt_server:=127.0.0.1 lidar:=false avoid_balls:=$AVOID_BALLS \
  < /dev/null > launch.log 2>&1 &
LAUNCH=$!
"$FAKE_SCAN" --ros-args -p scenario:=pi_test -p start_file:="$OUT/start" < /dev/null > fake_scan.log 2>&1 &
SCAN=$!
STARTED=("$LAUNCH" "$SCAN")
if $RECORD; then
  bash "$SCRIPTS/record_bag.sh" --out "$OUT/bag" < /dev/null > record.log 2>&1 &
  STARTED+=("$!")
fi
"$RIO" --start-file "$OUT/start" --csv "$OUT/opponents.csv" < /dev/null > opponents_test_rio.log 2>&1 &
RIO_PID=$!
tail -n +1 -f opponents_test_rio.log --pid="$RIO_PID" &  # 邊跑邊印（opponents_test_rio 結束時一起結束）
set +m
STARTED+=("$RIO_PID")
if ! $AVOID_BALLS; then
  # 下半場一開始量 /scan_no_balls 的頻率（avoid_balls:=false：opponent_tracker 發、costmap 用）
  ( for ((i = 0; i < 120; i++)); do [ -e start ] && break; sleep 0.5; done
    timeout 8 ros2 topic hz /scan_no_balls > scan_no_balls_hz.txt 2>&1 ) &
fi
wait "$RIO_PID" 2>/dev/null
RIO_RC=$?
echo
echo "CPU（從節點開起來算的平均；下半場才追蹤，opponent_tracker 上半場不處理掃描）："
cpu_report | tee cpu.txt
echo
echo "關節點"
cleanup
echo
echo "opponent_tracker 的 log（30 s 統計、開始／停止追蹤）："
grep -E 'opponent_tracker' launch.log | grep -vE '\[(WARN|ERROR)\]' | sed -E 's/\[[0-9]+\.[0-9]+\] //' | tail -6
if ! $AVOID_BALLS; then
  echo "/scan_no_balls 的頻率："
  grep -E 'average rate' scan_no_balls_hz.txt | tail -1
fi
echo
echo "opponent_tracker、nav_bridge、scan_obstacles 的 WARN／ERROR（launch.log）："
grep -E '\[(WARN|ERROR)\]' launch.log | grep -E 'opponent_tracker|nav_bridge|scan_obstacles' \
  | sed -E 's/\[[0-9]+\.[0-9]+\] //' | sort | uniq -c | sort -rn | head -20
if [ $RIO_RC -eq 0 ]; then
  echo "==== PASS（紀錄：$OUT）"
  exit 0
fi
echo "==== FAIL（opponents_test_rio 結束碼 $RIO_RC；紀錄：$OUT）"
exit 1
