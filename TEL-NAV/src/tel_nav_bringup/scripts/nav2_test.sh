#!/bin/bash
# Nav2 測試（還沒接 LiDAR、roboRIO 時）：nav2_test_rio（假的 roboRIO，NT server；車子照 Nav2 的速度指令開）＋
# nav.launch.py nt_server:=127.0.0.1 lidar:=false（整套：nav_bridge、laser_filters、AMCL、Nav2）＋ fake_scan（用場地＋/odom
# 合成 /scan，場地上有一台對手、6 顆球），最後印總結和每個節點的 CPU。
#
#   bash nav2_test.sh [--record] [--kill 節點]
#
#   --record      同時錄 rosbag（record_bag.sh 的 topic），存在紀錄資料夾的 bag/
#   --kill 節點   中間射擊點射完、開往左邊備用點的半路，SIGKILL 這個 Nav2 節點（像 segfault；launch 2 秒後重開，
#                 lifecycle_watchdog 重新 configure、activate）：controller_server、planner_server、velocity_smoother、
#                 bt_navigator。那一次開車的結果不管（roboRIO 會改走直線），看它多久重新 active、之後的開車都要對
#
# 腳本（nav2_test_rio.py 的 SCRIPT）：起始框 → 中間射擊點（AIM、SHOOT）→ 開到一半換目標 → 左欄射擊點 → 繞過對手 →
# roboRIO 取消 → 目標在紅線的 keepout 裡（規劃失敗）→ 目標在對手身上（規劃失敗）→ 左邊備用點。檢查每次的結果、到達時
# 離目標多遠、第一個速度指令多快、規劃失敗多快回報、取消後指令停了沒有、車框沒有壓到紅線、沒有撞到對手和牆、速度指令
# 有經 nav_bridge 送出（編號、時間）。約 1.5 分鐘（Nav2 開好要 10–20 秒）。
#
# 先停 tel-nav.service（測完開回來；Ctrl+C 中途停止也會）。最後一行 PASS／FAIL，結束碼 0／1。
# 紀錄存在 ~/e2e/日期時間_nav2/（nav2_test_rio.log、fake_scan.log、launch.log、cpu.txt、track.csv（車子的軌跡）；
# 跟 e2e_test.sh、amcl_test.sh 一起只留最近 20 次）。

source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -a; . "$(dirname "${BASH_SOURCE[0]}")/../config/ros.env"; set +a
SCRIPTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

usage() { sed -n '2,/^$/s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; exit 2; }

RECORD=false KILL=
while [ $# -gt 0 ]; do
  case "$1" in
    --record) RECORD=true; shift ;;
    --kill) [ $# -ge 2 ] || usage; KILL=$2; shift 2 ;;
    *) echo "不認得：$1" >&2; usage ;;
  esac
done

WS="$HOME/ros2_ws"
LIB="$WS/install/tel_nav_bringup/lib/tel_nav_bringup"
FAKE_SCAN="$LIB/fake_scan"
RIO="$LIB/nav2_test_rio"
SERVICE=tel-nav.service
case "$KILL" in
  '') ;;
  controller_server) KILL_PAT=/nav2_controller/controller_server ;;
  planner_server) KILL_PAT=/nav2_planner/planner_server ;;
  velocity_smoother) KILL_PAT=/nav2_velocity_smoother/velocity_smoother ;;
  bt_navigator) KILL_PAT=/nav2_bt_navigator/bt_navigator ;;
  *) echo "--kill 只能是 controller_server、planner_server、velocity_smoother、bt_navigator：$KILL" >&2; exit 2 ;;
esac
# 定位避障程式、測試程式的行程（跟 e2e_test.sh 一樣）；留下的 ros2 launch 也要關（只關節點的話 launch 會把它們重開）
PROCS='/lib/tel_nav_bridge/|/lib/tel_nav_bringup/|/lib/tel_opponents/|sllidar_node|ros2 launch tel_nav_bringup|/nav2_amcl/amcl|/nav2_map_server/|/nav2_lifecycle_manager/lifecycle_manager|/laser_filters/scan_to_scan_filter_chain|/tf2_ros/static_transform_publisher|/nav2_controller/controller_server|/nav2_planner/planner_server|/nav2_velocity_smoother/velocity_smoother|/nav2_bt_navigator/bt_navigator|ros2 bag record'
for f in "$FAKE_SCAN" "$RIO"; do
  [ -x "$f" ] || { echo "找不到 $f：先 VS Code「Pi：傳程式＋編譯」" >&2; exit 2; }
done

OUT="$HOME/e2e/$(date +%Y%m%d-%H%M%S)_nav2"
mkdir -p "$OUT" || exit 2
ls -1dt "$HOME"/e2e/*/ | tail -n +21 | xargs -r rm -rf --
echo "==== Nav2 測試（合成掃描，車子照 Nav2 的速度指令開）"
echo "紀錄：$OUT"

alive() { local p; for p in "$@"; do kill -0 "$p" 2>/dev/null && echo "$p"; done; }
# 每個節點：名稱和 pgrep -f 的樣式（map_server、filter_mask_server 是同一個執行檔，用節點名稱分）
NODES=(
  "nav_bridge|/lib/tel_nav_bridge/nav_bridge"
  "controller_server|/nav2_controller/controller_server"
  "planner_server|/nav2_planner/planner_server"
  "velocity_smoother|/nav2_velocity_smoother/velocity_smoother"
  "bt_navigator|/nav2_bt_navigator/bt_navigator"
  "amcl|/nav2_amcl/amcl"
  "scan_filter|/laser_filters/scan_to_scan"
  "scan_stamp|/lib/tel_nav_bringup/scan_stamp"
  "scan_obstacles|/lib/tel_nav_bringup/scan_obstacles"
  "map_server|__node:=map_server( |$)"
  "filter_mask_server|__node:=filter_mask_server"
  "costmap_filter_info|/nav2_map_server/costmap_filter_info_server"
  "lifecycle_mgr_loc|__node:=lifecycle_manager_localization"
  "lifecycle_mgr_nav|__node:=lifecycle_manager_navigation"
  "lifecycle_watchdog|/lib/tel_nav_bringup/lifecycle_watchdog"
  "fake_scan（測試用）|/lib/tel_nav_bringup/fake_scan"
  "nav2_test_rio（測試用）|/lib/tel_nav_bringup/nav2_test_rio"
)
# 每個節點用了多少 CPU 時間（/proc/<pid>/stat 的 utime＋stime，單位 clock tick）：「名稱 pid tick」一行一個
cpu_snapshot() {
  local entry name pat pid
  for entry in "${NODES[@]}"; do
    name=${entry%%|*}; pat=${entry#*|}
    pid=$(pgrep -f -- "$pat" | head -n1)
    [ -n "$pid" ] && echo "$name $pid $(awk '{print $14 + $15}' "/proc/$pid/stat" 2>/dev/null)"
  done
  echo "_total 0 $(awk '/^cpu /{print $2 + $3 + $4 + $7 + $8}' /proc/stat)"
}
# 兩個快照之間每個節點平均用了多少（一個核心的百分比）
cpu_report() {
  local hz dt
  hz=$(getconf CLK_TCK)
  dt=$(awk -v a="$2" -v b="$4" 'BEGIN{print b - a}')
  awk -v hz="$hz" -v dt="$dt" -v ncpu="$(nproc)" '
    FNR == 1 { file++ }
    file == 1 { p1[$1] = $2; t1[$1] = $3; next }
    { if ($1 == "_total") { printf "    %-24s %5.0f%%（%d 個核心加起來，最多 %d%%）\n", "整片 Pi", ($3 - t1[$1]) / hz / dt * 100, ncpu, ncpu * 100; next }
      if (!($1 in p1)) { printf "    %-24s （開始時沒在跑）\n", $1; next }
      note = (p1[$1] != $2) ? "（中途重開過，不準）" : ""
      printf "    %-24s %5.1f%% 一個核心%s\n", $1, ($3 - t1[$1]) / hz / dt * 100, note }' "$1" "$3"
  echo "    （$(printf '%.0f' "$dt") 秒的平均：Nav2 開好之後到測試結束）"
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
# job control：背景的程式各自一個 process group，kill -INT 關得掉（見 e2e_test.sh）
set -m
ros2 launch tel_nav_bringup nav.launch.py nt_server:=127.0.0.1 lidar:=false < /dev/null > launch.log 2>&1 &
LAUNCH=$!
"$FAKE_SCAN" < /dev/null > fake_scan.log 2>&1 &
SCAN=$!
STARTED=("$LAUNCH" "$SCAN")
if $RECORD; then
  bash "$SCRIPTS/record_bag.sh" --out "$OUT/bag" < /dev/null > record.log 2>&1 &
  STARTED+=("$!")
fi
RIO_ARGS=(--ready-file "$OUT/nav2_ready" --csv "$OUT/track.csv")
[ -n "$KILL" ] && RIO_ARGS+=(--kill-file "$OUT/kill_nav2" --recovered-file "$OUT/recovered")
"$RIO" "${RIO_ARGS[@]}" < /dev/null > nav2_test_rio.log 2>&1 &
RIO_PID=$!
tail -n +1 -f nav2_test_rio.log --pid="$RIO_PID" &  # 邊跑邊印（nav2_test_rio 結束時一起結束）
set +m
STARTED+=("$RIO_PID")
# Nav2 開好了（要等 nav2_test_rio 送 /rio/odom、AMCL 收到掃描，TF 才有）→ 建立 nav2_ready。看 lifecycle_manager_navigation
# 的「Managed nodes are active」（前面有顏色碼），或 lifecycle_watchdog 看到 bt_navigator（最後一個）變成 active
# （manager 中途放棄、watchdog 接著開好的時候）
( while kill -0 "$RIO_PID" 2>/dev/null; do
    if grep -qE 'lifecycle_manager_navigation\]: .*Managed nodes are active|lifecycle_watchdog\]: bt_navigator：[a-z]+ → active' \
        launch.log 2>/dev/null; then
      cpu_snapshot > cpu_start.txt
      date +%s.%N > cpu_start_time
      touch nav2_ready
      echo "[nav2_test.sh] lifecycle_manager_navigation：Nav2 開好了"
      break
    fi
    sleep 0.5
  done ) &
if [ -n "$KILL" ]; then
  # nav2_test_rio 建立 kill_nav2 時 SIGKILL 那個節點（只送給它），等 lifecycle_watchdog 看到它重新 active 就建立 recovered
  ( while kill -0 "$RIO_PID" 2>/dev/null; do
      if [ -e kill_nav2 ]; then
        n0=$(wc -l < launch.log)
        echo "[nav2_test.sh] SIGKILL $KILL（$(pgrep -f "$KILL_PAT" | tr '\n' ' ')），launch 2 秒後重開"
        pkill -KILL -f "$KILL_PAT"
        while kill -0 "$RIO_PID" 2>/dev/null; do
          if tail -n +"$((n0 + 1))" launch.log | grep -qE "lifecycle_watchdog\]: $KILL：[a-z]+ → active"; then
            touch recovered
            echo "[nav2_test.sh] lifecycle_watchdog：$KILL 重新 active 了"
            break
          fi
          sleep 0.2
        done
        break
      fi
      sleep 0.1
    done ) &
fi
wait "$RIO_PID" 2>/dev/null
RIO_RC=$?
echo
if [ -f cpu_start.txt ]; then
  cpu_snapshot > cpu_end.txt
  echo "CPU（Nav2 開好之後到測試結束）：" | tee cpu.txt
  cpu_report cpu_start.txt "$(cat cpu_start_time)" cpu_end.txt "$(date +%s.%N)" | tee -a cpu.txt
  echo "    溫度 $(awk '{printf "%.0f ", $1 / 1000}' /sys/class/thermal/thermal_zone*/temp)°C；CPU 頻率 $(awk '{printf "%.0f ", $1 / 1000}' /sys/devices/system/cpu/cpufreq/policy*/scaling_cur_freq) MHz" | tee -a cpu.txt
fi
echo
echo "關節點"
cleanup
echo
sed -n '/^---- fake_scan 總結/,$p' fake_scan.log
echo
echo "controller_server 趕不上 20 Hz 的次數（Control loop missed its desired rate）：$(grep -c 'Control loop missed its desired rate' launch.log)"
echo "Nav2、AMCL、nav_bridge 等的 WARN／ERROR（launch.log）："
grep -E '\[(WARN|ERROR)\]' launch.log | grep -vE 'Control loop missed' | sed -E 's/\[[0-9]+\.[0-9]+\] //' \
  | sed -E 's/[0-9]+\.[0-9]+/N/g' | sort | uniq -c | sort -rn | head -25
if [ $RIO_RC -eq 0 ]; then
  echo "==== PASS（紀錄：$OUT）"
  exit 0
fi
echo "==== FAIL（nav2_test_rio 結束碼 $RIO_RC；紀錄：$OUT）"
exit 1
