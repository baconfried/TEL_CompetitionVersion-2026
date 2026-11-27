#!/bin/bash
# AMCL 測試（還沒接 LiDAR 時）：amcl_test_rio（假的 roboRIO，NT server）＋ nav.launch.py nt_server:=127.0.0.1 lidar:=false
# （nav_bridge、scan_stamp、laser_filters、map_server、AMCL；Nav2 也開著，但不送目標：跟比賽時一樣的 CPU 負擔）＋ fake_scan（用場地＋/odom 合成 /scan），最後印兩邊的總結。
#
#   bash amcl_test.sh [--speed m/s] [--accel m/s²] [--no-restamp] [--kill-amcl 秒] [--record]
#
#   --speed、--accel   路線最快的速度、加速度（預設 2.0、3.0）
#   --no-restamp       不改掃描的時間戳（scan_restamp:=false，照 sllidar 的「一圈開始」），看「時間戳偏差」變多少
#   --kill-amcl 秒     路線開始後幾秒讓 AMCL 當掉（SIGKILL；launch 2 秒後重開，lifecycle_manager 4 秒沒收到 bond 後
#                      重新啟動）：nav_bridge 要先不送錯的位姿、再用 /rio/pose 重設 AMCL。會多繞一圈（--laps 2），重開後
#                      的位姿才算得到。例如 9.5（中間射擊點射完、開始繞圈）、12.5（邊開邊轉）、16.5（回來時停在射擊點）
#   --record           同時錄 rosbag（record_bag.sh 的 topic），存在紀錄資料夾的 bag/
#
# 一趟約 30 秒：起始框（故意擺歪 4 cm、−3 cm、1.5°）→ 中間射擊點 AIM、SHOOT → 場地裡繞一圈（邊開邊轉）→ 左欄射擊點
# AIM、SHOOT。里程計有 2% 的比例誤差、odom 座標系跟 map 不一樣；掃描跟 sllidar 一樣一圈 0.1 s（車子在動時點會歪）、
# 有雜訊和掉點、有地圖上沒有的對手和球、有自己的四個模組（laser_filters 要濾掉）。
# amcl_test_rio 檢查收斂、誤差、頻率、多舊、σ（PASS／FAIL 看它）；fake_scan 在 ROS 那邊也比一次。
#
# 先停 tel-nav.service（測完開回來；Ctrl+C 中途停止也會）。最後一行 PASS／FAIL，結束碼 0／1。
# 紀錄存在 ~/e2e/日期時間_amcl/（amcl_test_rio.log、fake_scan.log、launch.log、cpu.txt、lidar_pose.csv（每一筆
# /pi/lidar/pose 跟真實位姿的比較）；跟 e2e_test.sh 一起只留最近 20 次）。

source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -a; . "$(dirname "${BASH_SOURCE[0]}")/../config/ros.env"; set +a
SCRIPTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

usage() { sed -n '2,/^$/s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; exit 2; }

SPEED=2.0 ACCEL=3.0 RESTAMP=true RECORD=false KILL_AT=
while [ $# -gt 0 ]; do
  case "$1" in
    --speed) [ $# -ge 2 ] || usage; SPEED=$2; shift 2 ;;
    --accel) [ $# -ge 2 ] || usage; ACCEL=$2; shift 2 ;;
    --no-restamp) RESTAMP=false; shift ;;
    --record) RECORD=true; shift ;;
    --kill-amcl) [ $# -ge 2 ] || usage; KILL_AT=$2; shift 2 ;;
    *) echo "不認得：$1" >&2; usage ;;
  esac
done

WS="$HOME/ros2_ws"
LIB="$WS/install/tel_nav_bringup/lib/tel_nav_bringup"
FAKE_SCAN="$LIB/fake_scan"
RIO="$LIB/amcl_test_rio"
SERVICE=tel-nav.service
# 定位避障程式、測試程式的行程（跟 e2e_test.sh 一樣）；留下的 ros2 launch 也要關（只關節點的話 launch 會把它們重開）
PROCS='/lib/tel_nav_bridge/|/lib/tel_nav_bringup/|/lib/tel_opponents/|sllidar_node|ros2 launch tel_nav_bringup|/nav2_amcl/amcl|/nav2_map_server/|/nav2_lifecycle_manager/lifecycle_manager|/laser_filters/scan_to_scan_filter_chain|/tf2_ros/static_transform_publisher|/nav2_controller/controller_server|/nav2_planner/planner_server|/nav2_velocity_smoother/velocity_smoother|/nav2_bt_navigator/bt_navigator|ros2 bag record'
for f in "$FAKE_SCAN" "$RIO"; do
  [ -x "$f" ] || { echo "找不到 $f：先 VS Code「Pi：傳程式＋編譯」" >&2; exit 2; }
done
TITLE="AMCL（合成掃描），最快 $SPEED m/s、加速度 $ACCEL m/s²，$($RESTAMP && echo '時間戳改成一圈中間' || echo '時間戳不改（一圈開始）')$([ -n "$KILL_AT" ] && echo "，$KILL_AT 秒時把 AMCL 關掉")"

OUT="$HOME/e2e/$(date +%Y%m%d-%H%M%S)_amcl"
mkdir -p "$OUT" || exit 2
ls -1dt "$HOME"/e2e/*/ | tail -n +21 | xargs -r rm -rf --
echo "==== AMCL 測試：$TITLE"
echo "紀錄：$OUT"

alive() { local p; for p in "$@"; do kill -0 "$p" 2>/dev/null && echo "$p"; done; }
# 每個節點跑了多久、用了多少 CPU（ps 的 etimes：秒；times：累計的 CPU 秒數）
cpu_report() {
  local name pat pid et cpu
  for name in nav_bridge:/lib/tel_nav_bridge/nav_bridge amcl:/nav2_amcl/amcl scan_filter:/laser_filters/scan_to_scan \
              scan_stamp:/lib/tel_nav_bringup/scan_stamp map_server:__node:=map_server[[:space:]] \
              lifecycle_watchdog:/lib/tel_nav_bringup/lifecycle_watchdog fake_scan:/lib/tel_nav_bringup/fake_scan \
              controller_server:/nav2_controller/controller_server planner_server:/nav2_planner/planner_server \
              velocity_smoother:/nav2_velocity_smoother/velocity_smoother bt_navigator:/nav2_bt_navigator/bt_navigator; do
    pat=${name#*:}
    pid=$(pgrep -f "$pat" | head -n1)
    [ -n "$pid" ] || continue
    read -r et cpu < <(ps -o etimes=,times= -p "$pid")
    [ "${et:-0}" -gt 0 ] && printf '    %-12s 跑了 %3d s，CPU %3d s（平均約 %3d%% 一個核心）\n' "${name%%:*}" "$et" "$cpu" \
      "$((cpu * 100 / et))"
  done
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
ros2 launch tel_nav_bringup nav.launch.py nt_server:=127.0.0.1 lidar:=false scan_restamp:=$RESTAMP \
  < /dev/null > launch.log 2>&1 &
LAUNCH=$!
"$FAKE_SCAN" < /dev/null > fake_scan.log 2>&1 &
SCAN=$!
STARTED=("$LAUNCH" "$SCAN")
if $RECORD; then
  bash "$SCRIPTS/record_bag.sh" --out "$OUT/bag" < /dev/null > record.log 2>&1 &
  STARTED+=("$!")
fi
RIO_ARGS=(--speed "$SPEED" --accel "$ACCEL" --csv "$OUT/lidar_pose.csv")
[ -n "$KILL_AT" ] && RIO_ARGS+=(--kill-amcl-at "$KILL_AT" --kill-file "$OUT/kill_amcl" --laps 2)
"$RIO" "${RIO_ARGS[@]}" < /dev/null > amcl_test_rio.log 2>&1 &
RIO_PID=$!
tail -n +1 -f amcl_test_rio.log --pid="$RIO_PID" &  # 邊跑邊印（amcl_test_rio 結束時一起結束）
set +m
STARTED+=("$RIO_PID")
if [ -n "$KILL_AT" ]; then
  # amcl_test_rio 建立 kill_amcl 時讓 AMCL 當掉（SIGKILL，像 segfault；只送給它，launch 的 respawn 2 秒後重開）。
  # 不要用 SIGINT：AMCL 自己走 deactivate／cleanup 時剛好撞上 lifecycle_manager 要 reset 它，manager 會卡住（11/10 遇過）
  ( while kill -0 "$RIO_PID" 2>/dev/null; do
      if [ -e kill_amcl ]; then
        echo "[amcl_test.sh] 讓 AMCL 當掉（SIGKILL $(pgrep -f /nav2_amcl/amcl | tr '\n' ' ')），launch 會重開"
        pkill -KILL -f /nav2_amcl/amcl
        break
      fi
      sleep 0.1
    done ) &
fi
wait "$RIO_PID" 2>/dev/null
RIO_RC=$?
echo
echo "CPU："
cpu_report | tee cpu.txt
echo
echo "關節點"
cleanup
echo
sed -n '/^---- fake_scan 總結/,$p' fake_scan.log
echo
echo "AMCL、laser_filters、map_server、lifecycle_manager、scan_stamp、nav_bridge 的 WARN／ERROR（launch.log）："
grep -E '\[(WARN|ERROR)\]' launch.log | grep -E 'amcl|scan_filter|map_server|lifecycle|scan_stamp|nav_bridge|laser_tf' \
  | sed -E 's/\[[0-9]+\.[0-9]+\] //' | sort | uniq -c | sort -rn | head -20
if [ $RIO_RC -eq 0 ]; then
  echo "==== PASS（紀錄：$OUT）"
  exit 0
fi
echo "==== FAIL（amcl_test_rio 結束碼 $RIO_RC；紀錄：$OUT）"
exit 1
