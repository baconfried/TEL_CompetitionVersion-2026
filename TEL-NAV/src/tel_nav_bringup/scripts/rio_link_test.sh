#!/bin/bash
# 跟 roboRIO 的程式對接（第 6 部分 11/12；還沒有真的 roboRIO、LiDAR 時）：筆電跑 TEL-RIO 的 roboRIO 模擬
# （./gradlew simulateMatch -PrealPi -Pwhich=nav，NT server），經 ssh -R 5810 接到這片 Pi 上真的整套程式＋fake_scan。
# 由筆電的 TEL-RIO/scripts/nav_link_test.sh 叫（VS Code「電腦＋Pi：對接測試（roboRIO 模擬）」），一般不用自己跑。
#
#   bash rio_link_test.sh [--side left|right] [--half first|second] [--stop-at 秒] [--clutter|--no-clutter]
#
#   --side        起始框（要跟 roboRIO 模擬的 -Pside 一樣；預設 left）：fake_scan 的 map_from_odom 用它
#                 （模擬裡 roboRIO 的 /rio/odom 從開機的 (0, 0, 0) 算起、開賽時車子在起始框，所以真值 = 起始框 ∘ odom、
#                 odom_scale 1.0）
#   --half        下半場（second）時 fake_scan 預設放一台停著的對手和 6 顆球（--clutter），對手追蹤會送 /pi/opponents
#   --stop-at 秒  roboRIO 開賽（第一次 DRIVE）後幾秒把這片 Pi 的程式關掉（模擬 Pi 中途離線，roboRIO 要改走直線）
#   --clutter／--no-clutter  場地上放不放 fake_scan 的對手和球（上半場預設不放：上半場自己一個場地）
#
# 做的事：停 tel-nav.service → nav.launch.py nt_server:=127.0.0.1 lidar:=false（ssh -R 讓 Pi 的 127.0.0.1:5810 接到筆電）
# ＋fake_scan → 印 ready（筆電看到才開模擬）→ 等筆電建立 ~/e2e/rio.done（模擬跑完）→ 關節點 → 印這邊的總結：nav_bridge
# 連上 roboRIO、Nav2 開好了、沒有節點掛掉、fake_scan 的 AMCL 誤差、nav_bridge 的 30 s 統計和 WARN → 開回服務。
# 最後一行 PASS／FAIL。紀錄在 ~/e2e/日期時間_rio-nav/（launch.log、fake_scan.log）。ssh 斷線（SIGHUP）也會收尾。

source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -a; . "$(dirname "${BASH_SOURCE[0]}")/../config/ros.env"; set +a

usage() { sed -n '2,/^$/s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; exit 2; }
SIDE=left HALF=first STOP_AT= CLUTTER=
while [ $# -gt 0 ]; do
  case "$1" in
    --side) [ $# -ge 2 ] || usage; SIDE=$2; shift 2 ;;
    --half) [ $# -ge 2 ] || usage; HALF=$2; shift 2 ;;
    --stop-at) [ $# -ge 2 ] || usage; STOP_AT=$2; shift 2 ;;
    --clutter) CLUTTER=true; shift ;;
    --no-clutter) CLUTTER=false; shift ;;
    *) echo "不認得：$1" >&2; usage ;;
  esac
done
[[ $SIDE =~ ^(left|right)$ ]] || { echo "--side 要是 left 或 right" >&2; exit 2; }
[[ $HALF =~ ^(first|second)$ ]] || { echo "--half 要是 first 或 second" >&2; exit 2; }
[ -z "$STOP_AT" ] || [[ $STOP_AT =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "--stop-at 要是秒數" >&2; exit 2; }
[ -n "$CLUTTER" ] || { [ "$HALF" = second ] && CLUTTER=true || CLUTTER=false; }

WS="$HOME/ros2_ws"
FAKE_SCAN="$WS/install/tel_nav_bringup/lib/tel_nav_bringup/fake_scan"
SERVICE=tel-nav.service
PROCS='/lib/tel_nav_bridge/|/lib/tel_nav_bringup/|/lib/tel_opponents/|sllidar_node|ros2 launch tel_nav_bringup|/nav2_amcl/amcl|/nav2_map_server/|/nav2_lifecycle_manager/lifecycle_manager|/laser_filters/scan_to_scan_filter_chain|/tf2_ros/static_transform_publisher|/nav2_controller/controller_server|/nav2_planner/planner_server|/nav2_velocity_smoother/velocity_smoother|/nav2_bt_navigator/bt_navigator'
[ -x "$FAKE_SCAN" ] || { echo "找不到 $FAKE_SCAN：先 VS Code「Pi：傳程式＋編譯」" >&2; exit 2; }
START=$(python3 -c "from tel_nav_bringup import field_spec; print('[%r, %r, %r]' % tuple(float(v) for v in field_spec.START_POSES['$SIDE']))") || exit 2

OUT="$HOME/e2e/$(date +%Y%m%d-%H%M%S)_rio-nav"
mkdir -p "$OUT" || exit 2
ls -1dt "$HOME"/e2e/*/ | tail -n +21 | xargs -r rm -rf --
rm -f "$HOME/e2e/rio.done"
echo "==== 對接測試（定位避障 Pi）：$SIDE 側、$([ "$HALF" = first ] && echo 上半場 || echo 下半場)$([ -n "$STOP_AT" ] && echo "、開賽 $STOP_AT 秒停掉 Pi")$($CLUTTER && echo '、場地上有對手和球')"
echo "紀錄：$OUT"
cd "$OUT" || exit 2

alive() { local p; for p in "$@"; do kill -0 "$p" 2>/dev/null && echo "$p"; done; }
stop_pids() {
  local timeout=$1 i; shift
  local pids=($(alive "$@"))
  [ ${#pids[@]} -eq 0 ] && return 0
  kill -INT "${pids[@]}" 2>/dev/null
  for ((i = 0; i < timeout * 2; i++)); do
    pids=($(alive "${pids[@]}")); [ ${#pids[@]} -eq 0 ] && return 0; sleep 0.5
  done
  kill -TERM "${pids[@]}" 2>/dev/null
  for ((i = 0; i < 10; i++)); do
    pids=($(alive "${pids[@]}")); [ ${#pids[@]} -eq 0 ] && return 0; sleep 0.5
  done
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

set -m
ros2 launch tel_nav_bringup nav.launch.py nt_server:=127.0.0.1 lidar:=false < /dev/null > launch.log 2>&1 &
LAUNCH=$!
"$FAKE_SCAN" --ros-args -p "map_from_odom:=$START" -p odom_scale:=1.0 -p clutter:=$CLUTTER \
  < /dev/null > fake_scan.log 2>&1 &
SCAN=$!
set +m
STARTED=("$LAUNCH" "$SCAN")
sleep 8  # 定位開好（Nav2 要等 roboRIO 的 /rio/odom）
if ! kill -0 "$LAUNCH" 2>/dev/null; then
  echo "ros2 launch 結束了：看 $OUT/launch.log"
  exit 1
fi
echo "ready"

STOPPED_AT=
for ((i = 0; i < 1200; i++)); do  # 最多 10 分鐘
  [ -e "$HOME/e2e/rio.done" ] && break
  if [ -n "$STOP_AT" ] && [ -z "$STOPPED_AT" ]; then
    # 開賽 = nav_bridge 第一次印「階段：… DRIVE」（log 有顏色碼、時間戳是 ROS 時間）
    t0=$(grep -m1 -aE '\[nav_bridge\]: 階段：[A-Z]+ DRIVE' launch.log | sed -nE 's/.*\[([0-9]+\.[0-9]+)\] \[nav_bridge\].*/\1/p')
    if [ -n "$t0" ] && awk -v t0="$t0" -v s="$STOP_AT" -v now="$(date +%s.%N)" 'BEGIN { exit !(now >= t0 + s) }'; then
      echo "開賽 $STOP_AT 秒：關掉這片 Pi 的程式（模擬 Pi 中途離線）"
      stop_pids 15 "${STARTED[@]}"
      STOPPED_AT=$(date +%s.%N)
    fi
  fi
  sleep 0.5
done
[ -e "$HOME/e2e/rio.done" ] || echo "注意：10 分鐘都沒等到筆電的 rio.done，自己收尾"
rm -f "$HOME/e2e/rio.done"
echo "關節點"
cleanup
echo

# ---- 這邊的總結 ----
FAILS=0
ok() { echo "OK   $*"; }
ng() { echo "NG   $*"; FAILS=$((FAILS + 1)); }
# 關節點（SIGINT）之後的 log 不看
CUT=$(grep -n -m1 -aE "user interrupted|sending signal 'SIG" launch.log | cut -d: -f1)
LOG=$( [ -n "$CUT" ] && head -n $((CUT - 1)) launch.log || cat launch.log)
echo "---- 這片 Pi 的總結"
grep -qa '\[nav_bridge\]: 連上 roboRIO' <<< "$LOG" && ok "nav_bridge 連上 roboRIO（筆電的模擬）" || ng "nav_bridge 一直沒連上 roboRIO（ssh -R 5810、模擬開了沒）"
if grep -qaE 'lifecycle_manager_navigation\]: .*Managed nodes are active|lifecycle_watchdog\]: bt_navigator：[a-z]+ → active' <<< "$LOG"; then
  ok "Nav2 開好了（有 roboRIO 的 /rio/odom 之後）"
else
  ng "Nav2 沒開好（看 launch.log 的 lifecycle_manager_navigation）"
fi
DIED=$(grep -ac 'process has died' <<< "$LOG")
[ "$DIED" -eq 0 ] && ok "沒有節點掛掉" || { ng "節點掛掉 $DIED 次："; grep -a 'process has died' <<< "$LOG" | sed 's/, cmd.*//' | head -5; }
LOST=$(grep -ac '次問不到' <<< "$LOG")
[ "$LOST" -eq 0 ] && ok "沒有「連續 4 次問不到」" || ng "「連續 4 次問不到」$LOST 次（HANDOFF「待確認」lifecycle_watchdog 那一項）"
echo "     nav_bridge 的 30 s 統計（最後兩行）："
grep -a '\[nav_bridge\]: 最近 ' <<< "$LOG" | sed -E 's/.*\[nav_bridge\]: /       /' | tail -2
echo "     階段：$(grep -aoE '\[nav_bridge\]: 階段：[A-Z]+ [A-Z]+' <<< "$LOG" | sed 's/.*階段：//' | awk '{print $2}' | uniq | tr '\n' ' ')"
echo "     fake_scan 的 AMCL 誤差（/amcl_pose 跟真值比；真值 = 起始框 ∘ /rio/odom）："
sed -n '/^---- fake_scan 總結/,$p' fake_scan.log | sed 's/^/       /' | head -8
echo "     nav_bridge 的 WARN／ERROR（最多的幾種）："
grep -aE '\[(WARN|ERROR)\]' <<< "$LOG" | grep -a nav_bridge | sed -E 's/\x1b\[[0-9;]*m//g; s/\[[0-9]+\.[0-9]+\] //' | sort | uniq -c \
  | sort -rn | head -8 | sed 's/^/       /'
if [ $FAILS -eq 0 ]; then
  echo "==== PASS（紀錄：$OUT）"
  exit 0
fi
echo "==== FAIL（$FAILS 項 NG；紀錄：$OUT）"
exit 1
