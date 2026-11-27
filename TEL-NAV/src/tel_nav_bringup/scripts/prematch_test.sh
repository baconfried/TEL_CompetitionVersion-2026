#!/bin/bash
# 賽前檢查（prematch_check）自己的測試：沒有 roboRIO、LiDAR 時，用假的 roboRIO、合成掃描開整套程式，跑一次賽前檢查，看它
# 印的對不對（第 6 部分）。
#
#   bash prematch_test.sh [rio|no-rio|service]
#
#   rio（預設）  停服務 → nav.launch.py nt_server:=127.0.0.1 lidar:=false ＋ fake_scan（合成 /scan，場地上一台對手、6 顆球）
#                ＋ nav2_test_rio --idle（假的 roboRIO：DISABLED 停在右邊起始框，一直送 /rio/odom、/rio/pose，像開賽前）→
#                等 Nav2 開好 → prematch_check --nt-server 127.0.0.1。預期：沒接 LiDAR（/scan 是 fake_scan 的，照樣檢查）；
#                NG 只有「tel-nav.service 沒在跑」「測試用的程式還開著」（測試本來就這樣）；lifecycle 都 active、heartbeat、
#                /rio/odom、掃描對得上地圖、costmap 的起點、AMCL 都 OK；沒有「--」
#   no-rio       一樣，但不開假的 roboRIO。預期：沒接 roboRIO、LiDAR；Nav2 停在 controller_server、掃描（fake_scan 要有
#                nav_bridge 的 /odom 才合成得出來，沒有 roboRIO 就沒有 /scan）都印「--」；NG 只有上面那兩項
#   service      不停服務，直接對服務跑賽前檢查（筆電沒接 roboRIO、LiDAR 時）。預期：沒接 roboRIO、LiDAR，沒有 NG
#
# 最後一行 PASS／FAIL（賽前檢查印的跟預期一樣），結束碼 0／1。測完把服務開回來（Ctrl+C 中途停也會）。
# 紀錄存在 ~/e2e/日期時間_prematch-模式/（prematch.txt 是賽前檢查印的、launch.log；跟其他測試一起只留最近 20 次）。

source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -a; . "$(dirname "${BASH_SOURCE[0]}")/../config/ros.env"; set +a
SCRIPTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

usage() { sed -n '2,/^$/s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; exit 2; }
MODE=${1:-rio}
case "$MODE" in rio|no-rio|service) ;; -h|--help) usage ;; *) echo "不認得：$MODE" >&2; usage ;; esac

WS="$HOME/ros2_ws"
LIB="$WS/install/tel_nav_bringup/lib/tel_nav_bringup"
FAKE_SCAN="$LIB/fake_scan"
RIO="$LIB/nav2_test_rio"
CHECK="$LIB/prematch_check"
SERVICE=tel-nav.service
PROCS='/lib/tel_nav_bridge/|/lib/tel_nav_bringup/|/lib/tel_opponents/|sllidar_node|ros2 launch tel_nav_bringup|/nav2_amcl/amcl|/nav2_map_server/|/nav2_lifecycle_manager/lifecycle_manager|/laser_filters/scan_to_scan_filter_chain|/tf2_ros/static_transform_publisher|/nav2_controller/controller_server|/nav2_planner/planner_server|/nav2_velocity_smoother/velocity_smoother|/nav2_bt_navigator/bt_navigator'
for f in "$FAKE_SCAN" "$RIO" "$CHECK"; do
  [ -x "$f" ] || { echo "找不到 $f：先 VS Code「Pi：傳程式＋編譯」" >&2; exit 2; }
done

OUT="$HOME/e2e/$(date +%Y%m%d-%H%M%S)_prematch-$MODE"
mkdir -p "$OUT" || exit 2
ls -1dt "$HOME"/e2e/*/ | tail -n +21 | xargs -r rm -rf --
echo "==== 賽前檢查的測試：$MODE"
echo "紀錄：$OUT"
cd "$OUT" || exit 2

# 賽前檢查印的（prematch.txt）跟預期比：NG 只能是 $1（egrep），沒接的要剛好是 $2，「--」要有（$3 = yes）或沒有（no），
# 其餘參數是一定要有的 OK 行（egrep）
evaluate() {
  local allowed_ng=$1 missing=$2 skips=$3; shift 3
  local fails=0 line pat
  echo
  echo "---- 跟預期比"
  while IFS= read -r line; do
    if [[ "$line" == NG* ]] && ! [[ "$line" =~ $allowed_ng ]]; then
      echo "NG   不該有的 NG：$line"; fails=$((fails + 1))
    fi
  done < prematch.txt
  local got
  got=$(sed -n 's/^==== 賽前檢查：沒接 \([^（；]*\).*/\1/p' prematch.txt)
  if [ "$got" = "$missing" ]; then echo "OK   沒接：${missing:-（沒有）}"; else
    echo "NG   沒接的應該是「${missing:-（沒有）}」，印的是「${got:-（沒有）}」"; fails=$((fails + 1)); fi
  if grep -q '^--   ' prematch.txt; then
    [ "$skips" = yes ] && echo "OK   有「--」（因為沒接所以沒檢查）：$(grep -c '^--   ' prematch.txt) 項" || {
      echo "NG   不該有「--」：$(grep '^--   ' prematch.txt | head -3)"; fails=$((fails + 1)); }
  elif [ "$skips" = yes ]; then
    echo "NG   應該有「--」（沒接 roboRIO 時 Nav2、掃描跟地圖比沒辦法檢查）"; fails=$((fails + 1))
  fi
  for pat in "$@"; do
    if grep -qE "^OK   .*($pat)" prematch.txt; then echo "OK   有 OK 的「$pat」"; else
      echo "NG   沒有 OK 的「$pat」"; fails=$((fails + 1)); fi
  done
  return $fails
}

if [ "$MODE" = service ]; then
  echo "---- 對服務跑賽前檢查（$(systemctl is-active "$SERVICE")）"
  "$CHECK" < /dev/null 2>&1 | tee prematch.txt
  evaluate '^$' 'roboRIO、LiDAR' yes 'tel-nav.service 在跑' '各一個' "log 裡沒有" '溫度'
  rc=$?
  [ $rc -eq 0 ] && { echo "==== PASS（紀錄：$OUT）"; exit 0; }
  echo "==== FAIL（$rc 項跟預期不一樣；紀錄：$OUT）"
  exit 1
fi

alive() { local p; for p in "$@"; do kill -0 "$p" 2>/dev/null && echo "$p"; done; }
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

set -m
ros2 launch tel_nav_bringup nav.launch.py nt_server:=127.0.0.1 lidar:=false < /dev/null > launch.log 2>&1 &
STARTED=("$!")
"$FAKE_SCAN" < /dev/null > fake_scan.log 2>&1 &
STARTED+=("$!")
if [ "$MODE" = rio ]; then
  "$RIO" --idle 600 < /dev/null > nav2_test_rio.log 2>&1 &
  STARTED+=("$!")
fi
set +m
if [ "$MODE" = rio ]; then
  echo "等 Nav2 開好（假的 roboRIO 送 /rio/odom、AMCL 收到掃描之後）"
  for ((i = 0; i < 120; i++)); do
    grep -qE 'lifecycle_manager_navigation\]: .*Managed nodes are active|lifecycle_watchdog\]: bt_navigator：[a-z]+ → active' \
      launch.log 2>/dev/null && break
    sleep 0.5
  done
  grep -qE 'Managed nodes are active|bt_navigator：[a-z]+ → active' launch.log || {
    echo "Nav2 60 秒還沒開好：看 $OUT/launch.log"; exit 1; }
  echo "Nav2 開好了，再等 8 秒（costmap 收到掃描、nav_bridge 第一次重新對時）"
  sleep 8
else
  echo "等 25 秒（沒有 roboRIO：定位開好、Nav2 停在 controller_server 等 TF）"
  sleep 25
fi

echo "---- prematch_check --nt-server 127.0.0.1"
"$CHECK" --nt-server 127.0.0.1 < /dev/null 2>&1 | tee prematch.txt
echo
echo "關節點"
cleanup
ALLOWED='^NG   (tel-nav\.service 沒在跑|測試用的程式還開著)'
if [ "$MODE" = rio ]; then
  evaluate "$ALLOWED" 'LiDAR' no 'lifecycle 節點都 active' 'heartbeat' '/rio/odom' '/rio/pose' 'NT 時鐘漂移' \
    '/scan [0-9.]+ Hz' '掃描對得上地圖' '/scan_obstacles 車框外' 'global costmap' 'AMCL 跟 roboRIO' \
    "log 裡沒有"
else
  evaluate "$ALLOWED" 'roboRIO、LiDAR' yes "log 裡沒有" '溫度' 'RemoveIPC 關了'
fi
rc=$?
[ $rc -eq 0 ] && { echo "==== PASS（紀錄：$OUT）"; exit 0; }
echo "==== FAIL（$rc 項跟預期不一樣；紀錄：$OUT）"
exit 1
