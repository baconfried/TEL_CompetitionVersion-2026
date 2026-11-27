#!/bin/bash
# 一鍵端到端測試（沒有 roboRIO 時測 nav_bridge）：fake_rio（假的 roboRIO，NT server）＋
# nav.launch.py nt_server:=127.0.0.1 lidar:=false localization:=false navigation:=false opponents:=false（nav_bridge；不開
# 真的 AMCL、Nav2、對手追蹤：fake_nav2 發固定的假 /tel/opponents，檢查 nav_bridge 的轉送、時間換算；真的對手追蹤用
# opponents_test.sh 測）
# ＋ fake_nav2（假的 Nav2、AMCL、對手追蹤：結果可以照腳本控制，roboRIO 那一邊的每一種狀況都測得到；真的 AMCL、Nav2 用
# amcl_test.sh、nav2_test.sh 測），
# 最後印兩邊的總結。
#
#   bash e2e_test.sh [-m 場數] [--no-restart] [--no-bridge-restart]
#
#   -m 場數               跑幾場（預設 2；一場約 16 秒，第 2 場是下半場）
#   --no-restart          不先模擬 roboRIO 重開機（預設會：目標 1 進行中把 NT server 關掉 1 秒再開，編號從 1 重來）
#   --no-bridge-restart   最後不把 nav_bridge 關掉（預設會：送 SIGINT，launch 2 秒後重開；重開的 nav_bridge 會收到
#                         NT 重送的舊值，開賽時的 /rio/initial_pose 不能拿來重設 AMCL）
#
# 每一場：一般到達、Nav2 馬上到達、同一個迴圈換目標、roboRIO 自己取消、取消後下一個迴圈就來新目標、規劃失敗，
# 中間有 AIM／SHOOT（request_nomotion_update）。fake_rio 照 roboRIO 的 DriveToShootingPointCommand 判斷每一次開車的
# 結果，也檢查 heartbeat、/pi/nav/status、/pi/nav/cmd_vel、/pi/lidar/pose、/pi/opponents；fake_nav2 檢查 /odom、TF、
# /initialpose、nomotion、送給 Nav2 的目標點和結果、/tel/phase、/tel/match_id。
#
# 先停 tel-nav.service（測完開回來；Ctrl+C 中途停止也會），開 launch、fake_nav2，等 fake_nav2 看到 nav_bridge 才開
# fake_rio，邊跑邊印 fake_rio 的輸出。fake_rio 跑完 touch stop 檔，fake_nav2 印總結。關節點：只對 ros2 launch 送一次
# SIGINT（由它轉給節點）；fake_rio、fake_nav2 直接開執行檔（不經過 ros2 run：送給 ros2 run 的訊號不會轉給裡面的節點）。
# 最後一行 PASS／FAIL，結束碼 0／1。紀錄存在 ~/e2e/日期時間_nav/（fake_rio.log、fake_nav2.log、launch.log；只留最近 20 次）。

source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -a; . "$(dirname "${BASH_SOURCE[0]}")/../config/ros.env"; set +a

usage() { sed -n '2,/^$/s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; exit 2; }

MATCHES=2 RESTART=true BRIDGE_RESTART=true
while [ $# -gt 0 ]; do
  case "$1" in
    -m) [ $# -ge 2 ] || usage; MATCHES=$2; shift 2 ;;
    --no-restart) RESTART=false; shift ;;
    --no-bridge-restart) BRIDGE_RESTART=false; shift ;;
    *) echo "不認得：$1" >&2; usage ;;
  esac
done
[[ $MATCHES =~ ^[1-9][0-9]*$ ]] || { echo "-m 要是 1 以上的整數" >&2; exit 2; }

WS="$HOME/ros2_ws"
FAKE_RIO="$WS/install/tel_nav_bridge/lib/tel_nav_bridge/fake_rio"
FAKE_NAV2="$WS/install/tel_nav_bridge/lib/tel_nav_bridge/fake_nav2"
SERVICE=tel-nav.service
# 定位避障程式、測試程式的行程（Python 的節點是 python3 ~/ros2_ws/install/<套件>/lib/<套件>/<執行檔>）；留下的
# ros2 launch 也要關（只關節點的話 launch 會把它們重開）
PROCS='/lib/tel_nav_bridge/|/lib/tel_nav_bringup/|/lib/tel_opponents/|sllidar_node|ros2 launch tel_nav_bringup|/nav2_amcl/amcl|/nav2_map_server/|/nav2_lifecycle_manager/lifecycle_manager|/laser_filters/scan_to_scan_filter_chain|/tf2_ros/static_transform_publisher|/nav2_controller/controller_server|/nav2_planner/planner_server|/nav2_velocity_smoother/velocity_smoother|/nav2_bt_navigator/bt_navigator'
for f in "$FAKE_RIO" "$FAKE_NAV2"; do
  [ -x "$f" ] || { echo "找不到 $f：先 VS Code「Pi：傳程式＋編譯」" >&2; exit 2; }
done
# nav_bridge 的行程（--bridge-restart 時關掉它；fake_nav2、fake_rio 的路徑不會符合）
BRIDGE='/lib/tel_nav_bridge/nav_bridge'
SCRIPT_ARGS=(--matches "$MATCHES")
$RESTART && SCRIPT_ARGS+=(--restart)
TITLE="nav_bridge，$MATCHES 場$($RESTART && echo '，先模擬 roboRIO 重開機')$($BRIDGE_RESTART && echo '，最後關掉 nav_bridge 讓 launch 重開')"

OUT="$HOME/e2e/$(date +%Y%m%d-%H%M%S)_nav"
mkdir -p "$OUT" || exit 2
ls -1dt "$HOME"/e2e/*/ | tail -n +21 | xargs -r rm -rf --
echo "==== 端到端測試：$TITLE"
echo "紀錄：$OUT"

alive() { local p; for p in "$@"; do kill -0 "$p" 2>/dev/null && echo "$p"; done; }
# nav_bridge 跑了多久、用了多少 CPU（ps 的 etimes：秒；times：累計的 CPU 秒數）
bridge_cpu() {
  local pid et cpu
  pid=$(pgrep -f "$BRIDGE" | head -n1)
  [ -n "$pid" ] || return 0
  read -r et cpu < <(ps -o etimes=,times= -p "$pid")
  [ "${et:-0}" -gt 0 ] && echo "nav_bridge（pid $pid）跑了 $et s，用了 $cpu s CPU（平均約 $((cpu * 100 / et))% 一個核心）"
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
# 停了服務、或關完這次開的之後，還有定位避障程式、測試程式在跑（上次沒關掉的）：直接對它們送訊號
stop_leftovers() {
  local left=($(pgrep -f "$PROCS"))
  [ ${#left[@]} -eq 0 ] && return 0
  echo "注意：$1還有這些在跑，直接關掉："
  pgrep -af "$PROCS" | cut -c1-150
  stop_pids 5 "${left[@]}"
}

WAS_ACTIVE=false STARTED=() CLEANED=false
# 關掉這次開的、留下的，服務開回來。收尾時不理 Ctrl+C（最多約 25 秒），一定要把服務開回來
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
# job control：背景的程式各自一個 process group，不會忽略 SIGINT（沒有 job control 時，背景的程式會忽略 SIGINT，
# kill -INT 關不掉）；終端機的 Ctrl+C 也只打到這支腳本，節點由 cleanup 關
set -m
ros2 launch tel_nav_bringup nav.launch.py nt_server:=127.0.0.1 lidar:=false localization:=false navigation:=false opponents:=false \
  < /dev/null > launch.log 2>&1 &
LAUNCH=$!
"$FAKE_NAV2" "${SCRIPT_ARGS[@]}" --ready-file "$OUT/ready" --stop-file "$OUT/stop" < /dev/null > fake_nav2.log 2>&1 &
NAV2=$!
set +m
STARTED=("$LAUNCH" "$NAV2")
echo "等節點開好"
for ((i = 0; i < 60; i++)); do [ -e ready ] && break; kill -0 "$NAV2" 2>/dev/null || break; sleep 0.5; done
[ -e ready ] || { echo "節點 30 秒還沒開好：看 $OUT/launch.log、fake_nav2.log"; exit 1; }
sleep 1  # nav_bridge 的 action client 找到 fake_nav2 的 action server

RIO_ARGS=("${SCRIPT_ARGS[@]}")
$BRIDGE_RESTART && RIO_ARGS+=(--bridge-restart-file "$OUT/kill_bridge")
set -m
"$FAKE_RIO" "${RIO_ARGS[@]}" < /dev/null > fake_rio.log 2>&1 &
RIO=$!
tail -n +1 -f fake_rio.log --pid="$RIO" &  # 邊跑邊印（fake_rio 結束時一起結束）
set +m
STARTED+=("$RIO")
if $BRIDGE_RESTART; then
  # fake_rio 建立 kill_bridge 時關掉 nav_bridge（只送給它；launch 的 respawn 2 秒後重開）
  ( while kill -0 "$RIO" 2>/dev/null; do
      if [ -e kill_bridge ]; then
        echo "[e2e_test.sh] $(bridge_cpu)"
        echo "[e2e_test.sh] 關掉 nav_bridge（$(pgrep -f "$BRIDGE" | tr '\n' ' ')），launch 會重開"
        pkill -INT -f "$BRIDGE"
        break
      fi
      sleep 0.1
    done ) &
fi
wait "$RIO" 2>/dev/null
RIO_RC=$?
sleep 0.5
touch stop
for ((i = 0; i < 20; i++)); do kill -0 "$NAV2" 2>/dev/null || break; sleep 0.5; done
wait "$NAV2" 2>/dev/null
NAV2_RC=$?
$BRIDGE_RESTART || bridge_cpu
echo
echo "關節點"
cleanup
echo
sed -n '/^---- 總結/,$p' fake_nav2.log
echo
echo "nav_bridge 的 WARN／ERROR（launch.log）："
grep -E '\[(WARN|ERROR)\]' launch.log | grep nav_bridge | sed -E 's/\[[0-9]+\.[0-9]+\] //' | sort | uniq -c \
  | sort -rn | head -20
if [ $RIO_RC -eq 0 ] && [ $NAV2_RC -eq 0 ]; then
  echo "==== PASS（紀錄：$OUT）"
  exit 0
fi
echo "==== FAIL（fake_rio 結束碼 $RIO_RC、fake_nav2 結束碼 $NAV2_RC；紀錄：$OUT）"
exit 1
