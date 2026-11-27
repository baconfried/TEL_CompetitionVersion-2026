#!/bin/bash
# 一鍵端到端測試（沒有 roboRIO、沒有相機時）：HANDOFF「測試方式」的三個終端機寫成一支，最後印總結。
#
#   bash e2e_test.sh led  [選項] [fake_camera 參數 …]
#       fake_rio（位姿繞圈轉）＋ vision.launch.py nt_server:=127.0.0.1 camera:=false ＋ fake_camera scene:=rings（三個燈環）
#   bash e2e_test.sh yolo [選項] [fake_camera 參數 …]
#       fake_rio --aim-pose ＋ 上面的 launch 加 yolo_config:=yolo_aim_frc_fuel.yaml ＋ fake_camera scene:=board
#       markers:=true（整片九宮格板、每個洞放一顆黃色的球：FRC 的 fuel 模型看得到）。LED 也照常判斷
#   bash e2e_test.sh rio  [選項] [fake_camera 參數 …]
#       跟 yolo 一樣，但沒有 fake_rio：roboRIO 是筆電上的模擬（TEL-RIO 的 ./gradlew simulateMatch -PrealPi），經筆電的
#       SSH 反向通道連進來（ssh -R 5810:127.0.0.1:5810 ros2@10.69.98.12，這支腳本就在那個連線裡跑）。印出「ready」後
#       筆電開模擬；模擬跑完（比賽開始後又 DISABLED 3 秒）、或筆電 touch ~/e2e/rio.done、或 -d 秒到了就收尾。
#       一鍵跑法在筆電：bash TEL-RIO/scripts/pi_link_test.sh（README「跟真的視覺 Pi 對接測試」）
#
# 選項：
#   -d 秒數              跑多久（預設 60；一場 13 秒）。rio：最多等多久（預設 300）
#   -c 格                fake_camera 亮哪一格：0 左、1 中、2 右、-1 都不亮（預設 2）
#   --aim-pose           led 也用 fake_rio --aim-pose（從起始框開到射擊點，一路看得到燈環：每一場都要判斷出來）
#   --yolo-config 檔名   yolo、rio：yolo_aim 多載入的參數檔（config/ 底下的檔名或絕對路徑；預設 yolo_aim_frc_fuel.yaml）
#   --no-markers         yolo、rio：不畫黃色的球（TEL 模型、合成資料的模型看的是洞本身）。合成資料的模型：
#                        --yolo-config /home/ros2/models/test/yolo_aim_synth.yaml --no-markers
#   --stop-at 秒         rio：開賽（第一次 DRIVE）後幾秒停掉視覺程式（ros2 launch 那一整套：模擬 Pi 中途離線；fake_camera、
#                        紀錄照樣跑）
# fake_camera 參數：名稱:=值（fake_camera.py 開頭），例如 yaw_error_deg:=2.0（相機比 config 多往左轉 2°，YOLO 量到的
#   偏角要比照位姿算的少 2°）、dark_fraction:=0.5（一半的幀燈是暗的）
#
# 先停 tel-vision.service（測完開回來；Ctrl+C 中途停止也會），開 launch、fake_camera、e2e_collect（記錄），等每個
# topic 都接上了（約 5 秒）才開 fake_rio，邊跑邊印 fake_rio 每秒收到的東西。fake_rio 時間到之後關節點：只對 ros2 launch
# 送一次 SIGINT（由它轉給每個節點）；fake_rio、fake_camera 直接開執行檔（不經過 ros2 run：送給 ros2 run 的訊號不會轉給
# 裡面的節點），再確認沒有留下的節點。最後印總結（tel_vision_bringup/checks.py 判斷），最後一行 PASS／FAIL，結束碼 0／1。
# 紀錄存在 ~/e2e/日期時間_模式/（fake_rio.log、launch.log、fake_camera.log、collect.log、report.txt、data.json；
# 只留最近 20 次）。

source /opt/ros/jazzy/setup.bash
source "$HOME/ros2_ws/install/setup.bash"
set -a; . "$(dirname "${BASH_SOURCE[0]}")/../config/ros.env"; set +a

usage() { sed -n '2,/^$/s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; exit 2; }

MODE=${1:-}
case "$MODE" in led|yolo|rio) shift ;; *) usage ;; esac
DURATION=60 CELL=2 AIM_POSE=false YOLO_CONFIG=yolo_aim_frc_fuel.yaml MARKERS=true STOP_AT=
[ "$MODE" = rio ] && DURATION=300
CAM_PARAMS=()
while [ $# -gt 0 ]; do
  case "$1" in
    -d|-c|--yolo-config|--stop-at)
      [ $# -ge 2 ] || usage
      case "$1" in -d) DURATION=$2 ;; -c) CELL=$2 ;; --stop-at) STOP_AT=$2 ;; *) YOLO_CONFIG=$2 ;; esac
      shift 2 ;;
    --aim-pose) AIM_POSE=true; shift ;;
    --no-markers) MARKERS=false; shift ;;
    *:=*) CAM_PARAMS+=("$1"); shift ;;
    *) echo "不認得：$1" >&2; usage ;;
  esac
done
[[ $DURATION =~ ^[0-9]+$ ]] && [ "$DURATION" -ge 20 ] || { echo "-d 要是 20 以上的整數（秒）" >&2; exit 2; }
[[ $CELL =~ ^(-1|0|1|2)$ ]] || { echo "-c 要是 -1、0、1、2" >&2; exit 2; }
if [ -n "$STOP_AT" ]; then
  [ "$MODE" = rio ] || { echo "--stop-at 只有 rio 模式能用" >&2; exit 2; }
  [[ $STOP_AT =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "--stop-at 要是秒數" >&2; exit 2; }
fi

WS="$HOME/ros2_ws"
CONFIG="$WS/install/tel_vision_bringup/share/tel_vision_bringup/config"
FAKE_RIO="$WS/install/tel_vision_bridge/lib/tel_vision_bridge/fake_rio"
FAKE_CAMERA="$WS/install/tel_vision/lib/tel_vision/fake_camera"
COLLECT="$WS/install/tel_vision_bringup/lib/tel_vision_bringup/e2e_collect"
SERVICE=tel-vision.service
# 視覺程式、測試程式的行程（Python 的節點是 python3 ~/ros2_ws/install/<套件>/lib/<套件>/<執行檔>）；留下的 ros2 launch
# 也要關（只關節點的話 launch 會把它們重開）
PROCS='/lib/tel_vision(_bridge|_bringup)?/|realsense2_camera_node|ros2 launch tel_vision_bringup'
for f in "$FAKE_RIO" "$FAKE_CAMERA" "$COLLECT"; do
  [ -x "$f" ] || { echo "找不到 $f：先 VS Code「Pi：傳程式＋編譯」" >&2; exit 2; }
done
# rio 模式：筆電的模擬跑完後 touch 這個檔案（scripts/pi_link_test.sh），這邊就收尾
RIO_DONE="$HOME/e2e/rio.done"

LAUNCH_ARGS=(nt_server:=127.0.0.1 camera:=false)
RIO_ARGS=(--duration "$DURATION")
COLLECT_ARGS=(--mode "$MODE" --cell "$CELL")
if [ "$MODE" = yolo ] || [ "$MODE" = rio ]; then
  cfg=$YOLO_CONFIG; [[ $cfg = /* ]] || cfg="$CONFIG/$cfg"
  [ -f "$cfg" ] || { echo "找不到 $cfg" >&2; exit 2; }
  model=$(sed -n "s/^[[:space:]]*model_path:[[:space:]]*['\"]\{0,1\}\([^'\" #]*\).*/\1/p" "$cfg" | head -n1)
  [ -n "$model" ] && [ -f "$model" ] || { echo "$cfg 的 model_path（${model:-空的}）找不到模型" >&2; exit 2; }
  LAUNCH_ARGS+=(yolo_config:="$YOLO_CONFIG")
  RIO_ARGS+=(--aim-pose)
  COLLECT_ARGS+=(--every-match)
  SCENE=board
  if [ "$MODE" = rio ]; then
    COLLECT_ARGS+=(--stop-file "$RIO_DONE" --end-after-disabled 3)
    TITLE="rio（roboRIO 是筆電上的模擬），亮 $CELL，模型 $model${STOP_AT:+，開賽 $STOP_AT 秒停掉視覺程式}"
  else
    TITLE="yolo，$DURATION 秒，亮 $CELL，模型 $model"
  fi
else
  SCENE=rings MARKERS=false
  if $AIM_POSE; then RIO_ARGS+=(--aim-pose); COLLECT_ARGS+=(--every-match); fi
  TITLE="led，$DURATION 秒，亮 $CELL，fake_rio $($AIM_POSE && echo --aim-pose || echo 繞圈轉)"
fi
YAW_ERROR=0 FPS=30
for p in "${CAM_PARAMS[@]}"; do
  case "$p" in yaw_error_deg:=*) YAW_ERROR=${p#*:=} ;; fps:=*) FPS=${p#*:=} ;; esac
done
[ ${#CAM_PARAMS[@]} -gt 0 ] && TITLE+="，fake_camera ${CAM_PARAMS[*]}"
MAX_COLLECT=$((DURATION + 90))
[ "$MODE" = rio ] && MAX_COLLECT=$DURATION
COLLECT_ARGS+=(--yaw-error "$YAW_ERROR" --fps "$FPS" --max-duration "$MAX_COLLECT" --title "$TITLE")
CAM_ARGS=(--params-file "$CONFIG/led_detector.yaml" -p scene:=$SCENE -p markers:=$MARKERS -p cell:="$CELL")
for p in "${CAM_PARAMS[@]}"; do CAM_ARGS+=(-p "$p"); done

OUT="$HOME/e2e/$(date +%Y%m%d-%H%M%S)_$MODE"
mkdir -p "$OUT" || exit 2
ls -1dt "$HOME"/e2e/*/ | tail -n +21 | xargs -r rm -rf --
rm -f "$RIO_DONE"  # 上次留下的（e2e_collect 一看到就收尾）
echo "==== 端到端測試：$TITLE"
echo "紀錄：$OUT"

alive() { local p; for p in "$@"; do kill -0 "$p" 2>/dev/null && echo "$p"; done; }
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
# 停了服務、或關完這次開的之後，還有視覺程式、測試程式在跑（上次沒關掉的）：直接對它們送訊號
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
ros2 launch tel_vision_bringup vision.launch.py "${LAUNCH_ARGS[@]}" < /dev/null > launch.log 2>&1 &
LAUNCH=$!
"$FAKE_CAMERA" --ros-args "${CAM_ARGS[@]}" < /dev/null > fake_camera.log 2>&1 &
CAM=$!
"$COLLECT" "${COLLECT_ARGS[@]}" --out "$OUT" < /dev/null > collect.log 2>&1 &
COL=$!
set +m
STARTED=("$LAUNCH" "$CAM" "$COL")
# 每個 topic 都接上了才開 fake_rio（e2e_collect 寫 ready）：不然第一場可能漏記
echo "等節點開好"
for ((i = 0; i < 60; i++)); do [ -e ready ] && break; kill -0 "$COL" 2>/dev/null || break; sleep 0.5; done
[ -e ready ] || { echo "節點 30 秒還沒開好：看 $OUT/launch.log、collect.log"; exit 1; }
if [ "$MODE" = rio ]; then
  echo "ready：等筆電上的模擬（roboRIO）連上（NT 127.0.0.1:5810，經 SSH 反向通道）"
  echo "  筆電：./gradlew simulateMatch -PrealPi -Pcell=$CELL$([ "$YAW_ERROR" != 0 ] && echo " -PyawError=$YAW_ERROR")${STOP_AT:+ -PstopAt=$STOP_AT}"
  # 邊跑邊印 vision_bridge 的連線、每場開始、指定格（e2e_collect 結束時一起結束）
  tail -n +1 -f launch.log --pid="$COL" \
    | grep --line-buffered -E '\[vision_bridge\]: (連上|跟 roboRIO 斷線|第 [0-9]+ 場開始|指定格 →)' &
  STOP_MS=
  while kill -0 "$COL" 2>/dev/null; do
    # --stop-at：從 e2e_collect 看到第一場開始（match_started 裡是那時的系統時間）算
    if [ -n "$STOP_AT" ] && [ -z "$STOP_MS" ] && [ -s match_started ]; then
      STOP_MS=$(awk -v t0="$(cat match_started)" -v s="$STOP_AT" 'BEGIN { printf "%d", (t0 + s) * 1000 }')
    fi
    if [ -n "$STOP_MS" ] && [ "$(date +%s%3N)" -ge "$STOP_MS" ] && kill -0 "$LAUNCH" 2>/dev/null; then
      echo "開賽 $STOP_AT 秒（$(date +%T.%3N)）：停掉視覺程式（vision_bridge、led_detector、yolo_aim），模擬 Pi 中途離線"
      stop_pids 15 "$LAUNCH"
      echo "視覺程式停了（$(date +%T.%3N)）"
    fi
    sleep 0.1
  done
  wait "$COL" 2>/dev/null
  COL_RC=$?
  RIO_RC=0
else
  set -m
  "$FAKE_RIO" "${RIO_ARGS[@]}" < /dev/null > fake_rio.log 2>&1 &
  RIO=$!
  tail -n +1 -f fake_rio.log --pid="$RIO" &  # 邊跑邊印（fake_rio 結束時一起結束）
  set +m
  STARTED+=("$RIO")

  wait "$RIO" 2>/dev/null
  RIO_RC=$?
  # e2e_collect 看到 fake_rio.done 就讀 log、寫總結
  touch fake_rio.done
  for ((i = 0; i < 60; i++)); do kill -0 "$COL" 2>/dev/null || break; sleep 0.5; done
  kill -0 "$COL" 2>/dev/null && kill -INT "$COL"
  wait "$COL" 2>/dev/null
  COL_RC=$?
fi
echo
echo "關節點"
cleanup
echo
cat report.txt 2>/dev/null || echo "沒有總結：看 $OUT/collect.log"
if [ $RIO_RC -eq 0 ] && [ $COL_RC -eq 0 ]; then
  echo "==== PASS（紀錄：$OUT）"
  exit 0
fi
if [ "$MODE" = rio ]; then
  echo "==== FAIL（總結 $COL_RC；紀錄：$OUT）"
else
  echo "==== FAIL（fake_rio 結束碼 $RIO_RC、總結 $COL_RC；紀錄：$OUT）"
fi
exit 1
