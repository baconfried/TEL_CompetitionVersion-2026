#!/bin/bash
# 跟真的定位避障 Pi 對接測試（一鍵，在筆電的 Git Bash 跑；11/12 加的，照 pi_link_test.sh 寫）：筆電上的 roboRIO 模擬（NT server）
# ＋定位避障 Pi 上真的程式（nav_bridge、AMCL、Nav2、對手追蹤）＋ Pi 上的 fake_scan（照 Pi 收到的 /rio/odom 合成 LiDAR 掃描）。
# 車子照 roboRIO 用 Nav2 的速度指令開（Nav2 失敗、Pi 離線時改走 roboRIO 的直線路徑），LiDAR 位姿經 LidarPoseGate 融合。
# 視覺 Pi 沒接（roboRIO 照它離線的備援：不射 TEL、只用幾何目標角）。
#
#   bash scripts/nav_link_test.sh [--side right] [--half second] [-s 秒]
#     --side right   右側起始框（預設左側）
#     --half second  下半場（Pi 的 fake_scan 放一台停著的對手和球，對手追蹤送 /pi/opponents）
#     -s 秒          開賽後幾秒停掉 Pi 的程式（模擬 Pi 中途離線：roboRIO 要改走直線）
#   bash scripts/nav_link_test.sh --all
#     一次跑完 4 種（約 10 分鐘）：左側、右側、下半場、開賽 3 秒停掉 Pi，最後每種一行結果
#   環境變數 PI：Pi 的帳號和位址（預設 ros2@10.69.98.11）
#
# 做的事：
#   1. 編譯（./gradlew testClasses extractReleaseNative）
#   2. ssh -R 5810:127.0.0.1:5810 到 Pi，跑 Pi 的 rio_link_test.sh：停 tel-nav.service、開 nav.launch.py nt_server:=127.0.0.1
#      lidar:=false＋fake_scan，等著。-R 讓 Pi 的 127.0.0.1:5810 接到這台筆電的 5810（模擬的 NT server）
#   3. Pi 印 ready 之後跑 ./gradlew simulateMatch -PrealPi -Pwhich=nav …：照真實時間跑一場（disable 等 Pi 連上、再等 20 s 讓 Nav2
#      開好 → 自動 60 s → 手動 10 s），roboRIO 那邊的判斷寫在 build/pi-link/日期時間_nav…/run-11/phase0.md
#   4. 模擬跑完 touch Pi 的 ~/e2e/rio.done：Pi 那邊關節點、印總結、開回服務；Pi 的紀錄複製到同一個資料夾的 pi/
#   最後一行 PASS／FAIL：roboRIO 和 Pi 兩邊都 PASS 才算。Ctrl+C 中途停也會讓 Pi 收尾、開回服務。

PI=${PI:-ros2@10.69.98.11}
PI_SCRIPT='~/ros2_ws/src/tel_nav_bringup/scripts/rio_link_test.sh'

usage() { sed -n '2,/^$/s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; exit 2; }

if [ "${1:-}" = --all ]; then
  CASES=("" "--side right" "--half second" "-s 3")
  RESULTS=() FAILS=0
  trap 'echo; echo "中途停止"; exit 130' INT TERM
  for c in "${CASES[@]}"; do
    echo
    echo "################ ${c:-左側（預設）}"
    out=$(mktemp)
    bash "${BASH_SOURCE[0]}" $c 2>&1 | tee "$out"
    rc=${PIPESTATUS[0]}
    RESULTS+=("$([ "$rc" -eq 0 ] && echo PASS || echo FAIL)  ${c:-左側}  $(tail -n 1 "$out" | sed -n 's/.*[（；]\([^（；）]*\)）$/\1/p')")
    [ "$rc" -eq 0 ] || FAILS=$((FAILS + 1))
    rm -f "$out"
  done
  echo
  echo "==== 全部跑完："
  printf '  %s\n' "${RESULTS[@]}"
  [ $FAILS -eq 0 ] && { echo "==== 對接測試全部 PASS"; exit 0; }
  echo "==== 對接測試 $FAILS 種 FAIL"
  exit 1
fi

SIDE= HALF= STOP=
while [ $# -gt 0 ]; do
  case "$1" in
    --side|--half|-s)
      [ $# -ge 2 ] || usage
      case "$1" in --side) SIDE=$2 ;; --half) HALF=$2 ;; *) STOP=$2 ;; esac
      shift 2 ;;
    -h|--help) usage ;;
    *) echo "不認得：$1" >&2; usage ;;
  esac
done
[ -z "$SIDE" ] || [[ $SIDE =~ ^(left|right)$ ]] || { echo "--side 要是 left 或 right" >&2; exit 2; }
[ -z "$HALF" ] || [[ $HALF =~ ^(first|second)$ ]] || { echo "--half 要是 first 或 second" >&2; exit 2; }
[ -z "$STOP" ] || [[ $STOP =~ ^[0-9]+(\.[0-9]+)?$ ]] || { echo "-s 要是秒數" >&2; exit 2; }

cd "$(dirname "${BASH_SOURCE[0]}")/.." || exit 2
if [ -z "$JAVA_HOME" ] && [ -d /c/Users/Public/wpilib/2026/jdk ]; then
  export JAVA_HOME=/c/Users/Public/wpilib/2026/jdk  # WPILib 的 JDK 17（系統的 java 可能是 8）
fi

PI_ARGS=(--side "${SIDE:-left}")
SIM_ARGS=(-PrealPi -Pwhich=nav)
[ -n "$SIDE" ] && SIM_ARGS+=(-Pside="$SIDE")
[ -n "$HALF" ] && { PI_ARGS+=(--half "$HALF"); SIM_ARGS+=(-Phalf="$HALF"); }
[ -n "$STOP" ] && { PI_ARGS+=(--stop-at "$STOP"); SIM_ARGS+=(-PstopAt="$STOP"); }

echo "==== 對接測試（定位避障 Pi）：${SIDE:-left} 側${HALF:+、$HALF 半場}${STOP:+，開賽 $STOP 秒停掉 Pi}"
ssh -o BatchMode=yes -o ConnectTimeout=5 "$PI" true 2>/dev/null || {
  echo "連不到 $PI：USB 網卡插著嗎？筆電要有 10.69.98.x/24 的位址（這台是「乙太網路 6」的 10.69.98.5）" >&2
  exit 2
}
if netstat -an 2>/dev/null | grep -Eq '[:.]5810 +[^ ]+ +LISTENING'; then
  echo "這台筆電的 5810 埠已經有人在用（另一個機器人模擬還開著？）：先關掉" >&2
  exit 2
fi

echo "---- 編譯"
./gradlew -q testClasses extractReleaseNative || exit 1

TMP=$(mktemp -d)
PI_LOG="$TMP/pi.log" SIM_LOG="$TMP/sim.log"
SSH_PID= CLEANED=false
cleanup() {
  $CLEANED && return
  CLEANED=true
  if [ -n "$SSH_PID" ] && kill -0 "$SSH_PID" 2>/dev/null; then
    # 叫 Pi 收尾（關節點、印總結、開回服務）；最多等 60 秒，還沒結束就斷線（-t -t：斷線時 Pi 那邊收到 SIGHUP 也會收尾）
    ssh -o BatchMode=yes -o ConnectTimeout=5 "$PI" "mkdir -p ~/e2e && touch ~/e2e/rio.done" 2>/dev/null
    for ((i = 0; i < 120; i++)); do kill -0 "$SSH_PID" 2>/dev/null || break; sleep 0.5; done
    kill "$SSH_PID" 2>/dev/null
  fi
}
trap cleanup EXIT
trap 'echo; echo "中途停止"; exit 130' INT TERM

echo "---- Pi：停服務、開節點（ssh -R 5810:127.0.0.1:5810 $PI）"
ssh -t -t -o BatchMode=yes -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 \
  -R 5810:127.0.0.1:5810 "$PI" "bash $PI_SCRIPT ${PI_ARGS[*]}" < /dev/null > "$PI_LOG" 2>&1 &
SSH_PID=$!
for ((i = 0; i < 120; i++)); do
  grep -q '^ready' "$PI_LOG" 2>/dev/null && break
  kill -0 "$SSH_PID" 2>/dev/null || break
  sleep 0.5
done
if ! grep -q '^ready' "$PI_LOG"; then
  tr -d '\r' < "$PI_LOG"
  echo "==== FAIL：Pi 那邊 60 秒還沒 ready（上面是 Pi 的輸出）"
  exit 1
fi
tr -d '\r' < "$PI_LOG" | sed -n '/^==== 對接測試/,/^ready/p'

echo "---- 筆電：roboRIO 模擬（照真實時間跑：等 Pi 連上、再等 20 s → 自動 60 s → 手動 10 s）"
./gradlew simulateMatch "${SIM_ARGS[@]}" 2>&1 | tee "$SIM_LOG" | grep --line-buffered -E '^(scenario|summary|pi-link)'
SIM_RC=${PIPESTATUS[0]}

echo "---- Pi：收尾"
cleanup
RUN=$(sed -n 's/^summary: //p' "$SIM_LOG" | tr -d '\r' | head -n1)
[ -n "$RUN" ] && RUN=$(dirname "$(cygpath -u "$RUN" 2>/dev/null || echo "$RUN")")
PI_OUT=$(tr -d '\r' < "$PI_LOG" | sed -n 's/^紀錄：//p' | head -n1)
if [ -n "$RUN" ]; then
  tr -d '\r' < "$PI_LOG" > "$RUN/pi.log"
  cp "$SIM_LOG" "$RUN/gradle.log"
  [ -n "$PI_OUT" ] && scp -q -r "$PI:$PI_OUT" "$RUN/pi" 2>/dev/null
fi

echo
echo "======== roboRIO（筆電的模擬）：$RUN/run-11/phase0.md"
if [ -f "$RUN/run-11/phase0.md" ]; then
  sed -n '/^## 定位避障 Pi 對接/,/^## 事件/p' "$RUN/run-11/phase0.md" | sed '$d'
else
  tail -n 30 "$SIM_LOG"
fi
echo "======== Pi：$PI_OUT（複製到 $RUN/pi/）"
tr -d '\r' < "$PI_LOG" | sed -n '/^---- 這片 Pi 的總結/,$p'

PI_OK=false
tr -d '\r' < "$PI_LOG" | grep -q '^==== PASS' && PI_OK=true
if [ "$SIM_RC" -eq 0 ] && $PI_OK; then
  echo "==== 對接測試 PASS（$RUN）"
  exit 0
fi
echo "==== 對接測試 FAIL（roboRIO 結束碼 $SIM_RC、Pi $($PI_OK && echo PASS || echo FAIL)；$RUN）"
exit 1
