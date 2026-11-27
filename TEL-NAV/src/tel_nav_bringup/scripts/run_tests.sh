#!/bin/bash
# 一鍵跑這片 Pi 上的全部測試（第 6 部分；VS Code「Pi：全部測試」），最後印總結。沒有 roboRIO、LiDAR 也能跑。
#
#   bash run_tests.sh [測試 ...]
#
#   測試（預設全部，照這個順序；11/12 實測 194 秒）：
#     e2e        e2e_test.sh：nav_bridge ↔ 假的 roboRIO（fake_rio）＋假的 Nav2、AMCL、對手追蹤（fake_nav2）       約 1 分
#     amcl       amcl_test.sh：真的定位＋合成掃描（fake_scan），假的 roboRIO 照路線開                            約 45 秒
#     nav2       nav2_test.sh：真的 Nav2＋合成掃描，假的 roboRIO 照 Nav2 的速度指令開                            約 1.5 分
#     opponents  opponents_test.sh：真的對手追蹤＋合成掃描的劇本（會動、會停的對手、球）                         約 1 分
#     prematch   prematch_test.sh rio：賽前檢查自己的測試（假的 roboRIO 停在起始框＋合成掃描）                   約 1 分
#
# 先停 tel-nav.service（每個測試就不會各自停、開一次），全部跑完再開回來（Ctrl+C 中途停也會）。每個測試的輸出照樣印出來，
# 最後一行 PASS／FAIL：全部 PASS 才算，結束碼 0／1。每個測試的紀錄在 ~/e2e/ 底下（總結裡有資料夾）。
# 筆電傳資料給 Pi 時網路線會斷（HANDOFF「待確認」）：跑很久的話可以在 Pi 上 setsid nohup bash run_tests.sh > ~/e2e/all.log &，
# 跑完再看 ~/e2e/all.log。

SCRIPTS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SERVICE=tel-nav.service
ALL=(e2e amcl nav2 opponents prematch)
usage() { sed -n '2,/^$/s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; exit 2; }

TESTS=()
for a in "$@"; do
  case "$a" in
    e2e|amcl|nav2|opponents|prematch) TESTS+=("$a") ;;
    -h|--help) usage ;;
    *) echo "不認得：$a" >&2; usage ;;
  esac
done
[ ${#TESTS[@]} -eq 0 ] && TESTS=("${ALL[@]}")

command_of() {
  case "$1" in
    e2e) echo "bash $SCRIPTS/e2e_test.sh" ;;
    amcl) echo "bash $SCRIPTS/amcl_test.sh" ;;
    nav2) echo "bash $SCRIPTS/nav2_test.sh" ;;
    opponents) echo "bash $SCRIPTS/opponents_test.sh" ;;
    prematch) echo "bash $SCRIPTS/prematch_test.sh rio" ;;
  esac
}

WAS_ACTIVE=false CLEANED=false CHILD=
cleanup() {
  $CLEANED && return
  CLEANED=true
  trap '' INT TERM HUP
  [ -n "$CHILD" ] && kill -0 "$CHILD" 2>/dev/null && { kill -INT "$CHILD" 2>/dev/null; wait "$CHILD" 2>/dev/null; }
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
  echo "停 $SERVICE（全部跑完再開回來）"
  sudo systemctl stop "$SERVICE"
fi

RESULTS=() FAILS=0 T_ALL=$(date +%s)
for t in "${TESTS[@]}"; do
  echo
  echo "################ $t：$(command_of "$t")"
  log=$(mktemp)
  t0=$(date +%s)
  # 每個測試自己一個 process group（set -m）：Ctrl+C 只打到這支腳本，由 cleanup 轉給它（它會收尾）
  set -m
  $(command_of "$t") < /dev/null > >(tee "$log") 2>&1 &
  CHILD=$!
  set +m
  wait "$CHILD"
  rc=$?
  CHILD=
  sleep 0.2  # tee 印完
  dt=$(( $(date +%s) - t0 ))
  last=$(grep -E '^==== (PASS|FAIL)' "$log" | tail -n1)
  [ -n "$last" ] || last="（沒有印 PASS／FAIL，結束碼 $rc）"
  if [ $rc -eq 0 ]; then RESULTS+=("PASS  $t（${dt} s）  $last"); else RESULTS+=("FAIL  $t（${dt} s）  $last"); FAILS=$((FAILS + 1)); fi
  rm -f "$log"
done

echo
echo "==== 全部測試的總結（$(( $(date +%s) - T_ALL )) s）："
printf '  %s\n' "${RESULTS[@]}"
if [ $FAILS -eq 0 ]; then
  echo "==== 全部 PASS（${#TESTS[@]} 個）"
  exit 0
fi
echo "==== FAIL（${#TESTS[@]} 個裡 $FAILS 個 FAIL）"
exit 1
