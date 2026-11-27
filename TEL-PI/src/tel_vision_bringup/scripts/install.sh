#!/bin/bash
# 視覺 Pi 的環境安裝（第 1 部分）。用 ros2 帳號執行；可以重複執行，裝好的會跳過。
#
# Pi 沒有對外網路：從筆電開 SSH 反向通道，借筆電的網路下載（VS Code 的「Pi：安裝環境（經筆電上網）」就是這個）：
#   ssh -t -R 1080 ros2@10.69.98.12 "TEL_PROXY=socks5h://127.0.0.1:1080 bash ros2_ws/src/tel_vision_bringup/scripts/install.sh"
# -R 1080 在 Pi 的 127.0.0.1:1080 開一個 SOCKS 代理，連線從筆電出去；SSH 一斷就沒了。
# Pi 接在有網路的路由器上時，不用設 TEL_PROXY。
#
# 會做的事：
#   1. 對時（Pi 沒有 RTC 電池；時鐘慢太多，apt 會說套件清單「還沒生效」）
#   2. 關掉自動更新，鎖住核心、u-boot、韌體（NPU 驅動在現在的核心裡，比賽前不要換）
#   3. apt：ROS 2 Jazzy（ros-base）、colcon 等開發工具、realsense2-camera、cv_bridge、影像壓縮、foxglove_bridge、OpenCV
#   4. RealSense 的 udev 規則（一般帳號才開得了相機）
#   5. pip：pyntcore（roboRIO 的 NetworkTables）
#   6. ~/ros2_ws、~/.bashrc（ROS 環境、ros.env）
#   7. systemd：tel-vision.service 開機自動啟動；logind 不要在 ros2 登出時刪掉共享記憶體（systemd/90-tel-logind.conf，重開機生效）
#   8. NPU：librknnrt、rknn-toolkit-lite2（yolo_aim，第 4 部分）
# 不會做的事：apt upgrade、改 IP 和主機名稱（見 TEL-PI/HANDOFF.md）、傳 YOLO 模型（VS Code「Pi：傳模型」）。
set -euo pipefail

ROS_DISTRO=jazzy
PYNTCORE_VERSION=2026.2.2   # roboRIO 是 WPILib 2026（NT4）；FRC 時這片裝過同一版
# NPU 的執行環境。模型要用同一版的 rknn-toolkit2 轉（training/convert_rknn.py）；FRC 的三個模型也是 2.3.2 轉的。
# NPU 驅動在核心裡（v0.9.7），不用另外裝。換版本時兩個 SHA-256 一起改（models/README.md 記了來源）
RKNN_VERSION=2.3.2
LIBRKNNRT_SHA256=d31fc19c85b85f6091b2bd0f6af9d962d5264a4e410bfb536402ec92bac738e8
BRINGUP="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROXY="${TEL_PROXY:-}"

if [ "$(id -un)" != ros2 ]; then
  echo "請用 ros2 帳號執行（tel-vision.service 用 ros2 跑，~/.bashrc 也是改 ros2 的）" >&2
  exit 1
fi

APT_OPTS=(-o Dpkg::Options::=--force-confdef -o Dpkg::Options::=--force-confold)
CURL_OPTS=(-fsSL --retry 3 --connect-timeout 15)
PIP_OPTS=()
if [ -n "$PROXY" ]; then
  APT_OPTS+=(-o "Acquire::http::Proxy=$PROXY" -o "Acquire::https::Proxy=$PROXY")
  CURL_OPTS+=(--proxy "$PROXY")
  PIP_OPTS+=(--proxy "$PROXY")
fi

step() { printf '\n=== %s\n' "$*"; }
apt_get() { sudo env DEBIAN_FRONTEND=noninteractive apt-get "${APT_OPTS[@]}" "$@"; }

step "1. 檢查網路、對時"
# 用 HTTP（不是 HTTPS）回應的 Date 標頭：時鐘不準時 HTTPS 的憑證檢查會失敗
hdr=$(curl "${CURL_OPTS[@]}" -I http://ports.ubuntu.com/ubuntu-ports/ | tr -d '\r' | sed -n 's/^[Dd]ate: //p' | head -n1) || hdr=""
if [ -z "$hdr" ]; then
  echo "連不上網路。Pi 沒有對外網路時，要照這個檔案開頭的指令從筆電開通道（ssh -R 1080、TEL_PROXY）。" >&2
  exit 1
fi
diff=$(( $(date -d "$hdr" +%s) - $(date +%s) ))
if [ "${diff#-}" -gt 60 ]; then
  echo "時鐘差 ${diff} 秒，改成 ${hdr}"
  sudo date -s "$hdr" >/dev/null
fi
date

step "2. 關掉自動更新，鎖住核心、u-boot、韌體"
sudo systemctl disable --now unattended-upgrades.service apt-daily.timer apt-daily-upgrade.timer >/dev/null 2>&1 || true
printf '%s\n' 'APT::Periodic::Update-Package-Lists "0";' 'APT::Periodic::Unattended-Upgrade "0";' \
  | sudo tee /etc/apt/apt.conf.d/20auto-upgrades >/dev/null
hold=$( { dpkg-query -W -f='${db:Status-Abbrev} ${Package}\n' 'linux-*rockchip*' 'u-boot-orangepi*' \
  rockchip-firmware mali-g610-firmware linux-firmware 2>/dev/null || true; } | awk '$1 == "ii" {print $2}')
if [ -n "$hold" ]; then
  # shellcheck disable=SC2086
  sudo apt-mark hold $hold >/dev/null
fi
echo "鎖住的套件：$(apt-mark showhold | tr '\n' ' ')"

step "3. apt：ROS 2 ${ROS_DISTRO} 和相依套件"
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  # ROS 官方的套件來源（含簽章金鑰，金鑰換了會跟著更新）
  ver=$(curl "${CURL_OPTS[@]}" https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
    | sed -n 's/.*"tag_name": *"\([^"]*\)".*/\1/p' | head -n1)
  codename=$(. /etc/os-release && echo "$VERSION_CODENAME")
  curl "${CURL_OPTS[@]}" -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${codename}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
fi
PKGS=(
  ros-$ROS_DISTRO-ros-base                 # ROS 2 本體（沒有 GUI），含 rosbag2
  ros-dev-tools                            # colcon、rosdep 等
  ros-$ROS_DISTRO-realsense2-camera        # D455（第 3 部分）
  ros-$ROS_DISTRO-cv-bridge                # ROS 影像 ↔ OpenCV
  ros-$ROS_DISTRO-image-transport-plugins  # 壓縮影像（錄 rosbag 用）
  ros-$ROS_DISTRO-rosbag2-storage-mcap     # rosbag 的 mcap 格式
  ros-$ROS_DISTRO-foxglove-bridge          # 練習時在電腦上看影像（比賽時不要開）
  python3-opencv python3-numpy python3-pytest python3-pip
  python3-socks                            # 讓 pip 走 SOCKS 代理（TEL_PROXY）
  python3-psutil python3-ruamel.yaml       # rknn-toolkit-lite2 的相依套件（步驟 8 用 --no-deps 裝）
)
apt_get update
apt_get install -y "${PKGS[@]}"

step "4. RealSense 的 udev 規則"
if compgen -G '/etc/udev/rules.d/*realsense*' >/dev/null || compgen -G '/usr/lib/udev/rules.d/*realsense*' >/dev/null; then
  echo "已經有了"
else
  rs_ver=$(dpkg-query -W -f='${Version}' ros-$ROS_DISTRO-librealsense2 | cut -d- -f1)
  curl "${CURL_OPTS[@]}" -o /tmp/99-realsense-libusb.rules \
    "https://raw.githubusercontent.com/IntelRealSense/librealsense/v${rs_ver}/config/99-realsense-libusb.rules"
  sudo install -m 644 /tmp/99-realsense-libusb.rules /etc/udev/rules.d/99-realsense-libusb.rules
  sudo udevadm control --reload-rules
  sudo udevadm trigger
  echo "裝了 librealsense v${rs_ver} 的規則"
fi

step "5. pip：pyntcore ${PYNTCORE_VERSION}"
cur=$(python3 -m pip show pyntcore 2>/dev/null | sed -n 's/^Version: //p' || true)
if [ "$cur" = "$PYNTCORE_VERSION" ]; then
  echo "已經是 ${cur}"
else
  # 裝到系統的 /usr/local（systemd 跑的節點也看得到）；Ubuntu 24.04 的 pip 要加 --break-system-packages
  sudo -H python3 -m pip install --break-system-packages --root-user-action=ignore "${PIP_OPTS[@]}" \
    "pyntcore==${PYNTCORE_VERSION}"
fi
python3 -c 'import ntcore' && echo "import ntcore OK"

step "6. 工作區和 ~/.bashrc"
mkdir -p "$HOME/ros2_ws/src"
if grep -q '>>> TEL vision >>>' "$HOME/.bashrc"; then
  echo "~/.bashrc 已經設好"
else
  cat >> "$HOME/.bashrc" <<'EOF'

# >>> TEL vision >>>（install.sh 加的）
source /opt/ros/jazzy/setup.bash
[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash
[ -f ~/ros2_ws/src/tel_vision_bringup/config/ros.env ] && { set -a; . ~/ros2_ws/src/tel_vision_bringup/config/ros.env; set +a; }
# <<< TEL vision <<<
EOF
  echo "加到 ~/.bashrc 了（新開的終端機才有）"
fi

step "7. systemd：tel-vision.service"
sudo install -m 644 "$BRINGUP/systemd/tel-vision.service" /etc/systemd/system/tel-vision.service
sudo systemctl daemon-reload
sudo systemctl enable tel-vision.service
echo "開機會自動啟動（還沒 colcon build 過的話會先跳過）"
# ros2 最後一個 ssh 登出 10 秒後 logind 會刪掉 ros2 的共享記憶體，服務的 DDS 就斷了（11/12 查到的，見 systemd/90-tel-logind.conf 的說明）
sudo mkdir -p /etc/systemd/logind.conf.d
if ! cmp -s "$BRINGUP/systemd/90-tel-logind.conf" /etc/systemd/logind.conf.d/90-tel-logind.conf; then
  sudo install -m 644 "$BRINGUP/systemd/90-tel-logind.conf" /etc/systemd/logind.conf.d/90-tel-logind.conf
  echo "logind：RemoveIPC=no（第一次裝：要重開機才生效，sudo reboot）"
fi

step "8. NPU：librknnrt、rknn-toolkit-lite2 ${RKNN_VERSION}"
rknnrt_version() { grep -a -o -m1 'librknnrt version: [0-9.]*' /usr/lib/librknnrt.so 2>/dev/null | head -n1 | sed 's/.*: //' || true; }
cur=$(rknnrt_version)
if [ "$cur" = "$RKNN_VERSION" ]; then
  echo "librknnrt 已經是 ${cur}"
else
  # airockchip/rknn-toolkit2 的 rknpu2/runtime（Rockchip 官方的執行環境）
  curl "${CURL_OPTS[@]}" -o /tmp/librknnrt.so \
    "https://raw.githubusercontent.com/airockchip/rknn-toolkit2/v${RKNN_VERSION}/rknpu2/runtime/Linux/librknn_api/aarch64/librknnrt.so"
  echo "${LIBRKNNRT_SHA256}  /tmp/librknnrt.so" | sha256sum -c --quiet -
  sudo install -m 644 /tmp/librknnrt.so /usr/lib/librknnrt.so
  sudo ldconfig
  echo "裝了 librknnrt $(rknnrt_version)"
fi
cur=$(python3 -m pip show rknn-toolkit-lite2 2>/dev/null | sed -n 's/^Version: //p' || true)
if [ "$cur" = "$RKNN_VERSION" ]; then
  echo "rknn-toolkit-lite2 已經是 ${cur}"
else
  # --no-deps：相依的 numpy、psutil、ruamel.yaml 用 apt 的（步驟 3），不要讓 pip 換掉 ROS 用的 numpy
  sudo -H python3 -m pip install --break-system-packages --root-user-action=ignore --no-deps "${PIP_OPTS[@]}" \
    "rknn-toolkit-lite2==${RKNN_VERSION}"
fi
python3 -c 'from rknnlite.api import RKNNLite' && echo "import rknnlite OK"

step "完成"
printf '%-14s %s\n' \
  "ROS 2" "$(dpkg-query -W -f='${Version}' ros-$ROS_DISTRO-ros-base)" \
  "librealsense2" "$(dpkg-query -W -f='${Version}' ros-$ROS_DISTRO-librealsense2)" \
  "pyntcore" "$(python3 -m pip show pyntcore 2>/dev/null | sed -n 's/^Version: //p')" \
  "librknnrt" "$(rknnrt_version)" \
  "rknn-lite2" "$(python3 -m pip show rknn-toolkit-lite2 2>/dev/null | sed -n 's/^Version: //p')" \
  "SD 卡剩" "$(df -h --output=avail / | tail -n1 | tr -d ' ')"
echo "下一步：VS Code「Pi：傳程式＋編譯」，再「Pi：重新啟動服務」"
