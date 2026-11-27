#!/bin/bash
# 定位避障 Pi 的環境安裝（第 1 部分）。用 ros2 帳號執行；可以重複執行，裝好的會跳過。
#
# Pi 沒有對外網路：從筆電開 SSH 反向通道，借筆電的網路下載（VS Code 的「Pi：安裝環境（經筆電上網）」就是這個）：
#   ssh -t -R 1080 ros2@10.69.98.11 "TEL_PROXY=socks5h://127.0.0.1:1080 bash ros2_ws/src/tel_nav_bringup/scripts/install.sh"
# -R 1080 在 Pi 的 127.0.0.1:1080 開一個 SOCKS 代理，連線從筆電出去；SSH 一斷就沒了。
# Pi 接在有網路的路由器上時，不用設 TEL_PROXY。
#
# 會做的事：
#   1. 對時（Pi 沒有 RTC 電池；時鐘慢太多，apt 會說套件清單「還沒生效」）
#   2. 關掉自動更新，鎖住核心、u-boot、韌體（ubuntu-rockchip 已封存，比賽前不要換核心）
#   3. apt：ROS 2 Jazzy（ros-base）、colcon 等開發工具、Nav2 用得到的部分、laser_filters、foxglove_bridge、numpy、scipy
#   4. RPLIDAR C1 的 udev 規則（/dev/rplidar）
#   5. pip：pyntcore（roboRIO 的 NetworkTables）
#   6. 源碼：sllidar_ros2（RPLIDAR C1 的驅動）放到 ~/ros2_ws/src/
#   7. ~/ros2_ws、~/.bashrc（ROS 環境、ros.env）
#   8. systemd：tel-nav.service 開機自動啟動；logind 不要在 ros2 登出時刪掉共享記憶體（systemd/90-tel-logind.conf，重開機生效）
# 不會做的事：apt upgrade、改 IP 和主機名稱（見 TEL-NAV/HANDOFF.md）、colcon build（VS Code「Pi：傳程式＋編譯」）。
set -euo pipefail

ROS_DISTRO=jazzy
PYNTCORE_VERSION=2026.2.2   # roboRIO 是 WPILib 2026（NT4）；視覺 Pi 也是這一版
# sllidar_ros2 固定在這個版本（2024/06/17，含 C1）；要換版本改這裡，再跑一次 install.sh、重新編譯
SLLIDAR_COMMIT=34300099fadfc772965962dec837bf436706188f
BRINGUP="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROXY="${TEL_PROXY:-}"

if [ "$(id -un)" != ros2 ]; then
  echo "請用 ros2 帳號執行（tel-nav.service 用 ros2 跑，~/.bashrc 也是改 ros2 的）" >&2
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

step "3. apt：ROS 2 ${ROS_DISTRO}、Nav2 和相依套件"
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  # ROS 官方的套件來源（含簽章金鑰，金鑰換了會跟著更新）
  ver=$(curl "${CURL_OPTS[@]}" https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
    | sed -n 's/.*"tag_name": *"\([^"]*\)".*/\1/p' | head -n1)
  codename=$(. /etc/os-release && echo "$VERSION_CODENAME")
  curl "${CURL_OPTS[@]}" -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${codename}_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb
fi
# Nav2 只裝用得到的：navigation2、nav2-bringup 兩個總套件會拉 RViz、Gazebo（GUI、模擬器），這片用不到
PKGS=(
  ros-$ROS_DISTRO-ros-base                 # ROS 2 本體（沒有 GUI），含 rosbag2、tf2
  ros-dev-tools                            # colcon、rosdep 等
  build-essential cmake                    # 編 sllidar_ros2（C++）
  ros-$ROS_DISTRO-nav2-amcl                # 第 3 部分：AMCL
  ros-$ROS_DISTRO-nav2-map-server          #           地圖
  ros-$ROS_DISTRO-nav2-lifecycle-manager   #           開關 map_server、AMCL 和 Nav2 的節點
  ros-$ROS_DISTRO-laser-filters            #           濾掉車身、ScanShadowsFilter
  ros-$ROS_DISTRO-nav2-planner             # 第 4 部分：planner_server
  ros-$ROS_DISTRO-nav2-theta-star-planner  #           Theta*
  ros-$ROS_DISTRO-nav2-controller          #           controller_server
  ros-$ROS_DISTRO-nav2-mppi-controller     #           MPPI
  ros-$ROS_DISTRO-nav2-velocity-smoother   #           velocity_smoother
  ros-$ROS_DISTRO-nav2-bt-navigator        #           行為樹（NavigateToPose；會帶 nav2-behavior-tree）
  ros-$ROS_DISTRO-nav2-behaviors           #           behavior_server：簡化行為樹（不原地轉、不倒退）沒有用到，裝著備用
  ros-$ROS_DISTRO-nav2-costmap-2d          #           costmap、KeepoutFilter（紅線）；costmap_filter_info_server 在 map-server
  ros-$ROS_DISTRO-nav2-common              #           launch 用的 RewrittenYaml 等
  ros-$ROS_DISTRO-rosbag2-storage-mcap     # rosbag 的 mcap 格式
  ros-$ROS_DISTRO-foxglove-bridge          # 練習時在電腦上看（比賽時不要開）
  python3-numpy python3-scipy              # 第 5 部分：地圖相減、分群（KD-tree）
  python3-pytest python3-pip
  python3-socks                            # 讓 pip 走 SOCKS 代理（TEL_PROXY）
)
apt_get update
apt_get install -y "${PKGS[@]}"

step "4. RPLIDAR C1 的 udev 規則（/dev/rplidar）"
sudo install -m 644 "$BRINGUP/udev/99-tel-rplidar.rules" /etc/udev/rules.d/99-tel-rplidar.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty
if [ -e /dev/rplidar ]; then ls -l /dev/rplidar; else echo "LiDAR 沒接（接上 USB 就會出現 /dev/rplidar）"; fi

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

step "6. 源碼：sllidar_ros2 ${SLLIDAR_COMMIT:0:7}"
mkdir -p "$HOME/ros2_ws/src"
dst="$HOME/ros2_ws/src/sllidar_ros2"
if [ "$(cat "$dst/.tel-commit" 2>/dev/null || true)" = "$SLLIDAR_COMMIT" ]; then
  echo "已經是這一版"
else
  curl "${CURL_OPTS[@]}" -o /tmp/sllidar_ros2.tar.gz \
    "https://github.com/Slamtec/sllidar_ros2/archive/${SLLIDAR_COMMIT}.tar.gz"
  rm -rf "$dst" "$HOME/ros2_ws/src/sllidar_ros2-${SLLIDAR_COMMIT}"
  tar xzf /tmp/sllidar_ros2.tar.gz -C "$HOME/ros2_ws/src"
  mv "$HOME/ros2_ws/src/sllidar_ros2-${SLLIDAR_COMMIT}" "$dst"
  echo "$SLLIDAR_COMMIT" > "$dst/.tel-commit"
  echo "放到 $dst（要重新編譯）"
fi

step "7. 工作區和 ~/.bashrc"
if grep -q '>>> TEL nav >>>' "$HOME/.bashrc"; then
  echo "~/.bashrc 已經設好"
else
  cat >> "$HOME/.bashrc" <<'EOF'

# >>> TEL nav >>>（install.sh 加的）
source /opt/ros/jazzy/setup.bash
[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash
[ -f ~/ros2_ws/src/tel_nav_bringup/config/ros.env ] && { set -a; . ~/ros2_ws/src/tel_nav_bringup/config/ros.env; set +a; }
# <<< TEL nav <<<
EOF
  echo "加到 ~/.bashrc 了（新開的終端機才有）"
fi

step "8. systemd：tel-nav.service"
sudo install -m 644 "$BRINGUP/systemd/tel-nav.service" /etc/systemd/system/tel-nav.service
sudo systemctl daemon-reload
sudo systemctl enable tel-nav.service
echo "開機會自動啟動（還沒 colcon build 過的話會先跳過）"
# ros2 最後一個 ssh 登出 10 秒後 logind 會刪掉 ros2 的共享記憶體，服務的 DDS 就斷了（11/12 查到的，見這個檔的說明）
sudo mkdir -p /etc/systemd/logind.conf.d
if ! cmp -s "$BRINGUP/systemd/90-tel-logind.conf" /etc/systemd/logind.conf.d/90-tel-logind.conf; then
  sudo install -m 644 "$BRINGUP/systemd/90-tel-logind.conf" /etc/systemd/logind.conf.d/90-tel-logind.conf
  echo "logind：RemoveIPC=no（第一次裝：要重開機才生效，sudo reboot）"
fi

step "完成"
printf '%-14s %s\n' \
  "ROS 2" "$(dpkg-query -W -f='${Version}' ros-$ROS_DISTRO-ros-base)" \
  "Nav2 (AMCL)" "$(dpkg-query -W -f='${Version}' ros-$ROS_DISTRO-nav2-amcl)" \
  "laser_filters" "$(dpkg-query -W -f='${Version}' ros-$ROS_DISTRO-laser-filters)" \
  "pyntcore" "$(python3 -m pip show pyntcore 2>/dev/null | sed -n 's/^Version: //p')" \
  "sllidar_ros2" "$(cut -c1-7 "$dst/.tel-commit")" \
  "SD 卡剩" "$(df -h --output=avail / | tail -n1 | tr -d ' ')"
echo "下一步：VS Code「Pi：傳程式＋編譯」，再「Pi：重新啟動服務」"
