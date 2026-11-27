# TEL-NAV 交接檔（定位避障 Pi）

給隊員看的用法（怎麼開、看狀態、測試、賽前檢查、出問題怎麼辦）在 `README.md`（第 6 部分 11/12 寫的）；這份是給接手寫程式的人。

新對話開始時先讀這份，再讀 `../TEL-RIO/ORANGE_PI_NT.md`（NT 介面，已改成兩片 Pi 的版本，roboRIO 端已照它寫好）。需要細節時查計畫書 `../TEL-PI/plan.md` 的對應章節（「整體程式架構」「定位」「自動路徑（Nav2）」「對手偵測與避障」）。每做完一部分，更新最下面的「進度」和「待確認」。

## 這片 Pi 做什麼

2026/10/29 起 Orange Pi 改成兩片，這片是**定位避障 Pi**：

- LiDAR 定位：RPLIDAR C1 → laser_filters → map_server＋AMCL
- Nav2 路徑規劃與避障：Theta\*＋MPPI＋velocity_smoother，costmap 用 LiDAR 掃描
- 對手偵測與追蹤（只有下半場）
- 自己的 `nav_bridge`（pyntcore ↔ ROS 2），直接跟 roboRIO 溝通

相機（LED 指定格、YOLO）在另一片**視覺 Pi**，程式在 `../TEL-PI/`，這裡不碰。

分開的原因：高速時 AMCL＋Nav2 很吃 CPU，相機的影像處理和 YOLO 前後處理會搶 CPU 和記憶體頻寬，讓 LiDAR 迴圈的週期不穩。分開後一片當機或過熱降頻，另一片照常運作。

## 環境

| 項目 | 內容 |
|---|---|
| 板子 | Orange Pi 5（RK3588），8 GB RAM；32 GB microSD（`mmcblk1`）——11/01 確認 |
| 系統 | Ubuntu 24.04 aarch64（ubuntu-rockchip），建議跟視覺 Pi 燒同一版映像；這片不用 NPU。10/30 盤點：視覺 Pi 是 PhotonVision 的映像，底層是 ubuntu-rockchip v2.4.0 的 `ubuntu-24.04-preinstalled-server-arm64-orangepi-5.img.xz`；第二片也是 Orange Pi 5 的話燒這個原版就好（不需要 PhotonVision） |
| ROS 2 | Jazzy（11/01 裝好，見「這片 Pi 的現況」） |
| 使用者／工作區 | `ros2`，`~/ros2_ws` |
| 主機名稱 | `tel-nav` |
| Python | 3.12。pip 要加 `--break-system-packages`，或用 `--system-site-packages` 建 venv（rclpy 才看得到） |
| 感測器 | RPLIDAR C1（USB），底盤下方中央，安裝位置 ★ 待量 |
| 網路 | 有線、固定 IP `10.69.98.11/24`（11/01 設好，沒有閘道）；roboRIO 是 NT server `10.69.98.2`；視覺 Pi `10.69.98.12` |
| NT client 名稱 | `tel-nav`（視覺 Pi 是 `tel-vision`，名稱不同，儀表板的連線清單才分得出來） |
| ROS 環境變數 | `ROS_DOMAIN_ID=98`、`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`（ROS 只在本機，見「兩片 Pi 之間」） |
| 開機啟動 | systemd `tel-nav.service` |

- 建議原本已經裝好系統的那片（核心、NPU 驅動在上面）給視覺 Pi，另一片當這片。ubuntu-rockchip 專案已封存，不會再有核心更新；裝好之後比賽前不要重灌、不要換核心。
- 程式在電腦的 `C:\competition programs\TEL 2026\TEL-NAV\` 寫，`src/` 整個傳到 Pi 的 `~/ros2_ws/src/`。

### 這片 Pi 的現況（2026/11/01 改好、裝好第 1 部分，重開機測過；11/12 第 6 部分更新）

這片原本是隊上 FRC 的第二片 PhotonVision 協同處理器（主機名稱 `photonvision`，`10.69.98.18/8`、閘道 `.4`），跟視覺 Pi 10/30 改之前一樣，所以**沒有重燒**，11/01 照視覺 Pi 的做法改好了。FRC 的東西先備份在 `../_backup/pi-frc-nav-2026-11-01/`（要拿回 FRC 用，看裡面的 README）。

| 項目 | 現況 |
|---|---|
| 系統 | PhotonVision 的 opi5 映像 v2026.1.3（底層 ubuntu-rockchip v2.4.0，Ubuntu 24.04.1），核心 `6.1.0-1025-rockchip`，沒有重灌、沒有換核心。SD 卡用了 5.2 GB，剩 23 GB |
| 網路 | 網卡 `end1`：`10.69.98.11/24`，沒有閘道，IPv6 關閉。NetworkManager 只剩 `tel-end1`（存在 `/etc/netplan/90-NM-8f7a9729-….yaml`；`50-cloud-init.yaml` 只剩 `renderer: NetworkManager`）。原本 PhotonVision 的 `static-end1`、`dhcp-end1`、cloud-init 的 `netplan-zz-all-en`／`-eth` 刪了，備份在 Pi 的 `/var/backups/tel-net-2026-11-01/`。MAC `8a:ca:40:8b:68:eb` |
| 主機名稱 | `tel-nav`（`/etc/hosts` 有 `127.0.1.1 tel-nav`）；`/etc/cloud/cloud.cfg.d/99-tel.cfg` 叫 cloud-init 不要管網路和主機名稱（cloud-init 本來就停用） |
| 帳號 | `ros2`（11/01 新增，跑 ROS 程式）：筆電的金鑰、sudo 不用密碼、群組 `sudo` `dialout`（LiDAR）`plugdev` `systemd-journal`，密碼鎖住。原本的 `photon`（sudo 不用密碼，也有筆電的金鑰）、`pi`（FRC 程式）、`ubuntu` 都還在 |
| logind | 11/12（第 6 部分）：`/etc/systemd/logind.conf.d/90-tel-logind.conf`（`RemoveIPC=no`，install.sh 從 `systemd/90-tel-logind.conf` 裝），重開機套用了（`busctl get-property org.freedesktop.login1 /org/freedesktop/login1 org.freedesktop.login1.Manager RemoveIPC` 是 `b false`）。原因見「待確認」lifecycle_watchdog「→ None」那一項 |
| 服務 | `photonvision`、`frc_vision` 停用（檔案沒刪；PhotonVision 打開的話會把網路改回 `.18/8`）。自動更新關了（`unattended-upgrades`、`apt-daily`、`apt-daily-upgrade`），核心、u-boot、韌體 12 個套件 `apt-mark hold`。ubuntu-rockchip 的 PPA 還在：不要跑 `apt upgrade`，只用 `apt install` 裝指定的套件 |
| ROS 2 | Jazzy ros-base 0.11.0、ros-dev-tools、build-essential；Nav2 只裝用得到的（1.3.13：amcl、map_server、lifecycle_manager、planner、theta_star_planner、controller、mppi_controller、velocity_smoother、bt_navigator、behaviors、costmap_2d、common）；laser_filters 2.0.10、rosbag2 的 mcap、foxglove_bridge。工作區 `~/ros2_ws`（Release 編好，約 30 秒） |
| Python | 3.12.3；pyntcore 2026.2.2（pip，裝在 `/usr/local`）；numpy 1.26.4、scipy 1.11.4（apt） |
| LiDAR | sllidar_ros2 固定在 commit `3430009`（2024/06/17，含 C1），install.sh 下載到 `~/ros2_ws/src/sllidar_ros2/`（`.tel-commit` 記版本）。udev 規則 `/etc/udev/rules.d/99-tel-rplidar.rules`：CP210x（`10c4:ea60`）→ `/dev/rplidar`、`dialout`。LiDAR 還沒接上測過 |
| 開機啟動 | `tel-nav.service`（enable 了，重開機測過）：nav_bridge（11/01 第 2 部分加的）、sllidar_node，和第 3 部分（11/10）加的 base_link → laser 靜態 TF（`laser_tf`）、scan_stamp、scan_filter（laser_filters）、map_server、amcl、lifecycle_manager_localization、lifecycle_watchdog。沒接 LiDAR 時 sllidar 每 5 秒印一次 `Error, unexpected error, code: 80008004`、結束、自己重開（launch 的 respawn），服務本身一直是 active。沒有 roboRIO 時 nav_bridge 每 10 秒 WARN「還沒連上 roboRIO（10.69.98.2）」，開機 10 秒提醒一次「還沒看到 Nav2 的 navigate_to_pose」，每 30 秒 INFO 一行統計（odom、AMCL 位姿、速度指令、對手每秒幾筆、nomotion 次數、狀態）。開機時 scan_filter 印 5 次 WARN「Publisher already registered for node name: 'scan_filter'」（laser_filters 的 5 個 box filter 用同一個名字開 rosout，不影響），lifecycle_manager 印「Managed nodes are active」就是地圖、AMCL 開好了，接著 lifecycle_watchdog 印「map_server：None → active」「amcl：None → active」，nav_bridge 印「AMCL 開好了（nav_bridge 開起來之後第 1 次）；開賽時用 /rio/initial_pose」。都是正常的。第 4 部分（11/10）加了 Nav2：filter_mask_server、costmap_filter_info_server（紅線遮罩）、controller_server（MPPI）、planner_server（Theta\*）、velocity_smoother、bt_navigator、lifecycle_manager_navigation（lifecycle_watchdog 也看著它們）。**沒有 roboRIO 時 Nav2 開不完**：lifecycle_manager_navigation 印到「Activating controller_server」就停住（lifecycle_watchdog 印「controller_server：None → activating」，11/11 起；costmap 在等 TF odom → base_link，要 nav_bridge 收到 `/rio/odom` 才有；planner 再等 AMCL 的 map → odom），這是設計好的（等到為止，不會逾時失敗）；這時 nav_bridge 印「看到 Nav2 的 navigate_to_pose」，但目標會被拒絕 → 回報失敗 → roboRIO 走直線。costmap 的 log 只印 WARN 以上（等 TF 時每 0.5 s 一行 INFO 太吵）。停服務時卡在 activating 的 controller_server 會印「process has died … exit code -6」，不影響。第 5 部分（11/11）加了 opponent_tracker：開機印一行「/scan_filtered → /tel/opponents：追蹤對手（SECOND）…」（參數），只在 `/tel/half` = SECOND 時處理掃描（沒有 roboRIO 時一直閒著），下半場每 30 s INFO 一行統計（幾 Hz、處理幾 ms、每圈幾群、送出幾台、TF 等過／丟掉幾圈、刪掉幾台），換半場、新的一場各印一行。第 6 部分（11/12）：服務的 launch 選項改在 `config/nav_options.env`（`start_nav.sh` 讀，現在 `AVOID_BALLS=true`，launch 的指令會是 `nav.launch.py avoid_balls:=true`）；賽前檢查「Pi：賽前檢查」 |
| 其他 | 沒有對外網路（裝套件見「怎麼上網」）；沒有 RTC 電池，install.sh 用 HTTP 的 Date 標頭對時（11/01 慢了約 194 天；11/12 開機時是 11/02，systemd-timesyncd 從上次關機記的時間開始）。SD 卡剩 21 GB（11/12）。上一版的程式在 `~/tel-nav-src-prev/`（「Pi：傳程式」換下來的） |

- 從電腦連：筆電接 Pi 的網卡要有 `10.69.98.x/24` 的位址（這台筆電是「乙太網路 6」的 `10.69.98.5`；`.11` 不能加在筆電上，會跟這片衝突），再 `ssh ros2@10.69.98.11`。
- 改的順序（下次重做時照這個）：備份 → 建 `ros2` → 停用服務、關自動更新、鎖核心 → 主機名稱 → 改 IP。改 IP 時新的設定先同時放新舊兩個位址，3 分鐘後自動換回舊設定當保險，從新位址連得上再取消保險、刪掉舊設定、拿掉舊位址。

### 燒映像（第一次，或 SD 卡壞了重燒）

不用接螢幕：ubuntu-rockchip 的 server 映像有一個 4 MB 的 FAT32 分割區 `CIDATA`，放 cloud-init 第一次開機讀的設定。把 `cloud-init/` 的兩個檔放進去，開機就是固定 IP、主機名稱 `tel-nav`、有 `ros2` 帳號。2026/11/01 寫好，**還沒實際開機驗證過**（驗證後拿掉這句）。

1. 把 ubuntu-rockchip v2.4.0 的 `ubuntu-24.04-preinstalled-server-arm64-orangepi-5.img.xz`（999 MB，SHA-256 `9031bcb5d4640260bc3e029e5f961fe9eaa9a77added3199c59e1e2ca2567d7f`）燒到 32 GB 以上的 microSD，用 balenaEtcher（筆電已經裝了）。Windows 跳出「要格式化」一律按取消。
2. 讀卡機拔掉再插回去（Etcher 燒完會退出），把 `cloud-init/user-data`、`cloud-init/network-config` 複製到 `CIDATA` 磁碟，覆蓋原本的；`meta-data` 不動。
   - `network-config`：`en*` 網卡固定 `10.69.98.11/24`，沒有閘道、沒有 DHCP、沒有 IPv6
   - `user-data`：主機名稱 `tel-nav`；`ros2`（筆電的金鑰、sudo 不用密碼、群組 `dialout`（LiDAR）`systemd-journal`）；映像原本的 `ubuntu`／`ubuntu` 留著當備用（第一次登入要改密碼）
3. 插卡、網路線接筆電的 USB 網卡、開機，2–3 分鐘後 `ssh ros2@10.69.98.11`。
4. 連不上：接螢幕用 `ubuntu` 登入，看 `ip -br a`、`cloud-init status --long`；或照 `../TEL-PI/` 交接檔的方法，聽網路線上的 ARP 找 IP。

## 怎麼上網（裝套件）

Pi 沒有對外網路。要裝東西時，從筆電開 SSH 反向通道，借筆電的網路（跟視覺 Pi 一樣，不用改筆電或 Pi 的網路設定）：

```bash
ssh -t -R 1080 ros2@10.69.98.11 "TEL_PROXY=socks5h://127.0.0.1:1080 bash ros2_ws/src/tel_nav_bringup/scripts/install.sh"
```

- 這就是 VS Code 的「Pi：安裝環境（經筆電上網）」。`-R 1080` 在 Pi 的 `127.0.0.1:1080` 開一個 SOCKS 代理，連線從筆電出去，SSH 一斷就沒了。`install.sh` 的 apt、curl、pip 都走這個代理，可以重複執行（裝好的會跳過）。
- 自己裝別的東西時，一樣先開 `ssh -R 1080 ros2@10.69.98.11`，然後 pip、curl 加 `--proxy socks5h://127.0.0.1:1080`；apt 加 `-o Acquire::http::Proxy=socks5h://127.0.0.1:1080 -o Acquire::https::Proxy=socks5h://127.0.0.1:1080`。
- 時鐘慢太多時 HTTPS 的憑證檢查會失敗、apt 會說套件清單「還沒生效」：`install.sh` 會先對時。
- **不要 `apt upgrade`**：ubuntu-rockchip 的 PPA 可能換掉核心。只用 `apt install` 裝指定的套件。

## VS Code

用 VS Code 打開 `TEL-NAV` 資料夾，`.vscode/` 已經設好（11/01 從 `_vscode/` 改名）：

- `settings.json`：Pi 的位址 `tel.piTarget`（預設 `ros2@10.69.98.11`）和服務名稱 `tel.piService`，IP 定案後改這裡（VS Code 會把這兩個標成「未知的設定」，不影響）。換行一律 LF：shell 腳本、systemd 檔存成 CRLF，在 Pi 上會執行失敗。
- `tasks.json`（Ctrl+Shift+P →「Tasks: Run Task」）：
  - 「Pi：傳程式」（`tools/push.py`：打包、分塊傳、比對 SHA-256、換掉每個套件的資料夾，第 6 部分 11/12）、「Pi：傳程式（scp，舊的做法）」、
    「Pi：編譯（colcon，Release）」、「Pi：傳程式＋編譯」（Ctrl+Shift+B，`push.py --build`）、「Pi：部署（傳程式＋編譯＋重新啟動服務）」
    （`push.py --build --restart`）
  - 「Pi：安裝環境（經筆電上網）」（`scripts/install.sh`，見「怎麼上網」）
  - 「Pi：重新啟動服務」「Pi：看 log」「Pi：錄 rosbag」「Pi：溫度與 CPU 頻率」
  - 「Pi：賽前檢查」「Pi：全部測試（約 4 分鐘）」「Pi：賽前檢查的測試（假的 roboRIO＋合成掃描）」（第 6 部分）
  - 「Pi：端到端測試（假的 roboRIO）」（第 2 部分）、「Pi：AMCL 測試（合成掃描）」（第 3 部分）、「Pi：Nav2 測試（合成掃描）」（第 4 部分）、
    「Pi：對手追蹤測試（合成掃描）」（第 5 部分），見「測試方式」
  - 「電腦＋Pi：對接測試（roboRIO 模擬）」「（自訂參數）」（第 6 部分：TEL-RIO 的 `scripts/nav_link_test.sh`，要 Git Bash）
  - 「電腦：跑核心邏輯測試（pytest）」：要先 `pip install pytest`（這台筆電已經有了）；`pytest.ini` 設好了 `pythonpath`。「電腦：對手追蹤 300 次模擬」
- 這台筆電的金鑰（`~/.ssh/id_ed25519`）已經寫在 `cloud-init/user-data`，燒好就能用 `ros2` 登入。`ros2` 的密碼是鎖住的，換一台電腦時要從已經能登入的電腦加新的金鑰（新電腦先 `ssh-keygen -t ed25519`，把 `id_ed25519.pub` 複製過來，在已經能登入的電腦的 PowerShell 執行）：

  ```powershell
  type id_ed25519.pub | ssh ros2@10.69.98.11 "cat >> ~/.ssh/authorized_keys"
  ```

  重燒之前，也可以先把新的金鑰加到 `cloud-init/user-data` 的 `ssh_authorized_keys`。

- 「Pi：傳程式」（`tools/push.py`）把 Pi 上 `tel_*` 套件的資料夾整個換掉（筆電上刪掉、改名的檔案 Pi 上也會不見），上一版搬到 Pi 的
  `~/tel-nav-src-prev/`（不能放在 `~/ros2_ws` 裡：colcon 會找到兩份同名的套件）。`~/ros2_ws/src/sllidar_ros2` 不動。舊的 scp 不會刪
  Pi 上的舊檔。傳檔改用 git 的話，再改 tasks.json。

## 不能改的原則

- roboRIO 是唯一融合位姿、做決策和瞄準的地方。這片只送「帶擷取時間的量測」和 Nav2 的速度指令。
- 這片離線時 roboRIO 照樣跑保底自動（直線路徑、只用里程計），所以可以一部分一部分接上去測。
- 時間一律用 NT server 時間（秒），換算見「時間」。
- 座標系跟 roboRIO 一樣：原點在作業區「靠操作區、右手邊」的角落，+x 朝九宮格板，+y 朝左，θ 逆時針為正，0 = 車頭朝九宮格板。
- Pi 上不要再用 EKF 融合 roboRIO 的陀螺儀（同一份資料不要用兩次）。
- Nav2 的速度指令不直接接馬達，只經 nav_bridge 送給 roboRIO。
- 直接跟 roboRIO 溝通，不經過視覺 Pi 轉送，也不依賴視覺 Pi 的任何資料。

## 時間

ROS 的時間戳是系統時鐘，ntcore 是另一個時鐘，不能直接相加。先在 ROS 時鐘裡算「這筆資料多舊」，再換成 NT server 時間：

```python
age   = (node.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
off   = inst.getServerTimeOffset()            # µs；None = 還沒跟 roboRIO 同步
t_srv = (ntcore._now() + off) / 1e6 - age     # 陣列裡的「擷取時間」（秒）
```

- roboRIO → Pi（`/rio/odom` 等）反過來：`age = (ntcore._now() + off) / 1e6 - t_srv`，ROS 時間戳 = 現在的 ROS 時間 − age。
- `off` 是 None 時不要送，連上 roboRIO 之後才開始送。
- 時間換算寫成純 Python 模組（`tel_nav_bridge/nt_time.py`）。視覺 Pi 有一份一樣的，改一邊就同步改另一邊。
- **定期重新對時（2026/11/01，TEL-PI 先做了，nav_bridge 11/01 照做了：`nt_link.py` 的 `_TempClient`、`tel-nav-sync`，每秒發 `/tel/server_time_resync`；賽前檢查 11/12 第 6 部分照 TEL-PI 的做了：`checks.py` 的 `clock_drift_check`、`resync_check`）**：pyntcore 只在連上時算一次時差、之後不重算（10/31 實測筆電和視覺 Pi 的時鐘差約 42 ppm，8 分鐘就差 20 ms）。`nt_time.py` 照抄 TEL-PI 的（`TEL-PI/src/tel_vision_bridge/tel_vision_bridge/nt_time.py`，含 `ServerTimeResync`：每 30 s 開一個短暫的 NT client 量時差、最近 3 次中位數、跳太多不採用、每秒最多改 1 ms；`NtClock(lambda: resync.offset_us(inst.getServerTimeOffset()), ntcore._now)`）；短暫 client 照 TEL-PI `nt_link.py` 的 `_TempClient`，名稱用 `tel-nav-sync`；bridge 每 0.1 s 呼叫 `poll`、每秒發狀態（TEL-PI 是 `/tel/server_time_resync`）。賽前檢查的「NT 時鐘漂移」也照 TEL-PI 的做（`checks.py` 的 `clock_drift_check`、`resync_check`）。
- 時間戳只能補償位姿；速度指令晚到就是晚到，所以算完立刻 `flush()`，不要等 NT 預設的 100 ms。
- **掃描的時間戳（11/10 查過、改好）**：sllidar_ros2（commit `3430009`）的 `/scan` 時間戳約是**一圈的開始**（`work_loop` 在 `grabScanDataHq` 等這一圈之前取 `now()`），`stamp + scan_time` 約是一圈收完。AMCL 拿整圈對地圖，對到的是一圈中間的位置，時間戳差半圈：合成掃描量到 +47 ms，2 m/s 時移動中誤差 95% 12 cm、停下來後還留著（停著中位數 4.4 cm）。所以加了 `scan_stamp` 節點（`/scan` → `/scan_stamped`，時間戳 = 收完的時間 − 半圈；算法和原始碼的說明在 `tel_nav_bringup/scan_timing.py`），改完量到 +7 ms，移動中 95% 3.7 cm、停著中位數 0.9 cm。`/amcl_pose`、`/scan_filtered`（Nav2、對手偵測）的時間戳都是一圈中間。關掉：launch 參數 `scan_restamp:=false`。
- 每秒在 ROS 上發一次 `/tel/server_time_offset`（std_msgs/Float64，NT server 時間 − ROS 時間，秒），rosbag 一起錄，賽後才能跟 roboRIO、視覺 Pi 的紀錄對齊。

## 兩片 Pi 的介面

| | Topic |
|---|---|
| 這片送 | `/pi/heartbeat`（沿用原本的名字）、`/pi/lidar/pose`、`/pi/nav/cmd_vel`、`/pi/nav/status`、`/pi/opponents` |
| 這片收 | `/rio/odom`、`/rio/nav/goal`、`/rio/initial_pose`、`/rio/phase`、`/rio/pose`（11/10 加的，只在 AMCL 重開後重設它；roboRIO 本來就 50 Hz 送給所有 client，不用改）（`/rio/imu` 目前沒有節點用，先不訂閱） |
| 視覺 Pi 送（這片不要送） | `/pi/vision/heartbeat`、`/pi/vision/designated`、`/pi/vision/aim` |

- roboRIO 把兩片的 heartbeat 分開判斷。這片離線時：改走 roboRIO 的直線路徑、只用里程計，下半場速度上限降到 1 m/s（看不到對手）；TEL 照射（看視覺 Pi）。
- 細節（陣列順序、單位、pyntcore 範例）以 ORANGE_PI_NT.md 為準。

## ORANGE_PI_NT.md 裡最容易出錯的幾條

- `/rio/nav/goal`：編號跟現在不一樣就是新目標（roboRIO 重開機會從 1 重來）；只有一個元素代表取消。目標點已經是射擊點後方 0.2 m。
- `/pi/nav/status`：收到新目標先回「導航中」（1），roboRIO 要看過一次 1，「到達」（2）才算數。
- `/pi/nav/cmd_vel`：每一筆的時間都要變（roboRIO 靠值有沒有變判斷新指令）；要填正在執行的目標編號；超過 0.2 s 沒新指令 roboRIO 就改走直線路徑。
- `/rio/odom` 開機後不會重設，是 odom 座標系；AMCL 負責 map → odom。
- `/pi/lidar/pose` 的時間用掃描的時間戳，不是送出的時間；σ 從 AMCL 共變異數開根號。
- 會連續送的量測要 `sendAll=True`，每次 `set()` 後 `flush()`。
- 訂閱也要把 `periodic` 調小：`/rio/odom` 用 0.01（NT4 的 server 預設每 100 ms 才送一次，odom 最多晚 100 ms，3 m/s 時 TF 最多差 30 cm），`/rio/nav/goal`、`/rio/phase` 用 0.02。

ntcore 本身要注意的（11/01 寫 nav_bridge 時在筆電、Pi 上量到的，`nt_link.py` 都處理了；視覺 Pi 也適用，見「待確認」）：

- **`flush()` 有 5 ms 的限速**：上一個 flush 不到 5 ms 又 flush，這次不送，值要等 publisher 的 `periodic`（預設 0.1 s）才出去，量到晚約 160 ms。heartbeat、速度指令、位姿各自 flush，常常撞在一起，所以這片送的 publisher 全部 `periodic=0.005`（晚約 10 ms；periodic 到了也只送有變的值）。沒有 sendAll 的 topic 5 ms 內 set 兩次只會送最後一個，所以「導航中」至少留 0.15 s 才回報「到達」。
- **重複的值**：ntcore 不送「跟上次送出去的一樣」的值，而且重連後還是拿斷線前送出去的比。`/pi/nav/status` 會重複（roboRIO 重開機前後都是 `[1, 1]`），不加 `keepDuplicates=True` 的話重開後的「導航中」送不出去。
- **重連時會重送最後一筆**：roboRIO 那邊的 `/rio/initial_pose`、`/rio/nav/goal`，還有這片自己送的速度指令、位姿。nav_bridge：比 1 s 舊的 `/rio/initial_pose` 不用（不然比賽中重連、nav_bridge 重開會把 AMCL 拉回起點），斷線時把速度指令清成 0、目標編號 0（roboRIO 重開後編號從 1 重來，舊的指令會被拿來開 0.2 s），斷線時目標作廢、Nav2 停下來，重連後收到的目標都當新的。
- **NetworkTableInstance 刪掉再開新的**，新的會用到一樣的 handle 編號：舊的 publisher、subscriber 物件晚一點才被回收的話，會把新 instance 上的關掉（只有測試、假的 roboRIO 會刪掉再開；`close()` 都先把它們關掉）。

## 兩片 Pi 之間

- **預設不直接通訊。** 這片要的資料都從 roboRIO 來；視覺 Pi 要的位姿用 roboRIO 的 `/rio/pose`，不跟這片要。ROS 設成只在本機（`LOCALHOST`），DDS 的探索封包不會跑到網路上，也就沒有跨板的 DDS 問題。
- 以後真的要互傳（用 ROS 2）：
  - 兩片 `ROS_DOMAIN_ID` 一樣，`ROS_STATIC_PEERS` 填對方的 IP（單播，不用 multicast，封包不會經無線電送出去）。
  - 用 chrony 對時，因為 ROS 訊息的時間戳是各自的系統時鐘。這片當 server（`/etc/chrony/chrony.conf` 加 `local stratum 10`、`allow 10.69.98.0/24`），視覺 Pi 加 `server 10.69.98.11 iburst`。視覺 Pi 的 ROS 啟動前最多等 10 秒同步（`chronyc waitsync 10 0.01 0 1`），等不到也照樣啟動，不能因為這片沒開就卡住。
  - 只傳結果（座標、狀態），不傳掃描或影像。
  - 先寫進兩個交接檔。
- 練習時想在電腦上看 ROS 資料：Pi 上開 `foxglove_bridge`（`ros-jazzy-foxglove-bridge`），電腦用 Foxglove 連 `ws://10.69.98.11:8765`。比賽時不要開。

## 效能

- 自己編的 C++（sllidar_ros2）一定用 Release：colcon 預設不開最佳化，可能慢好幾倍（tasks 已經加 `-DCMAKE_BUILD_TYPE=Release`）。apt 裝的 Nav2、AMCL 本來就是 Release。
- 對手偵測的地圖相減、分群用 numpy／scipy（KD-tree），不要用兩層 Python 迴圈。
- 裝散熱片＋風扇。AMCL、Nav2、對手追蹤一起跑時，用「Pi：溫度與 CPU 頻率」看有沒有過熱降頻。
- 分開後 Nav2 有整片 CPU：先照計畫書的設定（20 Hz、model_dt 0.05、batch 1000），量過 controller_server 的實際頻率和 CPU 使用率，再考慮加大 batch_size 或提高頻率（model_dt 要跟著改）。

## 套件結構（第 1 部分建立）

```
TEL-NAV/src/            → Pi 的 ~/ros2_ws/src/
  tel_nav_bringup/      launch（nav.launch.py）、config（ros.env、nav_options.env（第 6 部分：服務的 launch 選項 AVOID_BALLS）、
                        sllidar_c1.yaml、lidar_mount.yaml、laser_filters.yaml、amcl.yaml、nav2.yaml）、maps/（field.pgm＋yaml、
                        keepout.pgm＋yaml，自動產生）、behavior_trees/（navigate_tel.xml）、systemd（tel-nav.service、
                        90-tel-logind.conf（第 6 部分：RemoveIPC=no））、udev（/dev/rplidar）、scripts/（install.sh、
                        start_nav.sh、record_bag.sh、e2e_test.sh、amcl_test.sh、nav2_test.sh、opponents_test.sh；第 6 部分：
                        prematch_check.sh、prematch_test.sh、run_tests.sh、rio_link_test.sh）；
                        第 6 部分的 Python：checks.py（賽前檢查的判斷，純 Python，照 TEL-PI 的）、prematch_check.py（賽前檢查）；
                        第 4 部分的 Python：nav_spec.py（TEL-RIO 的常數 ★）、keepout_mask.py（紅線遮罩）、nav2_test_rio.py
                        （Nav2 測試的假 roboRIO）、map_points.py＋scan_obstacles.py（扣掉地圖上的點、車子自己的點 → /scan_obstacles，
                        costmap 只用它標記障礙物；第 5 部分扣地圖的點可以直接用 map_points）；
                        第 3 部分的 Python（tel_nav_bringup/）：field_spec.py（場地尺寸 ★）、field_map.py（地圖產生器）、
                        scan_timing.py＋scan_stamp.py（時間戳改成一圈中間）、lifecycle_watch.py＋lifecycle_watchdog.py
                        （map_server、AMCL 當掉重開後重新啟動）、scan_sim.py（合成掃描、測試路線、里程計誤差）、
                        fake_scan.py（合成 /scan 的節點）、amcl_test_rio.py（AMCL 測試的假 roboRIO）
  tel_nav_bridge/       nav_bridge 節點（pyntcore ↔ ROS 2，第 2 部分；topic 和給第 3–5 部分的約定寫在 nav_bridge.py 開頭）：
                        nt_link.py（NT 的 topic、收送）、nav_goal.py（目標點、取消、狀態、速度指令要填的編號）、
                        convert.py（四元數、σ、對手的格式）、match_state.py（階段，跟 TEL-PI 的一樣）、
                        nt_time.py（跟視覺 Pi 的一模一樣，測試也一樣）、amcl_watch.py（AMCL 重開後用 /rio/pose 重設，第 3 部分）、
                        reset_gate.py（開賽重設起點後先等 AMCL 套用、清 costmap 再送目標，第 6 部分）；
                        測試用的 fake_rio.py、fake_nav2.py
  tel_opponents/        對手偵測與追蹤（第 5 部分，11/11）：opponent_spec.py（全部參數，★ 範例值都在這裡）、detection.py（一圈
                        掃描 → 對手的中心）、tracker.py（α-β、在不在動、確認、看不到時留多久）、opponent_tracker.py（ROS 節點）、
                        sim.py（300 次模擬，`python -m tel_opponents.sim --runs 300`）。用 tel_nav_bringup 的 map_points、
                        field_map、nav_spec、scan_sim（Python import；package.xml 不寫 exec_depend，會跟 tel_nav_bringup 循環相依）
TEL-NAV/tools/push.py   「Pi：傳程式」：筆電這邊跑（第 6 部分），不傳到 Pi
TEL-NAV/README.md       給隊員看的用法（第 6 部分）
```

- 第 1 部分（11/01）的骨架：`nav.launch.py` 開 sllidar_node（`lidar:=false` 可以不開），每個部分把自己的節點加進去。第 2 部分加了 nav_bridge（launch 參數 `nt_server`，預設 `10.69.98.2`；respawn），`tel_nav_bridge` 的 `console_scripts`：`nav_bridge`、`fake_rio`、`fake_nav2`。`tel_opponents` 的節點第 5 部分（11/11）加了（見下面）。`pytest.ini` 在 `TEL-NAV/`，電腦上直接跑 `python -m pytest`。
- 第 3 部分（11/10）加的，LiDAR 的資料流：sllidar_node `/scan`（時間戳 ≈ 一圈開始）→ scan_stamp `/scan_stamped`（一圈中間）→ scan_filter（laser_filters）`/scan_filtered` → amcl（＋nav_bridge 的 `/odom`、TF odom → base_link）→ `/amcl_pose`、TF map → odom → nav_bridge `/pi/lidar/pose`。
  - launch 參數：`localization`（預設 true；false = 不開 map_server、AMCL、lifecycle_manager，e2e_test.sh 用）、`map`（預設 `maps/field.yaml`）、`scan_restamp`（預設 true；false = laser_filters 直接吃 `/scan`）。靜態 TF、scan_stamp、scan_filter 一直開（沒有 `/scan` 時不吃 CPU）。每個節點都 respawn。map_server、amcl 開機時由 lifecycle_manager_localization 開（不用 bond，原因見「待確認」AMCL 重開那一項）；當掉、launch 重開它們之後由 lifecycle_watchdog 重新 configure、activate。全部在根 namespace。
  - `tel_nav_bringup` 的 `console_scripts`：`scan_stamp`、`lifecycle_watchdog`、`make_field_map`、`fake_scan`、`amcl_test_rio`。
  - 地圖：`field_spec.py` 是場地尺寸（前半跟 TEL-RIO 的 `FieldConstants.java` 一樣，pytest 會比對；後半是只有地圖用的 ★），`field_map.py` 畫成 2 cm／格的 pgm＋yaml（431 × 252 格，原點 (−0.5, −0.5)）：牆、隔板、九宮格板、Truss 柱是 0（有東西），作業區和紅線到九宮格板之間是 254（空的），其他是 205（不知道，`free_thresh` 0.1 才會被當成不知道）。格子的位置照 AMCL 的算法（origin + i × 解析度 當格子中心），牆的內面剛好落在一排格子上；Nav2 的 costmap 照 ROS 的慣例看會偏半格（1 cm）。**紅線沒有畫成牆**（AMCL 會以為那裡有東西），Nav2 不能越過紅線要第 4 部分另外做（keepout）。改了 `field_spec.py` 要在 `src/tel_nav_bringup` 底下跑 `python -m tel_nav_bringup.field_map` 重新產生，忘了的話 pytest 會失敗。
  - rosbag 回放（`lidar:=false`）：bag 裡的 `/scan` 會再經過 scan_stamp、laser_filters，bag 裡的 `/scan_filtered`、`/amcl_pose`、TF map → odom 會跟現場算的撞在一起：回放時用 `--topics` 只放 `/scan /odom /tf /tf_static /tel/...`（TF 也要過濾掉 map → odom，或在 Foxglove 看 bag 就好）。
- 第 4 部分（11/10）加的，Nav2：
  - 速度指令：controller_server（MPPI，Omni）`/cmd_vel_nav` → velocity_smoother（50 Hz）`/cmd_vel`（Twist）→ nav_bridge（`cmd_vel_topic`、`cmd_vel_stamped` 用預設，不用改）→ `/pi/nav/cmd_vel`。目標：nav_bridge → bt_navigator 的 `navigate_to_pose` → 行為樹 `behavior_trees/navigate_tel.xml` → planner_server（Theta\*，`/compute_path_to_pose`）＋controller_server（`/follow_path`）。
  - 檔案：`config/nav2.yaml`（全部 Nav2 參數，開頭寫了速度怎麼分段往上調）；`behavior_trees/navigate_tel.xml`（簡化行為樹：新目標、路徑被擋住、每 0.5 s 重新規劃；沒有 Spin、BackUp、Wait、清 costmap，失敗就整棵樹失敗）；`tel_nav_bringup/nav_spec.py`（從 TEL-RIO 照抄的車框、OpponentGuard、AutoConstants、射擊點，和算出來的膨脹半徑、keepout 的 x；pytest 跟 Java 比對）；`tel_nav_bringup/keepout_mask.py` → `maps/keepout.pgm`＋`.yaml`（紅線的 keepout 遮罩，跟 field.pgm 一格對一格；改了 `nav_spec.py` 要在 `src/tel_nav_bringup` 底下跑 `python -m tel_nav_bringup.keepout_mask`，忘了 pytest 會失敗）；測試工具 `tel_nav_bringup/nav2_test_rio.py`（假的 roboRIO，車子照 Nav2 的速度指令開）、`scripts/nav2_test.sh`。
  - launch 參數：`navigation`（預設 true；false = 不開 Nav2，e2e_test.sh 用）、`keepout_mask`（預設 `maps/keepout.yaml`）。Nav2 的 lifecycle 節點照 `nav.launch.py` 的 `NAV2_NODES` 順序由 lifecycle_manager_navigation 開（`bond_timeout: 0`），lifecycle_watchdog 現在看定位＋Nav2 全部 8 個節點（`OpaqueFunction` 照 `localization`、`navigation` 決定）。每個節點都 respawn。costmap：global（map，整個場地，2 cm＝跟地圖一樣）、local（**map**，9 × 9 m 跟著車子，5 cm）；兩個都有 static_layer、obstacle_layer（`/scan_filtered`）、inflation、KeepoutFilter。
  - `tel_nav_bringup` 的 `console_scripts` 多了 `make_keepout_mask`、`nav2_test_rio`、`scan_obstacles`（launch 在 `navigation` 為 true 時開，約 20% 一個核心）。
  - 沒有新的 apt 套件：install.sh 第 1 部分就把要用的 Nav2 套件裝了（`costmap_filter_info_server` 在 nav2-map-server、KeepoutFilter 在 nav2-costmap-2d、BT 節點在 nav2-behavior-tree，bt-navigator 會帶）。behavior_server（nav2-behaviors）沒有用到，裝著備用。
- 第 5 部分（11/11）加的，對手偵測與追蹤：
  - 資料流：`/scan_filtered`（＋TF map → laser，一圈頭、1/4、中間、3/4、尾 5 個時間，每一格用它被量到那一刻的位姿）→ opponent_tracker → `/tel/opponents`（Float64MultiArray，照 `nav_bridge.py` 開頭的約定：第一個數是這一圈掃描的 ROS 時間戳，然後每台 id, x, y, vx, vy, moving）→ nav_bridge → `/pi/opponents`。只在 `/tel/half` = SECOND 時追蹤、每一圈都發（沒有對手時只有時間戳：roboRIO 靠陣列有沒有變判斷資料新不新）；換半場、`/tel/match_id` 換了就重來（編號從 1）。上半場不處理掃描（不吃 CPU）。另外發 `/tel/opponent_detections`（追蹤之前每一群的中心、點數，rosbag 調參數用）。
  - 偵測（`detection.py`）：扣掉車子自己（車框外 `SELF_MARGIN`）、地圖上 10 cm 內的點、ROI 外（作業區，紅線外多 10 cm）→ 分段（相鄰 ≤ 10 cm、中間沒看穿到別的東西；中間只隔著死角 ≤ 40 cm 也接；被前面的球切開的同一面也接；一圈的頭尾也接）→ 合併（段跟段 ≤ 0.6 m，合起來最遠兩點 ≤ 0.9 m；小段要併進有大段的群要 ≤ 15 cm，對手旁邊的球不會被併進來）→ 有一段 ≥ 15 cm 的是對手；都是小段、但最遠兩點 ≥ 25 cm 的是「不確定」（兩三顆球、或只看得到輪子的對手）；其他是球；整群都在牆 20 cm 內的是牆的雜訊（定位有誤差時偏出來的）→ 估中心：沿視線，最近那一面（深度第 5 百分位）再往後推「看到的橫向寬度的一半」，限制在對手的半寬～半對角線（0.25～0.35 m）；群的一邊貼著死角或被擋住時，那一邊補到一個車寬；不能推到牆外。計畫書寫的是「點的重心沿視線往後推半個車寬」，合成掃描上這個方法準 2–3 倍（0.5 m 方形中位數 3.7 → 1.7 cm，只看得到四個輪子 18 → 3 cm）。
  - 死角（`detection.BlindSectors`）：每一格「長期量不到或是車子自己」的比例（指數平均）> 0.6 就是死角。LiDAR 在車子中間時，四個模組在掃描裡各擋住 15–20°（合成掃描的模組 8 × 8 cm、在 ±0.19 m；一圈約 15% 看不到），對手常常一半在死角裡、或整台躲在裡面。
  - 追蹤（`tracker.py`）：α-β（σ 0.07 m、3 m/s²，dt 0.1 s 時 α 0.60、β 0.27）；配對 0.8 m（看不到時每秒再加 2 m）；連續 3 圈才送；「不確定」的要擬合判斷成在動才送（球不會自己動），送過之後停著也照送；確定是對手的，「不確定」的偵測要在預測 0.3 m（＋速度 × 0.3 s）內才用；在不在動用最近 1 s 的直線擬合（> 0.35 在動、< 0.18 停，至少 0.9 s 的量測）；看不到時：那個方向看得穿 0.3 s 刪、被擋住 2 s、死角 5 s，預測最多往前推 0.5 s（之後位置停住、速度送 0）；新的對手確認時，0.5 s 沒看到的舊的刪掉（不留鬼影）；送出的位置限制在場地裡。
  - 給 Nav2 的「去掉球的掃描」：launch 參數 `avoid_balls`（預設 true＝跟第 4 部分一樣，Nav2 繞球）。false 時 opponent_tracker 上下半場都發 `/scan_no_balls`（跟 `/scan_obstacles` 一樣扣掉車子自己、地圖上的點，再扣掉球），launch 把 controller_server、planner_server 的 `/scan_obstacles` 改名成它，scan_obstacles 不開。差別見「待確認」球要不要繞那一項。
  - launch 參數：`opponents`（預設 true；false = 不開 opponent_tracker，e2e_test.sh 用，fake_nav2 發假的 `/tel/opponents`）、`avoid_balls`（上面）。opponent_tracker respawn。節點參數（`opponent_tracker.py` 開頭）：`halves`（預設 SECOND；`FIRST,SECOND` 或 `ALWAYS` 練習時上半場也追）、`deskew`、`scan_inverted`（預設照 `sllidar_c1.yaml`）、一些 ★ 的值（同名的小寫參數蓋掉 `opponent_spec.py`）。
  - `tel_opponents` 的 `console_scripts`：`opponent_tracker`、`opponent_sim`；`tel_nav_bringup` 多了 `opponents_test_rio`、`opponent_sim.py`（會動的對手、Pi 測試的劇本）、`scan_sim.Scanner.scan(dynamic=...)`（每一段光束用那一刻的對手位置）、`fake_scan` 的參數 `scenario`、`start_file`、`scripts/opponents_test.sh`。
- Nav2 不裝 `navigation2`、`nav2-bringup` 兩個總套件：Jazzy 的 `nav2-bringup` 會拉 Gazebo（`ros_gz_sim`）、TurtleBot 模擬，`navigation2` 會拉 RViz（`nav2_rviz_plugins`）。install.sh 只裝用得到的套件；要用到別的 Nav2 套件（例如 collision_monitor、smoother）時加進 install.sh 的清單。launch 也要自己寫，不能用 nav2_bringup 的 `navigation_launch.py`。
- 第 6 部分（11/12）加的，整合與文件：
  - 賽前檢查（`prematch_check.sh` → `prematch_check.py`，判斷在 `checks.py`）：照 TEL-PI 的同名檔案寫，Report、讀 /sys、溫度、CPU 頻率、
    heartbeat、NT 時鐘漂移、重新對時、SD 卡、服務的判斷和用語一樣；這片多了「沒接」（roboRIO、LiDAR 沒接上，不是程式壞了）和「--」（因為
    沒接所以沒檢查），結束碼：有 NG 或有東西沒接是 1。檢查的內容寫在 `prematch_check.py` 開頭，★ 門檻在 `checks.py` 開頭（掃描對得上
    地圖 75%／50%、車框外 25 cm、AMCL 的 σ 跟 LidarPoseGate 一樣…）。`tel_nav_bringup` 的 `console_scripts` 多了 `prematch_check`；
    package.xml 多了 `map_msgs`（costmap 的更新）。不用 psutil（這片沒裝）：行程讀 /proc
  - `config/nav_options.env`：`start_nav.sh` 讀它，`AVOID_BALLS` 傳成 launch 參數（後面給的參數蓋掉它）。比賽要改的開關都放這裡
  - `nav2_test_rio --idle 秒`：假的 roboRIO 停在右邊起始框（DISABLED，一直送 /rio/odom、/rio/pose），`prematch_test.sh` 用
  - 依階段開關：計畫書的三項（AMCL 一直跑、Nav2 只在 DRIVE 送指令、對手追蹤只在下半場）第 2–5 部分就做到了（Nav2 的部分是 roboRIO
    只在 DRIVE 送目標、離開前取消，nav_bridge 只轉送現在的目標的指令），第 6 部分沒有再加程式
- 錄 rosbag：`record_bag.sh` 錄 `/tel/` 底下全部（第 5 部分的 `/tel/opponents`、`/tel/opponent_detections`、測試時 fake_scan 的 `/tel/sim/opponents` 也在裡面），再加 `/scan`、`/scan_filtered`、`/scan_no_balls`、`/amcl_pose`、`/tf`、`/tf_static`、`/odom`、`/initialpose`、`/map`、`/plan`、`/goal_pose`、`/cmd_vel*`、兩個 costmap；不錄 `/particle_cloud`（太大）。之後的 topic 放在 `/tel/` 底下就會自動錄到。

- 核心邏輯（時間換算、目標點與取消的判斷、地圖相減、分群、追蹤）寫成不依賴 rclpy 的純 Python 模組，ROS 節點只做包裝。這樣在沒有 ROS 的電腦上也能測（VS Code 的 pytest task）。
- `ros2 pkg create` 產生的 `test_flake8.py`、`test_pep257.py`、`test_copyright.py` 要 ament，Windows 上跑不了，pytest task 已經跳過它們。
- sllidar_ros2 由安裝腳本下載固定版本到 Pi 的 `~/ros2_ws/src/`，不放進這個資料夾（`scp` 不會刪掉它）。

## 分成 6 個部分

估計用量以「把 roboRIO 剩下的程式全部寫上去」那一次當 1 份（約 810 萬加權 token），每項可能差正負一半。建議每 1–2 個部分開一個新對話：1＋2、3＋4、5、6。

| # | 部分 | 重點（細節見 plan.md） | 估計 |
|---|---|---|---|
| 1 | 環境與骨架 | 3 個套件、安裝腳本（apt：Nav2 用得到的套件（11/01 改成不裝 navigation2、nav2-bringup，見「套件結構」）、laser-filters；源碼：sllidar_ros2（支援 C1）；pip：pyntcore 等）、固定 IP、主機名稱、ROS 環境變數、systemd 開機啟動、SSH 金鑰、錄 rosbag 腳本；VS Code tasks 實際跑一次 | 0.1 |
| 2 | nav_bridge | `/rio/odom` → `/odom`＋TF（時間換算）；`/rio/initial_pose` → `/initialpose`；`/rio/nav/goal` → NavigateToPose（含取消）；Nav2 速度指令與狀態回傳（算完立刻 flush）；`/amcl_pose` → `/pi/lidar/pose`（σ 從共變異數開根號，時間用掃描的時間戳）；`/pi/heartbeat` 10 Hz；`/rio/phase` 轉成 ROS topic 給其他節點開關；AIM／SHOOT 時 10 Hz 呼叫 AMCL `request_nomotion_update`；送 `/pi/opponents`（資料來自第 5 部分）；`/tel/server_time_offset`；用假的 roboRIO（pyntcore NT server）測 | 0.2 |
| 3 | LiDAR＋地圖＋AMCL | sllidar_ros2（10 Hz）；laser_filters（濾掉車身半徑內的點、四個模組、ScanShadowsFilter）；base_link → laser 靜態 TF（★）；用場地尺寸（跟 TEL-RIO 的 FieldConstants 一致）自動畫地圖；AMCL：OmniMotionModel、set_initial_pose、update_min_d／a 0.02、粒子 300–1000、max_beams 60、likelihood_field | 0.15 |
| 4 | Nav2 | Theta\*＋MPPI（Omni，vx／vy 先 1.5、wz 3.0、ax 3.0）＋velocity_smoother（y 不能是 0）；20 Hz、model_dt 0.05、batch 1000；到點容許 0.1 m；footprint 0.5 × 0.5 m，膨脹半徑跟 roboRIO 的對手安全距離（OpponentGuard）一致；簡化行為樹（不原地轉、不倒退，失敗就回報）；分段調速說明。Jazzy 的 cmd_vel 預設是 Twist | 0.2 |
| 5 | 對手偵測與追蹤 | 扣掉地圖上 10 cm 內的點、分群、0.6 m 內合併、去掉小群（球）、中心沿視線往後推半個車寬、α-β（量測雜訊 0.07 m、加速度 3 m/s²）、1 s 直線擬合判斷在不在動（0.35／0.18 m/s 遲滯）；只在下半場跑；300 次模擬測試 | 0.25 |
| 6 | 整合與文件 | 一鍵啟動、依階段開關、端到端測試工具、README、賽前檢查（heartbeat、溫度、掃描沒有假點） | 0.15 |
| — | 上實車除錯 | 每個問題（貼錯誤訊息、在新對話裡） | 0.05–0.1 |

## 測試方式

- Claude 的工作環境沒有 ROS：能跑純 Python（核心邏輯、NT 那一半用 pyntcore 測），ROS 的部分要在 Pi 上驗證。
- roboRIO 端的模擬模式有兩片假的 Pi（`PerceptionIOSim`），SmartDashboard 的 `Sim/NavPiOnline` 取消勾選＝這片離線，可以先看 roboRIO 的備援。這片接上實車模式後，AdvantageScope 的 `Perception/*`（`NavPiOnline`）、`LidarGate/*` 可以看 roboRIO 收到什麼、用了哪些。
- 視覺 Pi 不用開也能測這片。
- 錄 rosbag：`/scan`、`/amcl_pose`、Nav2 的路徑和 cmd_vel、對手偵測結果、`/tel/server_time_offset`；到駁二現場一定要錄一份。
- **電腦上的 pytest**（VS Code「電腦：跑核心邏輯測試」，約 30 秒（第 6 部分起 227 個），Pi 上在 `~/ros2_ws/src/tel_nav_bridge` 跑 `python3 -m pytest test` 也一樣）：純 Python 的邏輯，加上 `test_nt_link.py`（跟本機的 NT server 實際收送，含 server 重開）、`test_bridge_loop.py`（不用 ROS 的端到端：fake_rio ↔ NT ↔ NavNtLink＋GoalTracker＋純 Python 的假 Nav2，含 roboRIO 重開機）。
- **Pi 上的 AMCL 測試**（還沒接 LiDAR，第 3 部分 11/10）：`bash ~/ros2_ws/src/tel_nav_bringup/scripts/amcl_test.sh`（VS Code「Pi：AMCL 測試（合成掃描）」，約 45 秒，最後一行 PASS／FAIL；選項 `--speed`、`--accel`、`--no-restamp`、`--kill-amcl 秒`、`--record`）。停掉服務，開 `nav.launch.py nt_server:=127.0.0.1 lidar:=false`（整套定位）、fake_scan（從 nav_bridge 的 `/odom` 推回真實位姿，用場地合成 `/scan`：跟 sllidar 一樣一圈 0.1 s、每一格用量到那一刻的位姿、時間戳是一圈開始；雜訊 2 cm、掉點 2%、地圖上沒有的對手和 6 顆球、自己的四個模組）、amcl_test_rio（假的 roboRIO：照路線送 `/rio/odom`，odom 座標系跟 map 不一樣、位移多 2%；起點故意擺歪 4 cm、−3 cm、1.5° 送 `/rio/initial_pose`；中間、左欄射擊點各停 AIM 2 s、SHOOT 2 s），收 `/pi/lidar/pose` 跟真實位姿比。檢查收斂、移動中和停著的誤差、頻率（停著靠 nomotion）、多舊、σ 會不會被 LidarPoseGate 擋，另外印「時間戳偏差」（移動方向的誤差 ÷ 速度）。最後印每個節點的 CPU。紀錄在 Pi 的 `~/e2e/日期時間_amcl/`（`lidar_pose.csv` 是每一筆的比較）。`--kill-amcl 秒`：路線開始後幾秒用 SIGKILL 讓 AMCL 當掉（像 segfault），多繞一圈（約 36 秒），多檢查 15 秒內有位姿回來、重開後送出去的位姿誤差都在 15 cm 內（沒有起始框那種錯的），當掉到回來這段不算進頻率和誤差。移動中的誤差只算 LidarPoseGate 會收的（σxy ≤ 15 cm、σθ ≤ 8°）；擷取時間多舊看「超過 250 ms（roboRIO 丟掉）的比例 ≤ 2%」。
- **Pi 上的 Nav2 測試**（還沒接 LiDAR、roboRIO，第 4 部分 11/10）：`bash ~/ros2_ws/src/tel_nav_bringup/scripts/nav2_test.sh`（VS Code「Pi：Nav2 測試（合成掃描）」，約 1.5 分鐘，最後一行 PASS／FAIL；`--record` 同時錄 rosbag）。停掉服務，開整套 `nav.launch.py nt_server:=127.0.0.1 lidar:=false`（nav_bridge、定位、Nav2）、fake_scan（跟 AMCL 測試一樣，場地上有一台對手、6 顆球）、nav2_test_rio（假的 roboRIO：**車子照 `/pi/nav/cmd_vel` 開**（車身座標換成場地座標、加速度 5 m/s² ★、0.2 s 沒新指令就停），真實位姿經過 OdomModel 送 `/rio/odom`，也送 `/rio/pose`；照 DriveToShootingPointCommand 判斷每次開車的結果）。等 lifecycle_manager_navigation 印「Managed nodes are active」（或 watchdog 看到 bt_navigator active）才開始。腳本：起始框 → 中間射擊點的目標點（4.35, 2.0）→ AIM、SHOOT → 開到一半換目標 → 左欄 → 繞過對手 → roboRIO 取消 → 目標在紅線的 keepout 裡（要失敗）→ 目標在對手身上（要失敗）→ 左邊備用點。檢查每次的結果、到達時真實位姿離目標 ≤ 15 cm、第一個速度指令、失敗 2 s 內回報、取消後沒有舊編號的指令、車框沒壓到紅線、離對手 ≥ 5 cm、沒撞牆、速度指令的編號和時間、「導航中」夠快。最後印 Nav2 開好之後每個節點的 CPU（`/proc/<pid>/stat`，一個核心的百分比）、溫度、controller 趕不上 20 Hz 的次數。紀錄在 `~/e2e/日期時間_nav2/`（`track.csv` 是車子的軌跡和指令）。這裡沒有「離射擊點 0.3 m 內 roboRIO 接手」，量的是 Nav2 自己到點的樣子。`--kill 節點`（controller_server、planner_server、velocity_smoother、bt_navigator）：中間射擊點射完、開往左邊備用點的半路 SIGKILL 那個節點，那一次的結果不管，多檢查 30 s 內重新 active（看 lifecycle_watchdog 的 log），之後的開車照常都要對。測 kill 時假的 roboRIO 一定要一直送 `/rio/odom`（不然 TF 斷了，重開的節點會一直等 TF，11/10 因此誤判成 DDS 的問題）
- **電腦上的對手追蹤 300 次模擬**（第 5 部分，11/11）：VS Code「電腦：對手追蹤 300 次模擬」，或在 `src/tel_opponents` 底下 `python -m tel_opponents.sim --runs 300 [--seed N]`（約 80 秒；PYTHONPATH 要有 `src/tel_nav_bringup`、`src/tel_nav_bridge`，task 設好了）。每次隨機一個場面（對手的形狀：0.5 m 方形、0.6 × 0.45 長方形、0.4 m 方形、只看得到四個輪子；停 → 直線開 1–3 m（0.8–2.5 m/s）→ 停，10% 原地轉；我們的車一半停著、一半在開；2–6 顆球；模組的死角；AMCL 那樣的定位誤差），用合成掃描跑 detection＋tracker，跟真實位置比，最後一行 PASS／FAIL（門檻和 11/11 的結果寫在 `sim.py` 開頭）。pytest 裡只跑 25 次（`test_sim.py`，只檢查穩的幾項）。
- **Pi 上的對手追蹤測試**（第 5 部分，11/11）：`bash ~/ros2_ws/src/tel_nav_bringup/scripts/opponents_test.sh`（VS Code「Pi：對手追蹤測試（合成掃描）」，約 1 分鐘，最後一行 PASS／FAIL；`--no-avoid-balls`、`--record`）。停掉服務，開整套 `nav.launch.py nt_server:=127.0.0.1 lidar:=false`（nav_bridge、定位、Nav2 不送目標、opponent_tracker）、`fake_scan scenario:=pi_test`（`opponent_sim.py` 的劇本：對手 A 0.5 m 方形，停 → 開 1.8 m → 停 → 邊開邊轉 → 停 → 原地轉 90° → 停 → 2 m/s 開 1.6 m → 停；對手 B 只看得到輪子，停 20 s 後開 0.9 m；5 顆球）、`opponents_test_rio`（假的 roboRIO：上半場停在起始框 6 s → 下半場：寫 start file（fake_scan 從這一刻開始跑劇本）、我們的車照 `PI_TEST_ROBOT_STEPS` 開（1.5 m/s、邊開邊轉、停著 AIM／SHOOT））。收 `/pi/opponents` 跟擷取時間那一刻的真實位置比：上半場 0 筆；A 的位置、速度誤差、漏掉、在不在動（開始動後 1 s、停下後 1.5 s 不算；原地轉另外印）、每次開始動／停下來多久判斷出來；假目標；多舊（roboRIO 收到時擷取時間是多久以前）、兩筆之間最久隔多久；B 只印出來參考。最後印每個節點的 CPU（`/proc/<pid>/stat`，從節點開起來算的平均）、load、溫度、opponent_tracker 的 30 s 統計。紀錄在 `~/e2e/日期時間_opp/`（`opponents.csv` 每一筆跟真實位置的比較）。
- **Pi 上的端到端測試**（nav_bridge，用假的 AMCL、Nav2）：`bash ~/ros2_ws/src/tel_nav_bringup/scripts/e2e_test.sh`（VS Code「Pi：端到端測試（假的 roboRIO）」，約 1 分鐘，最後一行 PASS／FAIL）。停掉服務，開 `nav.launch.py nt_server:=127.0.0.1 lidar:=false localization:=false navigation:=false opponents:=false`（第 3 部分起不開真的 AMCL、第 4 部分起不開真的 Nav2、第 5 部分起不開真的對手追蹤，不然跟 fake_nav2 的假 AMCL、假 Nav2、假的 `/tel/opponents` 撞在一起；fake_nav2 的固定對手留著，檢查 nav_bridge 轉送的值、時間換算、只在下半場送，真的追蹤用 opponents_test.sh 測；fake_nav2 的結果照腳本控制，roboRIO 那一邊的每一種狀況都測得到，所以留著）、fake_nav2（假的 Nav2 action server、AMCL 的 `/amcl_pose` 和 `request_nomotion_update`、對手追蹤的 `/tel/opponents`）、fake_rio（假的 roboRIO，照 DriveToShootingPointCommand 判斷開車的結果），跑完開回服務。腳本：先模擬 roboRIO 重開機（目標 1 進行中），再兩場（上、下半場），每場有一般到達、Nav2 馬上到達、同一個迴圈換目標、roboRIO 取消、取消後下一個迴圈就來新目標、規劃失敗；最後把 nav_bridge 關掉讓 launch 重開。兩邊各印總結（每一項 OK／NG），紀錄在 Pi 的 `~/e2e/`。真的 AMCL 用上面的 amcl_test.sh 測（第 4 部分起 Nav2 也一起開著、不送目標，跟比賽時一樣的 CPU 負擔），真的 Nav2 用 nav2_test.sh 測。

- **Pi 上的全部測試**（第 6 部分，11/12）：`bash ~/ros2_ws/src/tel_nav_bringup/scripts/run_tests.sh [e2e amcl nav2 opponents prematch]`
  （VS Code「Pi：全部測試（約 4 分鐘）」）。先停服務一次，依序跑 e2e_test.sh、amcl_test.sh、nav2_test.sh、opponents_test.sh、
  `prematch_test.sh rio`，每個的輸出照樣印，最後每個一行 PASS／FAIL（含紀錄資料夾），全部 PASS 才 PASS；跑完開回服務。
- **Pi 上的賽前檢查的測試**（第 6 部分）：`bash ~/ros2_ws/src/tel_nav_bringup/scripts/prematch_test.sh [rio|no-rio|service]`。rio：停服務，
  開整套（`nt_server:=127.0.0.1 lidar:=false`）＋fake_scan＋`nav2_test_rio --idle`，等 Nav2 開好再 8 s，跑 `prematch_check --nt-server
  127.0.0.1`，跟預期比（NG 只能是「服務沒在跑」「測試用的程式還開著」，沒接的只有 LiDAR，一定要有的 OK 行）；no-rio：不開假的
  roboRIO（沒接 roboRIO、LiDAR，Nav2 印「--」）；service：直接對服務跑（沒接任何東西時，沒接 roboRIO、LiDAR，沒有 NG）。紀錄在
  `~/e2e/日期時間_prematch-模式/`（`prematch.txt`）。
- **電腦＋Pi 的 roboRIO 模擬對接**（第 6 部分）：筆電 Git Bash `bash TEL-RIO/scripts/nav_link_test.sh [--side right] [--half second] [-s 秒]`
  或 `--all`（VS Code「電腦＋Pi：對接測試（roboRIO 模擬）」「（自訂參數）」）。筆電跑 `./gradlew simulateMatch -PrealPi -Pwhich=nav`
  （TEL-RIO 真的 roboRIO 程式、照真實時間），ssh -R 5810 接到 Pi 上的 `rio_link_test.sh`（停服務，開整套＋fake_scan；fake_scan 的
  `map_from_odom` = 起始框、`odom_scale` 1.0：模擬裡 roboRIO 的 /rio/odom 從開機的 (0, 0, 0) 算起、里程計就是真值）。roboRIO 等 Pi 連上、
  再等 20 s（Nav2 要有 /rio/odom 才開得完，`-PsettleSec`），跑一場（自動 60 s、手動 10 s）。roboRIO 那邊的判斷（`NavLinkRecorder.java`）
  寫在 `TEL-RIO/build/pi-link/日期時間_nav…/run-11/phase0.md`「定位避障 Pi 對接」：連線、Pi 在線、/pi/lidar/pose 多舊和準不準（跟
  模擬的真值比）、時間戳偏差、LidarPoseGate 收了幾成、融合後的位姿誤差、每次開往射擊點有沒有用 Nav2、下半場對手資料新不新、射了幾顆；
  Pi 那邊的總結（nav_bridge 連上、Nav2 開好、沒有節點掛掉、fake_scan 的 AMCL 誤差）。兩邊都 PASS 才 PASS。視覺 Pi 沒接（roboRIO 照它離線
  的備援：不射 TEL）。

## 待確認

- [x] 第二片 Orange Pi 的型號：Orange Pi 5、8 GB、32 GB SD（11/01，現況見「環境」）
- [x] ROS 2 版本：Jazzy（11/01 裝好）
- [x] 這片的固定 IP：`10.69.98.11/24`（11/01 設好；`.vscode/settings.json` 本來就是這個）
- [x] 程式怎麼傳到 Pi：11/12 起「Pi：傳程式」用 `tools/push.py`（打包、分塊傳、比對 SHA-256、換掉每個套件的資料夾；見「VS Code」）。改用 git 的話再改 tasks.json
- [x] 計畫書提到的 `pi_filters.py`（OpponentTracker）手上有沒有；有的話第 5 部分沿用。11/01 查過：FRC 兩片 Pi 的備份（`../_backup/`）裡只有 `visionCoprocessor/utils/filters.py`（`KalmanFilter2D`、`EMAFilter2D`），沒有 OpponentTracker。**11/11 第 5 部分照計畫書重寫**（`tel_opponents/tracker.py`；FRC 的 KalmanFilter2D 是 40 Hz 的相機用的，沒有沿用）；之後找到 `pi_filters.py` 的話可以拿它的模擬結果跟 `sim.py` 比
- [ ] **第 3 部分的 ★ 範例值**（11/10 先用範例值寫好、用合成掃描測過；量好改檔案、傳到 Pi、重新啟動服務。config 的 yaml 不用重新編譯（`--symlink-install`），`field_spec.py` 改了要重新產生地圖）：
  - [ ] **LiDAR 裝在哪、朝哪**（`tel_nav_bringup/config/lidar_mount.yaml`）：`x`、`y`（LiDAR 轉軸中心離車中心往前、往左幾 m；現在 0、0）；`z`（掃描平面離地，現在 0.03，跟計畫書的例子一樣；改了要同步改 `field_spec.py` 的 `SCAN_HEIGHT`，pytest 會比對）；`yaw`（laser 的 +x 跟車頭的夾角。sllidar 的 laser +x 是 C1 本體 180° 的方向，跟規格書上 0° 相反：本體 0° 朝車尾填 0、朝車頭填 3.14159）。量法：x、y、z 用尺量；yaw 先照怎麼裝填，再校正：車子貼齊右邊的牆（保險桿貼牆、車頭朝 +x），Foxglove（`ws://10.69.98.11:8765`，Pi 上開 foxglove_bridge）看 `/scan_filtered`、fixed frame 選 `base_link`，牆要跟 x 軸平行、在 y = −（車中心到牆的距離）；歪了就調 `yaw`（每 0.01 rad，4 m 外差 4 cm）。或把車擺在起始框（`FieldConstants.rightStartPose`），看 `/amcl_pose` 跟起點差多少
  - [ ] **LiDAR 正著裝還是倒著裝**：計畫書寫「底盤下方中央」。倒過來吊在底盤下面的話，`config/sllidar_c1.yaml` 改 `inverted: true`（掃描左右相反；`lidar_mount.yaml` 的 `roll` 不要改）；`yaw` 照倒過來之後 laser +x 的方向填。測試：fake_scan 的參數 `inverted` 也要一起改
  - [ ] **掃描平面水平**：AMCL 是 2D，傾斜不會被修正；掃描平面離地 3 cm、傾斜 1° 時 1.7 m 外就打到地板（計畫書）。實車開一圈，Foxglove 看 `/scan_filtered` 有沒有假的牆（地上一圈弧線）
  - [ ] **車身、模組的濾波框**（`config/laser_filters.yaml`，數值照 TEL-RIO `DriveConstants` ★）：`body` 的 ±0.26（車框外緣 `halfFrameLength`／`halfFrameWidth` 0.25 m＋1 cm）；四個 `module_*` 框（模組中心 ±0.1875 m、框 ±0.075 m，在車框裡面時 `body` 已經包含了，輪子凸出車框才要調）；`too_close` 的 0.10 m。車體尺寸定案後照改；實車原地轉一圈，看 `/scan_filtered` 車子周圍還有沒有點（有就是框太小）。「車身」用長方形不用圓：起始框的車中心離兩面牆只有 0.30 m，用半對角線 0.35 m 當半徑會把最近的牆濾掉
  - [ ] **場地**（`tel_nav_bringup/tel_nav_bringup/field_spec.py`，改完重新產生地圖）：到駁二現場量
    - 跟 `FieldConstants.java` 一樣、兩邊要一起改的：`BOARD_DISTANCE`（九宮格板底邊離紅線 2.50 m）、`BOARD_TILT_DEG`（85°）、`START_POSES`（起始框的車中心 (0.30, 0.30)、(0.30, 3.70)）；作業區 5 × 4 m
    - 只有地圖用的：`SIDE_WALL_X`（左右 50 cm 木板牆從 x 多少到多少，現在 0～5 m，有沒有延伸到九宮格板、中間有沒有缺口）；`OPERATOR_WALL`、`OPERATOR_WALL_GAPS`（操作區那側 x = 0 的隔板和門板是不是整面、有縫或門開著的 y 範圍）；`BOARD_DEPTH`（九宮格板或底座在掃描高度的厚度 0.05 m）；`TRUSS_POSTS`（Truss 柱在掃描高度的外框，現在假設板子兩邊各一根 10 cm 方柱，完全是猜的）；`WALL_THICKNESS`（0.02 m，只往外畫、不影響 AMCL）；`EXTRA_BOXES`（其他固定的東西，例如計分台的腳）。對手、球不要畫
    - 現場開一圈錄 rosbag，Foxglove 把 `/scan_filtered` 疊在 `/map` 上看對不對得上（計畫書：SLAM 只在練習時拿來核對地圖）
  - [ ] **AMCL 參數**（`config/amcl.yaml`）：`alpha1`～`alpha5`（里程計雜訊，現在 0.1，預設 0.2）、`sigma_hit`（0.05，預設 0.2：合成掃描上 0.1 時停著誤差 3.4 cm、0.05 時 0.9 cm；地圖跟現場差很多時太小會配不上）、`laser_max_range`（8.5 m）、`initial_pose`（= `rightStartPose`，pytest 會比對；開賽時 roboRIO 送 `/rio/initial_pose` 蓋掉）。實車錄 rosbag 回放調
  - [ ] **用真的 LiDAR 再確認時間戳**：scan_stamp 每 30 秒 INFO 一行（幾 Hz、時間戳平均往後移多少、一圈幾 ms、「處理來不及」幾次）：一圈要約 100 ms、往後移約 47 ms、處理來不及 0 次。sllidar 的 `scan_time` 如果一直接近 0，代表 grab 的時候這一圈早就收完了，時間戳的算法要重看
- [ ] 車上的網路交換器、這片的降壓模組（5 V 4 A 以上，電池掉到 7 V 仍能穩定輸出）
- [x] TEL-RIO 改好兩片 Pi 各自的 heartbeat 和備援（10/29，ORANGE_PI_NT.md 也更新了）
- [x] 視覺 Pi（TEL-PI 的 `vision_bridge`）也有「ORANGE_PI_NT.md 裡最容易出錯的幾條」最後那段 ntcore 的問題（11/01 TEL-PI 改好、在視覺 Pi 上驗證過，見 `../TEL-PI/HANDOFF.md`「進度」）：publisher 沒設 `periodic`（`/pi/vision/aim` 跟 heartbeat 的 flush 撞在一起時晚約 100–160 ms）；`/pi/vision/designated` 沒有 `keepDuplicates`（只有 roboRIO 重開、視覺 Pi 沒重開時：斷線前送過 2、斷線時送 −1，重開後又判斷出 2 的話送不出去，roboRIO 讀到 −1、不射 TEL）
- [x] 第 3 部分：AMCL 的 `/amcl_pose` 時間戳是一圈掃描的開始、中間還是結束（nav_bridge 直接用 header.stamp）；AMCL 要在根 namespace（服務 `/request_nomotion_update`、訂閱 `/initialpose`，Pi 上的 libamcl_core.so 確認過是這兩個名稱）
  - 11/10：`/amcl_pose` 的 header.stamp = 那一圈 `/scan_filtered` 的時間戳 = **一圈的中間**。sllidar 蓋的是一圈的開始，scan_stamp 改成中間（見「時間」），nav_bridge 照樣直接用 header.stamp。合成掃描量到的偏差 +4～+7 ms（不改是 +47 ms）
  - AMCL、map_server、lifecycle_manager 都在根 namespace（`nav.launch.py` 沒有設 namespace）：AMCL 提供 `/request_nomotion_update`、訂閱 `/initialpose`、`/scan_filtered`、`/map`，發 `/amcl_pose`、TF map → odom。amcl_test.sh 實測 nav_bridge 叫得到（AIM／SHOOT 停著時 AMCL 照樣 10 Hz 更新），`/initialpose` 有用（擺歪 5 cm 的起點 1.2 s 內收斂）
- [x] 第 3 部分留下的：**停著時 AMCL 的粒子會縮在一起**。nomotion 更新沒有加里程計雜訊，一直重新取樣，粒子縮成幾個點：停下來那一刻的誤差就一直留著，σ 卻縮到 1 cm 以下。roboRIO 的 LidarPoseGate 靜止時累積平均，假設每筆是獨立的，平均不掉這個偏差。
  - 11/10 做好：AIM 一開始，nav_bridge 用最近的 `/amcl_pose`（1 s 內、時間戳照它的）＋σ 3 cm、0.02 rad 發一次 `/initialpose`，讓粒子重新散開，接下來 10 Hz 的 nomotion 會收到掃描最符合的地方（nav_bridge 參數 `respread_phases`（預設 `AIM`；空字串 = 不做）、`respread_sigma_xy`、`respread_sigma_theta`；判斷在 `convert.py` 的 `respread_due`）。射完一顆回到 AIM 也會再散開一次。log：「AIM 開始：AMCL 的粒子重新散開（…）」，30 秒統計多了「重新散開 N 次」
  - amcl_test.sh 停著的誤差（中位數／最大）：2 m/s 0.9／3.0 → 0.8／2.6 cm；3 m/s 2.5／4.2 → 1.0／2.0 cm；`--no-restamp`（停下來時偏最多的）4.4／6.7 → 1.7／2.3 cm。散開後要 1–3 秒才慢慢收斂（不是馬上）；σ 改大可能收得快一點但一開始比較亂，實車再調
  - `e2e_test.sh` 的 fake_nav2 多檢查一項：重新散開的次數 = AIM 開始的次數、位姿是假 AMCL 的、σ 0.03／0.02、多舊 50–300 ms（11/10 PASS，4 次）
- [x] 第 3 部分留下的：**AMCL 比賽中當掉重開會回到起始框**（`amcl.yaml` 的 `initial_pose`）。roboRIO 的 LidarPoseGate 會當成大跳動擋掉，但錯得很一致的話連續 20 筆（剛撞過 5 筆）就會接受。這片 Pi 斷電重開機也一樣
  - 11/10 做好，三個部分：
    1. **nav_bridge**（`tel_nav_bridge/amcl_watch.py`，判斷寫成純 Python）：每 0.5 s 問 `/amcl/get_state`。AMCL 剛變成 active 時，比賽中先不送 `/amcl_pose`；等 AMCL 跟上（送出 0.25 s 內的 `/amcl_pose`，或停著 2 s）、這場開始超過 1 s，就用 roboRIO 的 `/rio/pose`（0.5 s 內的，用 `/rio/odom` 推到最新的時間）發 `/initialpose`，σ = 5 cm、0.05 rad，再加上「速度 × 50 ms」；之後 AMCL 跟 `/rio/pose`（推到同一個時間）連續 3 筆差 15 cm、5° 以內才開始送，5 s 還對不上就照常送（交給 LidarPoseGate）。開賽前開好的話等 `/rio/initial_pose`；不在比賽中照常送。nav_bridge 參數：`amcl_node`、`reset_from_rio_pose`、`rio_pose_sigma_xy`、`rio_pose_sigma_theta`；`nt_link.py` 多訂閱 `/rio/pose`（只要最新一筆，periodic 0.02）
    2. **等 AMCL 跟上才重設**：第一版一看到 AMCL 開好就重設，結果剛開好的 AMCL 收 TF 落後約 0.44 s，排隊的舊掃描在重設之後才處理，AMCL 把重設的位姿當成那張舊掃描的時間：車子在動時偏了 40 cm、19°，而且還送出去了
    3. **lifecycle_watchdog**（`tel_nav_bringup/lifecycle_watch.py`）取代 lifecycle_manager 的 bond：用 bond 的話，AMCL 當掉後 launch 2 s 就把它重開，manager 4 s 後才發現，接著對 AMCL 送 deactivate；Nav2 1.3.13 的 `change_state` 沒有逾時，這個請求送到死掉的舊 AMCL 或還沒 configure 的新 AMCL 時，manager 就一直等，AMCL 再也起不來（試 6 次卡 2 次，manager 自己連 SIGTERM 都關不掉）。現在 `amcl.yaml` 的 `bond_timeout: 0.0`（manager 只負責開機時啟動）；watchdog 每 0.5 s 問 map_server、amcl 的狀態（get_state 逾時 1 s），unconfigured 超過 3 s 就 configure、成功後馬上 activate（每個呼叫逾時 5 s，失敗等一下再試），照 map_server → amcl 的順序
  - amcl_test.sh `--kill-amcl`（SIGKILL）在 9.5 s（射完開始繞圈）、12.5 s（邊開邊轉）、16.5 s（回來時停在射擊點）都 PASS：AMCL 當掉後 10.5–13.2 s 位姿回來（launch 重開 2 s＋新程式起來約 2 s＋watchdog 等 3 s＋nav_bridge 等跟上、確認），重開後送出的位姿最大誤差 4.6–7.8 cm。這段時間 roboRIO 只用里程計
  - 還沒測：map_server 當掉（watchdog 一樣會重新啟動它；AMCL 已經有地圖，不受影響）；這片 Pi 整個斷電重開（同一套流程，比賽中開機 AMCL 先在起始框，nav_bridge 看到比賽中會重設）
- [ ] sllidar 的角度標示有一點偏：`angle_compensate: true` 時一圈放進 720 格、每格 0.5°，但 `/scan` 標的間隔是 2π/719（0.5007°），兩端最多差約 ±0.25°（中間 0），4 m 外約 ±1.7 cm。對稱的場地上 AMCL 平均起來影響很小，只記下來；要更準的話改 sllidar 的 `angle_compensate: false`（每個點用自己的角度）再測
- [x] 第 4 部分要知道的（第 3 部分做的）（11/10 第 4 部分照做了：global costmap 用 static layer，跟地圖一樣 2 cm，Theta\* 規劃 60–120 ms 內有第一個指令，不用另外設解析度；紅線用 KeepoutFilter，遮罩 `keepout_mask.py` 從 `field_spec.py`＋`nav_spec.py` 產生；兩個 costmap 都用 `/scan_filtered`；Nav2 的 6 個 lifecycle 節點用 lifecycle_manager_navigation（`bond_timeout: 0.0`）開，watchdog 看著）：地圖是 2 cm／格，Nav2 的 global costmap 用 static layer 時會變成 2 cm（431 × 252 格；Theta\* 慢的話 global costmap 另外設解析度）；紅線沒有畫在地圖上，車子不能越過紅線（保險桿也不行）要另外做 keepout（例如 nav2 的 KeepoutFilter，遮罩可以照 `field_map.py` 一樣從 `field_spec.py` 產生）；LiDAR 掃描用 `/scan_filtered`（時間戳是一圈中間，車身、模組已經濾掉）；Nav2 的節點也用 lifecycle_manager 開的話 `bond_timeout: 0.0`，當掉重開交給 lifecycle_watchdog（launch 的 `node_names` 加上 Nav2 的節點，照啟動順序），不然會跟第 3 部分遇到的一樣卡死（見上面 AMCL 重開那一項）
- [x] 第 4 部分：Nav2 最後送速度指令的 topic 和型別（velocity_smoother 的輸出；Jazzy 預設 Twist），不是 `/cmd_vel`、或改成 TwistStamped 的話設 nav_bridge 的 `cmd_vel_topic`、`cmd_vel_stamped`。nav_bridge 只轉送「現在的目標、Nav2 接受了、還沒失敗」時的指令
  - 11/10：velocity_smoother 發 `/cmd_vel`、Twist（launch 把 `cmd_vel_smoothed` 改名成 `cmd_vel`、controller 的 `cmd_vel` 改名成 `cmd_vel_nav`；兩個都 `enable_stamped_cmd_vel: false`），跟 nav_bridge 的預設一樣，nav_bridge 不用改。`test_nav2_config.py` 檢查這條路對得上。nav2_test.sh 量到：速度指令經 nav_bridge 送出、間隔中位數 20 ms（50 Hz）、roboRIO 收到時 0–39 ms 前、編號都對、取消後 0.3 s 沒有舊編號的指令
- [ ] **第 4 部分的 ★ 範例值**（11/10 先用範例值寫好、用合成掃描測過；改 `config/nav2.yaml` 傳到 Pi、重新啟動服務就好（`--symlink-install`），改 `nav_spec.py` 要重新產生遮罩、`test_nav2_config.py` 會比對 TEL-RIO）：
  - [ ] **速度、加速度**（`config/nav2.yaml`，開頭寫了要改哪 5 個地方）：MPPI 的 `vx_max`／`vy_max` 1.5、`wz_max` 3.0、`ax_max`／`ay_max` 3.0；velocity_smoother 的 `max_velocity`、`max_accel` 跟著改（pytest 會檢查一致、y 不是 0、不超過 roboRIO 的 `AutoConstants.navMaxLinearSpeed`）。實車照計畫書「分段往上調」1.5 → 2.0 → 2.5 → 3.0，每段記錄到點誤差、有沒有衝過頭、nav2_test.sh 那行「趕不上 20 Hz 的次數」；速度調到 2 m/s 以上時 local costmap 的 `width`／`height` 也要加大（pytest 會檢查包得住 MPPI 2.8 s 的預測）
  - [ ] **MPPI 實際開不到 vx_max**：合成掃描上最快約 1.2 m/s（起始框 → 中間 5.6 s），經過對手附近降到約 0.85 m/s，最後 1 m 慢慢收（0.8 → 0.1 m/s 花約 1.5 s）。原因之一：Theta\* 的路徑點每 2 cm 一個（跟 costmap 一樣），Nav2 的預設值是照 5 cm、0.5 m/s 訂的，所以已經把 PathFollowCritic 的 `offset_from_furthest` 5 → 25、PathAlignCritic 20 → 50、`vx_std`／`vy_std` 0.2 → 0.4、`wz_std` 0.4 → 0.6（最快從 0.66 → 1.26 m/s）；把 GoalCritic、PathFollowCritic 的 `threshold_to_consider` 1.4 → 1.0 試過沒有差，改回 1.4。實車再調（例如 CostCritic 的 `cost_weight`、`temperature`）；roboRIO 離射擊點 0.3 m 就接手，最後那段慢影響不大
  - [ ] **離對手多近**：膨脹半徑照 OpponentGuard（0.554 m），但 MPPI 為了快會切進膨脹區：nav2_test.sh 的「繞過對手」車框離對手最近 7.6–20 cm（測 6 次）。roboRIO 的 OpponentGuard 下半場還會再限速；要離遠一點就加大 CostCritic 的 `cost_weight`（3.81）或降低 inflation 的 `cost_scaling_factor`（5.0，越小代價掉得越慢）
  - [ ] **到點的車頭角容許** `yaw_goal_tolerance` 0.35 rad（20°）：最後的車頭角由 roboRIO 的 PID 收，這裡鬆一點。GoalAngleCritic `threshold_to_consider` 10 m（整段都轉向目標的車頭角，計畫書「邊開邊轉」）
  - [ ] **卡住多久算失敗**（progress_checker）：5 s 內沒移動 0.25 m → 失敗、roboRIO 走直線（原本 3 s、0.3 m，MPPI 最後一段 0.1 m/s 慢慢收時被當成卡住，11/10 改的；Nav2 預設 10 s、0.5 m）
  - [ ] **重新規劃的頻率**：行為樹每 0.5 s 重新規劃（`navigate_tel.xml` 的 `PathExpiringTimer seconds`），新目標、路徑被擋住時馬上規劃。planner_server 約 13% 一個核心
  - [ ] **紅線 keepout 的邊界** `nav_spec.KEEPOUT_MARGIN` 0.05 m：車中心不能超過 x = 4.596（紅線 − 半對角線 0.354 − 0.05），車頭朝哪都不會壓線。射擊點 x = 4.55 離邊界只有 4.6 cm，加大前先確認不會蓋到射擊點（pytest 會檢查）；車子已經在 keepout 裡時 keepout 的代價降成 200（`lethal_override_cost`），規劃得出去。nav2_test.sh 量到車框離紅線最近 37–46 cm
  - [ ] **球要不要繞**：costmap 用 `/scan_filtered`，地上的球（掃描平面 3 cm 高看得到）也會被當成障礙物、一樣膨脹 0.554 m，Nav2 會繞開球，球太多時可能規劃不出路。要不理球的話：第 5 部分可以另外發一份去掉小群（球）的掃描給 costmap。要決定
    - **11/11 第 5 部分做好開關，還沒決定**：launch 參數 `avoid_balls`（改 `scripts/start_nav.sh` 或服務的 launch 參數）。**true（預設，跟現在一樣）**：costmap 標記用 scan_obstacles 的 `/scan_obstacles`，球也標成障礙物、膨脹 0.554 m，Nav2 會繞開；球多的時候路變窄、甚至規劃不出來（roboRIO 收到失敗走直線）；好處是不會撞到球、球不會被推到射擊點底下。**false**：opponent_tracker 發 `/scan_no_balls`（再扣掉「小群」：合併後最遠兩點 < 25 cm、而且沒有一段 ≥ 15 cm），costmap 改用它、scan_obstacles 不開；Nav2 直接壓過球（車子底盤離地夠高、球不會卡進輪子才行 ★）；兩三顆球靠在一起（「不確定」）還是會繞；對手的輪子如果被判斷成一顆一顆的小群也會被扣掉（只看得到輪子的對手停著時 costmap 看不到它，roboRIO 的 OpponentGuard 也不知道）。上半場也一樣會扣（opponent_tracker 上半場只發 `/scan_no_balls`、不追蹤）。實車看球多不多、底盤壓不壓得過去再決定。**11/12 起開關在 `config/nav_options.env` 的 `AVOID_BALLS`**（`start_nav.sh` 讀；改了「Pi：傳程式」→「Pi：重新啟動服務」，賽前檢查的「設定：」那一行會印現在的值）
  - [ ] **footprint**＝車框 0.5 × 0.5 m（`nav_spec.FOOTPRINT`，照 TEL-RIO `DriveConstants.halfFrameLength／Width` ★）。車體尺寸定案後改 TEL-RIO 和 `nav_spec.py`、`nav2.yaml` 兩個 costmap 的 `footprint`（pytest 會比對）
- [x] **規劃偶爾失敗：起點或終點被當成障礙物**（11/10，nav2_test.sh 跑了約 16 次；**11/11 全部找到原因、改好了：牆的雜訊（scan_obstacles）、車子自己的模組雜訊、開機時原樣轉送的掃描，之後 nav2_test.sh 9／9 PASS**，見「進度」第 4 項；下面是當時的紀錄）：起始框出發的第一段失敗 3 次（下面這一項）；另外 --kill 測試時看到兩次在場地中間：從 (4.06, 2.89) 出發「Either of the start or goal pose are an obstacle」、到左邊備用點 (3.55, 3.5)「Goal … was in lethal cost」（附近只有牆 0.5 m、球，不應該是障礙物，懷疑 obstacle_layer 留下了假的點：車子停著、AMCL 有誤差時掃到的牆或球的位置不對，之後沒有光束掃過去就清不掉）。roboRIO 收到失敗會走直線，不會撞，但第一段走直線就沒有避障。下一步：`nav2_test.sh --record` 錄到失敗的那一次，Foxglove 看 `/global_costmap/costmap` 那個位置是什麼；可以考慮行為樹規劃失敗時清一次 global costmap 再規劃一次（RecoveryNode＋ClearEntireCostmap；要注意清完到下一次更新前 costmap 是空的、keepout 的目標可能先規劃成功，要測過）、obstacle_layer 的 `obstacle_max_range` 縮短、或 roboRIO 失敗後重送一次（下面）
  - **11/10 查到原因**（診斷程式跟 nav2_test.sh 一起跑，每 2 s 看 global costmap 裡不該是 LETHAL 的格子；程式沒放進專案，做法：訂 `/global_costmap/costmap`＋`/global_costmap/costmap_updates` 自己拼出整張，找場地裡的 LETHAL 格子）：
    1. **牆邊的雜訊**：obstacle_layer 把 LiDAR 掃到的牆（雜訊＋AMCL 幾 cm 的誤差）標成 LETHAL，**最深伸進場地 9 cm**，牆邊 LETHAL 480–840 格。起始框的車中心 (0.30, 0.30) 離最近的 LETHAL 只剩 **23–27 cm**，比內切圓 25 cm 小時 Theta\* 就說起點是障礙物、規劃不出來（那次第一段剛好又失敗：當時 25.0 cm，AMCL 又把車估得靠牆 2 cm）。footprint_padding −0.02（內切圓 23 cm）也不夠
    2. **零星的假障礙物**：對手、球旁邊多幾格（雜訊），另外看到 (3.8, 3.2) 一格 LETHAL 停了約 70 s（附近沒有東西，原因沒查到）。起點、終點剛好在這種格子 0.25 m 內就會失敗（場地中間那兩次）
  - **11/10 照下面的建議改好了**（`map_points.py`、`scan_obstacles` 節點、nav2.yaml 的 `scan_mark`／`scan_clear`）：nav2_test.sh 5 次，**起始框 5 次都成功**（原本約 16 次 3 次失敗）。還剩第 2 種（零星的假障礙物）：5 次裡 1 次，車子離左邊備用點 10 cm 時每 0.5 s 的重新規劃說「start or goal pose are an obstacle」，整趟就失敗。下一步可以考慮：行為樹裡「已經有路徑時，重新規劃失敗不算失敗、照舊路徑走」（只有新目標規劃失敗才回報），要測過；或用 `costmap_probe.py`（共用筆記資料夾）查那一格是哪來的
  - 原本的建議（已經照做）：costmap 的 obstacle_layer 分成兩個 observation source：「只標記」用一份**扣掉地圖上的點**的掃描（例如 `/scan_obstacles`：離 `field.pgm` 的牆、板子、柱子 8–10 cm 內的點設成 NaN；牆本來就由 static_layer 畫，不用 LiDAR 再標一次），「只清除」照用 `/scan_filtered`（每道光束都清）。牆邊的雜訊就整個沒了，對手、球照樣標。扣掉地圖上的點跟第 5 部分對手偵測的第 1 步（「扣掉地圖上 10 cm 內的點」）是同一件事：第 5 部分的節點可以順便發這份掃描（numpy＋scipy 的 distance_transform，720 點 10 Hz 很輕）；先做的話寫成純 Python 模組＋小節點，pytest 測扣點的判斷，再用 nav2_test.sh 跑 10 次以上看起始框還會不會失敗（現在約 16 次 3 次）。零星的假障礙物（第 2 種）可以等改完再看還有沒有
- [x] **起始框太貼牆，Theta\* 偶爾規劃不出來**（11/10，nav2_test.sh 約 16 次裡 3 次；加了 scan_obstacles 之後 5／5，再之後 6 次裡又 1 次；**11/11 查到是車子自己的模組雜訊被標成障礙物（車子在起始框停著時一直累積）、開機時原樣轉送的掃描，改好之後 9／9 成功**，見上一項。下面三個做法先不用，實車起始框還是常失敗再考慮）：起始框的車中心 (0.30, 0.30)，車框離兩面牆只有 5 cm，膨脹的內切圓是 0.25 m。LiDAR 掃到的牆有雜訊（合成 2 cm、C1 實際約 1–3 cm），加上起點擺歪、AMCL 還沒收斂（車子不動時 AMCL 不更新），車中心離「障礙物」的格子不到 0.25 m 時 Theta\* 說「Could not generate path」→ 回報失敗 → roboRIO 第一段就走直線。也是同一個原因，local costmap 改用 map 座標系（odom 是斜的，5 cm 的格子斜切牆，MPPI 一開始就判定撞牆、完全不動）。可以做的（要決定）：(1) roboRIO 的起點擺離牆遠一點（`FieldConstants.rightStartPose`／`leftStartPose` ★，現場看起始框多大；改了這裡的 `field_spec.START_POSES`、`amcl.yaml` 的 `initial_pose` 一起改，pytest 會比對）；(2) **roboRIO 那邊**：Nav2 開賽第一段很快就回報失敗（< 0.5 s）時，隔 0.3 s 再送一次目標（車子開一點點、AMCL 收斂後通常就規劃得出來），再失敗才走直線；(3) 兩個 costmap 的 `footprint_padding` 改成負的（例如 −0.02，內切圓 0.23 m），代價是貼牆、貼對手的餘裕少 2 cm
- [ ] **車子自己的點：`map_points.SELF_MARGIN` ★ 0.06 m**（11/11；scan_obstacles 的參數 `self_margin`）：costmap 標記用的掃描再扣掉 base_link ±0.31 m（車框 ±0.25＋0.06）內的點。合成掃描的模組雜訊會落在 laser_filters 車框濾波（±0.26）外面一點點，被標成障礙物貼著 footprint、清不掉，造成起始框規劃失敗、MPPI 爬行（見「規劃偶爾失敗」）。實車：車子停著用真的 LiDAR 錄一圈（`record_bag.sh`），看 `/scan_filtered` 裡離車中心 0.26–0.40 m 的點（模組、線、保險桿的雜訊）有多遠再調；太大會看不到貼著車框的東西（對手貼到 6 cm 內時本來就太近了）。laser_filters 的車框濾波（±0.26）沒改，AMCL 照樣用得到貼近的牆
- [x] **lifecycle_watchdog 印每個節點「→ None」、nav_bridge 印「AMCL 不見了」**（**11/12 第 6 部分查到原因、改好了：systemd-logind 的 RemoveIPC**，見下面第二點開頭；11/11 查了，分成兩種）：
  - **controller_server「inactive → None」**（nav2_test.sh 15 次 6 次、沒有 roboRIO 的服務每次）：**查到、改好了**。它卡在 on_activate 等 TF（沒有 roboRIO 時一直等，設計如此），executor 在忙，get_state 沒回應。watchdog 現在也訂閱每個節點的 transition_event，問不到、而最後一筆說它正在轉換時記成那個狀態：服務的 log 變成「controller_server：None → activating」（沒有 roboRIO 時一直這樣，正常）
  - **11/12 查到原因：systemd-logind 的 `RemoveIPC=yes`（Ubuntu 預設）**。`ros2` 帳號最後一個登入（筆電的 ssh、VS Code 的 task）結束後 10 秒（`UserStopDelaySec`），logind 把 `ros2` 的共享記憶體（`/dev/shm`、System V IPC）全部刪掉；服務也是 `ros2` 跑的，Fast DDS 在本機用共享記憶體傳資料，被刪掉後全部節點互相找不到（連新開的 `ros2 node list --no-daemon` 都找不到），重開服務才好。11/12 實際看到：部署（ssh 重開服務）後最後一個 ssh 00:19:18 結束 → 00:19:28 `Stopped user@1003.service` → 00:19:32 watchdog 開始問不到、`/dev/shm` 只剩 2 個 fastrtps 檔。以前看到的「測試結束後開的服務、開了 13–22 s」都是這樣（測試的 ssh 結束後 10 秒）；重開機後沒人 ssh 就不會發生。**比賽時插筆電跑賽前檢查、拔掉，10 秒後就會斷**。改法（使用者 11/12 同意）：`systemd/90-tel-logind.conf`（`RemoveIPC=no`）由 install.sh 放到 `/etc/systemd/logind.conf.d/`，要重開機才生效；Pi 上 11/12 已經裝好、重開機。賽前檢查多一項「logind 的 RemoveIPC 關了」。**視覺 Pi 一樣是 `ros2` 跑服務：11/12 另一個工作階段在 TEL-PI 照做了**（`systemd/90-tel-logind.conf`、install.sh 第 7 步、賽前檢查的 `remove_ipc_check`，視覺 Pi 上 `b false`、重開機驗證過；見 `../TEL-PI/HANDOFF.md`「待確認」logind 的 RemoveIPC 那一項）
  - 以下是 11/11 的紀錄（原因當時還沒找到）：**全部節點一起「→ None」、之後一直沒恢復**（Pi 時間 11/01 11:21；重開機前測試結束後開的服務 3 次都有，約開了 13–22 s 時；19:35 把服務的節點全部 SIGKILL、重開服務後 +75 s 重現 1 次）：**原因還沒確定**。這時新開的程式找得到服務（探索正常），但 get_state 5 s 都沒回應；amcl 的主執行緒在 futex 無限等（executor 閒著＝請求根本沒送到），程式都還在，只能重開服務或重開機。懷疑是 Fast DDS 的共享記憶體（SHM、data sharing）在程式被殺掉之後留下的狀態（重開機會清掉 /dev/shm；重開機後還沒自然出現過），**沒有證實**：預設 2 輪、只用 UDP（`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`）3 輪，各看 120 s，兩邊都 0 次，重現率太低比不出來。比賽中沒有人會去殺程式，比較不會遇到；但萬一遇到，watchdog 看不到節點就不會救，nav_bridge 2 s 後停送 AMCL 位姿（roboRIO 只靠里程計）。**11/11 使用者決定選 (1)：先這樣，實車測試時注意 log 有沒有「連續 4 次問不到」**（出現的話記下時間、當時做了什麼，`sudo systemctl restart tel-nav.service` 恢復，再考慮 (2)）。當時的選項：(1) 先這樣，實車測試時注意 log 有沒有「連續 4 次問不到」；(2) 花時間做長時間比較（共用筆記資料夾的 `repro_ab.sh`，改成每邊 8 輪以上），比得出差別再改 `config/ros.env` 加 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`（全部本機通訊改走 UDP，CPU 會多一點，要重跑 e2e 的延遲）
  - **防誤判（改好了）**：watchdog 和 nav_bridge 都要**連續 4 次**（約 2 s）問不到才算不見了；watchdog 問不到時不動作（正在 activate 的節點看起來還是 inactive，送 activate 就是 11/10 跟 lifecycle_manager 搶的情況）；nav_bridge 的 AmclWatch **只有「中間看到 AMCL 不是 active」（重開的 AMCL 一定先回答 unconfigured，watchdog 等 3 s 才 configure）或「/amcl_pose 發布者的 GID 換了」（新的程式）才算重開**，不然只是「AMCL 又問得到了」，照常送、不重設。amcl_test.sh `--kill-amcl 12.5` 確認真的重開時照樣重設：10.5 s 後位姿回來，最大誤差 6.5 cm
- [x] **Nav2 的節點被 SIGKILL 後救得回來**（11/10 查清楚了）：一開始以為新開的程式收不到 /tf（懷疑 Fast DDS 的共享記憶體），其實是測試的問題：kill 之後剩下的目標很快都失敗、腳本跑完、假的 roboRIO 結束，`/rio/odom` 停了，TF 當然就沒了，重開的 controller_server 一直等 TF。改成 `nav2_test.sh --kill 節點`（假的 roboRIO 照樣送 `/rio/odom`，等節點重新 active 再跑後面的）之後：controller_server、planner_server、velocity_smoother、bt_navigator 各 SIGKILL 一次，**8–14 s 後重新 active**（launch 重開 2 s＋watchdog 等 3 s＋configure、activate），之後的開車照常（有 NG 的都是下面「規劃偶爾失敗」那一項，跟 kill 無關）。被 kill 的那一次：controller、planner、velocity_smoother 當掉 → Nav2 回報失敗或沒有新指令 → roboRIO 走直線；bt_navigator 當掉時 controller 會繼續照舊路徑開到終點附近才停（沒有結果回報，roboRIO 看 0.2 s 沒新指令走直線或在 0.3 m 內接手）
  - 順便找到、改好的：**controller 當掉時 velocity_smoother 會一直重發最後的速度**（`velocity_timeout` 預設 1.0 s，每一筆時間都是新的，roboRIO 當成新指令照開）：--kill controller_server 時車子 1.5 m/s 盲開撞上對手。改成 0.2 s（= roboRIO 的 navCommandTimeoutSec，pytest 會檢查不能更大），重測車子 0.6 s 內停下來、沒撞到
  - 還沒測：AMCL 以外的定位節點（map_server）、filter_mask_server、costmap_filter_info_server 被 SIGKILL；nav_bridge 被 SIGKILL（e2e_test.sh 測的是 SIGINT）
- [x] lifecycle_watchdog 跟 lifecycle_manager 開機時搶著 activate（11/10 第 4 部分遇過、改好）：Nav2 開機時 manager 先 configure 全部、再照順序 activate；planner_server 等 TF 時後面的 velocity_smoother 早就 inactive 超過 3 s，planner 一好 watchdog 就搶著 activate 它，manager 接著 activate 同一個失敗、整個開機中止。改成「前面的節點全部 active 之後，下一個從那一刻起再等 grace_sec」（`lifecycle_watch.py`，`test_lifecycle_watch.py` 多 2 個測試）
- [x] 第 5 部分：`/tel/opponents` 的格式照 nav_bridge.py 開頭的約定（std_msgs/Float64MultiArray，第一個數是掃描的 ROS 時間戳）。11/11 照做了（`tracker.flatten`，`test_tracker.py` 用 nav_bridge 的 `split_opponents` 解回來比對）；時間戳是一圈中間（`/scan_filtered` 的），位置是那個時間的（α-β 更新後的）
- [ ] nav_bridge 平均約 20% 一個核心（e2e 量的：100 Hz 的 `/odom`＋TF 是 Python 發的）。第 3、4 部分 AMCL、Nav2 一起跑時再看一次，太高的話 `/rio/odom` 改成兩筆一起發
  - 11/10 第 3 部分 amcl_test.sh 量的（一個核心的百分比，約 30 秒平均）：nav_bridge 37–39%、amcl 3%、scan_filter（laser_filters）3–6%、scan_stamp 3%、map_server 0%（測試用的 fake_scan 24–30%，比賽時沒有）。nav_bridge 比 e2e 時高，第 4 部分 Nav2 加進來後再量一次
  - 11/11 第 5 部分 opponents_test.sh 量的（從節點開起來到測試結束約 46 秒，下半場約 34 s 在追蹤；Nav2 開著不送目標；`/proc/<pid>/stat`，一個核心的百分比）：**nav_bridge 41–46%**、**opponent_tracker 26%**（處理掃描每圈 4.6–4.9 ms，約 5%；其他是 Python 的 TF listener，上半場不處理掃描也差不多）、scan_obstacles 20–21%、planner_server 13–16%、controller_server 12%、scan_filter 10%、amcl 7%、bt_navigator 7%、scan_stamp 6%、lifecycle_watchdog 5%、velocity_smoother 3%（測試用的 fake_scan 28%）；load 1.5–2.5、溫度 44 °C。nav_bridge 跟第 4 部分差不多（對手 10 Hz 多一點點），還是最吃 CPU 的單一節點，但離一個核心還很遠，先不改（之前的建議照舊：太高的話 `/rio/odom` 兩筆一起發）。全部加起來約 1.8 個核心（8 核心）
  - 11/10 第 4 部分 nav2_test.sh 量的（Nav2 開好之後到測試結束約 35 秒，車子照 Nav2 開、一直在送目標）：**nav_bridge 43%**、controller_server（MPPI，batch 1000、20 Hz）28%、planner_server（Theta\*，每 0.5 s）13%、bt_navigator 13%、scan_filter 7%、amcl 6%、velocity_smoother 4%、scan_stamp 3%、lifecycle_watchdog 2%、map_server／filter_mask_server／costmap_filter_info_server 各 1%、兩個 lifecycle_manager 各 0.3%（測試用的 fake_scan 34%）；整片 Pi 166–171%（8 核心最多 800%），溫度 43–45 °C、沒有降頻，controller_server 趕不上 20 Hz 0 次。nav_bridge 還是最吃 CPU 的單一節點（100 Hz 的 `/odom`＋TF、50 Hz 的速度指令都是 Python），但離一個核心還很遠，先不改；amcl_test.sh（Nav2 開著不送目標）nav_bridge 37%。還有很多空間：MPPI 可以考慮加大 batch_size 或提高頻率（model_dt 跟著改）
- [ ] **偶爾一次約 300 ms 的停頓**（11/10 amcl_test.sh 跑了十幾次，看到 1 次）：路線剛開始時連續三筆 `/pi/lidar/pose` 一起到（388／288／188 ms 前），像是 scan_stamp（Python）、laser_filters、AMCL 或 nav_bridge 其中之一停了約 300 ms，把三圈掃描一起放出來。roboRIO 超過 250 ms 的本來就不收，影響是少 3 筆。接上真的 LiDAR 後看 scan_stamp 的 30 秒統計和 `/scan_filtered` 的間隔；常發生的話 scan_stamp 改成 C++ 或併進別的節點
- [x] **11/10 測試時定位避障 Pi 突然重開機**：amcl_test.sh 跑完約 30 秒後 log 直接斷掉（沒有關機訊息），同一時間視覺 Pi 也連不到。使用者確認是不小心拔掉電源，不是程式的問題；重開後 `tel-nav.service` 自己起來、測試照常 PASS（剛好驗證了斷電重開後服務會自己恢復）
- [ ] **第 5 部分的 ★ 範例值**（11/11 先用範例值寫好、用合成掃描測過；全部在 `tel_opponents/tel_opponents/opponent_spec.py`，改了傳到 Pi、重新啟動服務就好（`--symlink-install`，不用重新編譯）；opponent_tracker 的同名小寫 ROS 參數也可以蓋掉一部分，練習時方便）。改完跑 300 次模擬、`opponents_test.sh`：
  - [ ] **對手長什麼樣子**（到駁二看對手的車，或問主辦單位的規格）：`OPPONENT_HALF_WIDTH` 0.25（半寬；中心從最近那一面往後推 0.25～0.35 m）、`MAX_DIAMETER` 0.9（合併後最大）、`OPPONENT_HALF_DIAGONAL`（= TEL-RIO OpponentGuard 的 0.35）。**掃描平面（離地 3 cm）看得到對手的什麼**：有保險桿、車身一整面（有一段 ≥ `BIG_PART` 15 cm → 馬上確定是對手）；還是只看得到輪子（每段都小 →「不確定」，要看到它在動才送，停著的時候分不出是不是幾顆球；Nav2 的 costmap 照樣會繞開它）。只看得到輪子的話考慮把 `BIG_PART` 調小（代價：兩顆球貼在一起更容易被當成對手）
  - [ ] **球**：大小 ★ 7 cm（`opponent_sim.BALL_SIZE`，只有模擬用）；`MIN_DIAMETER` 0.25（都是小段的群，最遠兩點比這個小的是球）、`BIG_PART` 0.15。實車錄 rosbag（`record_bag.sh`），看 `/tel/opponent_detections` 裡球、對手各是什麼樣子
  - [ ] **量測雜訊** `SIGMA_MEAS` 0.07（計畫書）：讓對手（或一個 0.5 m 的箱子）停著，錄 rosbag，算 `/tel/opponent_detections` 中心座標的標準差。計畫書：接近 10 cm 時改用 0.40／0.20 m/s、視窗 1.3 s（`MOVING_ON`／`MOVING_OFF`／`MOVING_WINDOW`）
  - [ ] **場上有幾台對手** `MAX_OPPONENTS` 4、`REPLACE_MISSING_SEC` 0.5：下半場應該只有一台對手。新的對手確認時，0.5 s 沒看到的舊的會被刪掉（不留鬼影）；真的有兩台、其中一台被擋住時剛好有新的出現，被擋住的會先被刪掉
  - [ ] **看不到時留多久** `LOST_VISIBLE_SEC` 0.3／`LOST_OCCLUDED_SEC` 2／`LOST_BLIND_SEC` 5、`GATE` 0.8、`GATE_GROWTH` 2 m/s、`AMBIGUOUS_GATE` 0.3（＋速度 × 0.3 s）、`CONFIRM_HITS` 3
  - [ ] **ROI**：作業區 5 × 4 m、紅線外多 0.10 m（對手的保險桿可能稍微超過紅線）；九宮格板前面的球、牆外的人不算
- [ ] **LiDAR 的死角**（第 5 部分 11/11 發現的）：LiDAR 在車子中間時，四個模組在掃描裡各擋住約 15–20°（合成掃描的模組 8 × 8 cm、在 ±0.19 m），300 次模擬裡對手有約 15% 的時間整台在死角裡看不到（opponent_tracker 用預測、停住的位置繼續送最多 5 s，這時誤差中位數約 30 cm），一半在死角裡時中心誤差也比較大。**AMCL 也少了這些方向的牆**。實車：車子停著錄一圈，看 `/scan_filtered` 哪些角度是 NaN（就是死角），量好之後考慮 LiDAR 往下移（低於模組、或從底盤中間的洞看出去）、或改位置讓死角少一點；`laser_filters.yaml` 的模組框也是照這個
- [ ] **300 次模擬比計畫書差的幾項**（11/11，`sim.py` 開頭有完整數字；計畫書的預期：位置 7–12 cm、停著誤判約 1/300、開始動約 0.6 s、停下約 1 s、約 1% 有不到 1 秒的假目標）：位置誤差中位數 5.4–5.9 cm、開始動 0.63 s、停下 0.62 s 判斷出來，跟計畫書一樣或更好；但**停著被當成在動 6–9／300**、**假目標 13–29／300 次**（兩顆球幾乎貼在一起、雜訊下分不開看起來像一面車身約 3%；對手從死角出來、追丟了離真實位置 0.8 m 以上；最長 8 s）、**編號換掉 20–24／300**、**95% 的位置誤差約 21 cm**（一半在死角、被球擋住一部分）。模擬的場面比計畫書難（隨機 2–6 顆球、模組的死角、只看得到輪子的對手），實車的球、死角、對手長什麼樣子知道之後再看要不要改。roboRIO 的影響：假目標 → OpponentGuard 多減速、射擊點可能被當成佔住改去備用點；不會撞到東西
- [x] **roboRIO 那邊要配合改的（第 5 部分 11/11，這裡沒有改 TEL-RIO）**：**11/11 TEL-RIO 已改好（1、2 都照建議）**，Pi 這邊不用改；還沒跟真的 roboRIO 對接（見下面最後一項）
  - TEL-RIO 改了什麼：`OpponentGuard.Opponent` 多了擷取時間，`position(現在)`／`predicted(現在, dt)` 用 `x + vx × (現在 − 擷取時間 + dt)`（「現在」是 roboRIO 的 `Timer.getTimestamp()`，跟 NT server 時間同一個時鐘；最多補 0.5 s、擷取時間在未來就不補）；`Perception.isOpponentDataFresh()`＝Pi 在線而且 `/pi/opponents` 0.5 s 內有變，不是的話下半場自動開往射擊點降到 1 m/s、儀表板跳警示（disable 時也會跳）。**所以下半場沒有對手時也要每圈送 `[擷取時間]`**（現在就是這樣），不然 roboRIO 會當成資料停了。對接時看 roboRIO 的 `Perception/OpponentsLatencySec`（應該約 0.1 s）、`Perception/OpponentDataFresh`
  - TEL-RIO 的測試：`./gradlew test`（`OpponentGuardTest`：延遲 100 ms、2 m/s 差 20 cm 等 8 個；`PerceptionOpponentsTest` 5 個）都過；`simulateMatch` 情境 1–10 跟改之前逐位元相同，新的情境 12（下半場開車途中對手追蹤當掉、Pi 在線）6 項檢查都過（1.44 s 判斷資料停了，之後最快 1.00 m/s）。細節在 TEL-RIO 的 README「對手」「失效時的備援」、ORANGE_PI_NT.md 的 `/pi/opponents`
  1. **延遲沒有補償**：`Perception` 只把 `/pi/opponents` 的位置拿來用，沒看第一個數（擷取時間）。opponents_test.sh 量到 roboRIO 收到時已經是約 100 ms 前（一圈中間 → 收完半圈 50 ms → 處理、nav_bridge、NT），再加上 roboRIO 自己的迴圈。對手 2 m/s 時差 20–25 cm。建議 `OpponentGuard` 的 `position()`／`predicted(dt)` 改成用 `x + vx × (現在 − 擷取時間 + dt)`（擷取時間是 NT server 時間，roboRIO 就是 server，直接跟 `Timer.getFPGATimestamp()` 那一類的 NT 時間比）
  2. **定位避障 Pi 在線、但 `/pi/opponents` 停了**（opponent_tracker 當掉、launch 2 s 後重開，或 TF 斷了）：`getOpponents()` 回傳空的，跟「沒有對手」一樣，OpponentGuard 不限速。建議下半場這種情況也用 `AutoConstants.noOpponentDataMaxSpeed`（1 m/s），跟 Pi 離線一樣
  3. `moving` 旗標 roboRIO 只記 log、沒有用來決定（避障看預測位置，照計畫書），不用改
- [ ] **筆電 ↔ 這片 Pi 的網路線一直斷**（11/11 傳程式時遇到；同一天在軟體這邊查過，見下面）：筆電傳資料給 Pi（scp、ssh 送 ≥ 約 20 KB）時，Pi 的 `end1` 馬上 `Link is Down`、2 s 後恢復（前一次開機 23 次，全部在筆電送資料的時候；Pi 傳給筆電 3 MB 沒事；Pi 重開機之後 100 KB 照樣斷）。這次用「4 KB 一塊、一塊一個 ssh、失敗重傳，最後比對 SHA-256」傳過去（共用筆記資料夾的 `push.py`），測試在 Pi 上用 `setsid nohup` 跑、跑完再拿結果；傳完比對過 Pi 上 88 個檔跟筆電完全一樣
  - **11/11 軟體這邊查到的**（都是只讀，沒有改任何設定）：
    - 我們的程式沒問題：Pi 上 88 個檔跟筆電一樣、`tel-nav.service` active（重開次數 0）、節點都在、15 分鐘內沒有錯誤（除了沒接 LiDAR 的 sllidar）
    - **Pi 那邊的網路設定沒問題**：EEE（省電乙太網路）是關的（`ethtool --show-eee end1`：disabled；之前懷疑 EEE 是錯的）、flow control 關、收送錯誤 0、CRC 錯誤 0；斷線時核心沒有任何 stmmac 錯誤（沒有 TX timeout、沒有重設），NetworkManager 只看到「線斷了、又接上」、IP 不變。Pi 跟筆電是一條線直接接（Pi 看到的對方是筆電網卡的 MAC `00:e0:4c:6d:61:ff`），中間沒有交換器
    - **筆電那邊最可疑**：「乙太網路 6」是 Realtek RTL8153（`USB\VID_0BDA&PID_8153`），接在一個 USB 集線器（VIA VL817，`USB\VID_2109&PID_0817`）後面，**驅動是 2016-03-30 的 11.19.602.2025（很舊）**；每次斷線後網卡的收送計數都歸零（驅動把網卡重設了），但 Windows 沒有記錄 USB 重新連接 → 比較像舊驅動在送資料時卡住、自己重設網卡，或線材只在 1 Gbps 時不穩（1 Gbps 用 4 對線，100 Mbps 只用 2 對）。USB 選擇性暫停（selective suspend）是開的
    - **這片 Pi 今天不正常重開了兩次**：前兩次開機都是 log 突然停住、沒有關機訊息（像是斷電）；有一次大約在筆電從睡眠醒來、「電源來源改變」的時候（Pi 沒有 RTC，時間對不太準）。**這片 Pi 的電源是怎麼接的要確認**（5 V 4 A 以上；不要從筆電或 USB 集線器供電）
  - **不用換線可以試的（都是筆電的設定，請你自己改；改之前先記下原本的值）**：
    1. 先把筆電這張網卡固定成 100 Mbps 試試（系統管理員 PowerShell：`Set-NetAdapterAdvancedProperty -Name "乙太網路 6" -DisplayName "Speed & Duplex" -DisplayValue "100 Mbps Full Duplex"`；改回來 `-DisplayValue "Auto Negotiation"`）。如果 100 Mbps 就不會斷，多半是線材或 1 Gbps 的問題；我們傳的資料都很小，100 Mbps 也夠用
    2. 更新 Realtek USB GbE 的驅動（Realtek 官網的「USB 3.0 Ethernet（RTL8153）Windows driver」或 Windows Update 的選用更新）
    3. USB 網卡改接筆電本身的 USB 孔（不要經過集線器），或關掉 USB 選擇性暫停（電源選項 → 進階設定 → USB 設定）
  - **11/11 晚上你把筆電網卡固定成 100 Mbps 全雙工之後測的**（Pi 也協商成 100 Mbps 全雙工、兩邊都還在自動協商，沒有雙工不一致）：好很多，但沒有完全好。`scp -r src`（約 1 MB、88 個檔）連 5 次都成功、沒斷線（之前每次都斷）；筆電一次送一大塊亂數：0.1 MB 1／1、1 MB 7／10、5 MB 2／4、20 MB 0／1 成功，失敗的都是 `end1` 斷 2 s（11 次測試斷了 6 次）。**Pi 收到的資料 CRC 錯誤、收錯誤都是 0**（線上的訊號是好的，不像線材壞），斷線後筆電網卡的計數一樣歸零（筆電網卡自己重設）→ 更像是**筆電那張 USB 網卡、它的舊驅動或 USB 集線器**的問題。下一步（不用換線）：更新驅動（上面 2）、USB 網卡改插筆電本身的孔（上面 3）、或換一張 USB 網卡；改完再測一樣的項目。現在先維持 100 Mbps：平常傳程式（scp 約 1 MB）可以用，傳大檔（rosbag）要用 Pi → 筆電的方向（沒問題）或分小塊
  - **11/11 再更新筆電的 Realtek 驅動之後測的**（官方「Win11 and Windows server 2025 Auto Installation Program (NetAdapterCx)」115X.23.20 → 驅動 `rtu53cx22x64` 1153.23.20.605，2026-06-05；名稱、IP 都還在，速度還是 100 Mbps 全雙工，節能乙太網路、環保節能都關）：又好一些，還是沒完全好。scp src 5／5、1 MB 10／10、5 MB 8／10、20 MB 2／2、50 MB 0／3；失敗的每一次都斷線 2 s。**新驅動會寫系統事件：每次出事都是 `rtu53cx22x64` 事件 4「BULK_OUT_TIMEOUT」**＝筆電透過 USB 把要送的資料交給網卡時逾時，驅動重設網卡 → 連線斷掉。跟網路線、Pi 都無關（Pi 收到的資料錯誤一直是 0）。這張網卡前面串了**兩層** USB 集線器（VIA VL817 → VL817 → 筆電的 AMD USB 3.1 主控制器）→ **下一步：USB 網卡直接插筆電本身的 USB 孔（不經過集線器）**，再測一樣的項目；還是會逾時就換一張 USB 網卡。Pi 上 88 個檔還是跟筆電一樣、服務正常
  - **11/12（第 6 部分）**：「Pi：傳程式」改用 `tools/push.py`（32 KB 一塊、一塊一個 ssh、失敗等 6 s 重傳、最後比對 SHA-256），不管
    網路線斷不斷都傳得過去；那天傳了 6 次（230 KB、8 塊）都 0 次重傳、5 s 傳完（USB 網卡 100 Mbps）。大檔（rosbag）照舊用 Pi → 筆電
  - 上車之後車上交換器那段也要注意：比賽中斷線 2 s 會讓 roboRIO 判斷這片 Pi 離線
- [x] **開賽第一段：AMCL 還在錯的起始框，Nav2 規劃失敗、roboRIO 改走直線**（11/12 第 6 部分 roboRIO 模擬對接時發現；**11/12 使用者決定由 roboRIO 那邊改（下面第 1 個做法），TEL-RIO 改好了，對接 `--all` 4 種都 PASS、第一段都用 Nav2**；Nav2 從左邊起始框開得慢是另一個問題，見下一項）
  - 現象：AMCL 開機時在 `amcl.yaml` 的起點（右邊起始框）。車子擺在左邊起始框、停著不動時 AMCL 不更新，一直以為在右邊。開賽時 roboRIO
    送 `/rio/initial_pose`，**約 40 ms 後就送第一個目標點**；Nav2 還在用舊的位姿規劃（「failed to plan from (0.30, 0.30)」「Either of the
    start or goal pose are an obstacle」），第一段回報失敗、roboRIO 改走直線（照樣到點、射完 27 顆，但第一段沒有避障、沒有對手資料時
    下半場限速 1 m/s 那些照舊）。右邊起始框剛好跟 AMCL 的預設一樣，不會發生
  - 兩個原因：(1) 開賽前那段時間掃描用錯的位姿換到 map，scan_obstacles 把牆當成障礙物標進兩個 costmap（例如左邊的牆被標在
    y ≈ 0.6 m），光束掃不到的地方一直留著；(2) **AMCL 的 `transform_tolerance: 0.5`**：map → odom 的 TF 時間戳往未來推 0.5 s，Nav2 查
    「現在」的 TF（costmap 的 getRobotPose 查最新的）用的是 AMCL **0.5 s 前**的修正，重設之後 0.5 s 內 Nav2 都看不到新的起點
  - 11/12 先改了（使用者選 Pi 這邊改）：`tel_nav_bridge/reset_gate.py`＋nav_bridge：收到開賽的 `/rio/initial_pose` 後，目標先留著，等
    AMCL 發出新起點附近的 `/amcl_pose`（實測 74 ms）或 0.35 s，再清兩個 costmap（Nav2 的 clear_entirely_*），然後送給 Nav2（實測等了
    115 ms）。解決了 (1)；(2) 還在：對接 `--all` 左側、右側、開賽 3 s 停 Pi PASS，**下半場那次還是從 (0.30, 0.30) 規劃、失敗**（左側
    改之前也是有時 PASS 有時 FAIL，看時機）
  - 兩個做法（**11/12 使用者選 1**；2 沒做，留著當備案）：
    1. **roboRIO 那邊（使用者決定的，11/12 TEL-RIO 改好了，見下面「11/12 TEL-RIO 改了」）**：disable 的時候就照儀表板選的起始框送 `/rio/initial_pose`（選好、改了就送，
       之後每 1 s 送一次：nav_bridge 只收 1 s 內的），開賽前 AMCL 就在對的位置、掃描和 costmap 都對；開賽時照樣再送一次（現在的
       `MatchAuto.java` 第 171 行 `perception.publishInitialPose(startPose, Timer.getTimestamp())`）。起點用 `MatchSettings.getStartPose()`
       （儀表板的半場、左右）；「接續」模式時不要在 disable 送（車子不在起始框）。Pi 這邊不用再改：reset_gate 每次收到都會等 AMCL、清
       costmap（disable 時沒有目標，不影響），開賽時 AMCL 已經在對的位置，馬上就放行。改完用「電腦＋Pi：對接測試」`--all` 驗證
       （下半場那種要 PASS）。TEL-RIO 的 README「還沒做／要注意」也記了
    2. Pi 這邊：`amcl.yaml` 的 `transform_tolerance` 0.5 → 約 0.2（10 Hz 掃描、處理約 80 ms 的話 0.2 s 還夠讓 odom 那段是最新的），
       reset_gate 再等到「`/amcl_pose` 的時間戳＋transform_tolerance」過了才送目標。代價：第一個速度指令會在送目標後約 0.3–0.45 s 才出來，
       很接近 roboRIO 的 0.5 s（navFirstCommandTimeoutSec）；AMCL 偶爾停頓時 Nav2 看到的位姿會舊一點。改完要重跑 amcl_test、nav2_test、
       對接 `--all`
  - **11/12 TEL-RIO 改了**（`auto/StartPoseBroadcaster.java`，TEL-RIO 的 SIMULATION_REPORT.md 最後一小節）：disable 時第一圈、換了左右側
    馬上送，之後每 1 s 一次；開賽時 `MatchAuto` 照樣再送一次。不送：選了「接續」，還有 roboRIO **開機後 enable 過之後**（比賽中被
    disable，例如 Driver Station 斷線、Practice 模式自動和手動之間的 Delay，車子不在起始框，送了會把 AMCL 拉回起點）；所以開機後先
    enable 測試過，開賽前要 Restart Robot Code，不然跟改之前一樣。這片 Pi 沒改
  - **11/12 18:21 對接 `--all`：4 種都 PASS**（TEL-RIO `build/pi-link/20261112-1821*`～`1826*`）：左側、右側、下半場、開賽 3 s 停 Pi 第一段都
    用 Nav2，log 裡沒有「failed to plan」「Could not generate path」「start or goal pose are an obstacle」；開賽的目標在 reset_gate 等了
    39–119 ms 就送給 Nav2、Nav2 接受。每次 nav_bridge 都收到 23 筆 `/rio/initial_pose`（disable 約 1 s 一筆＋開賽一筆），AMCL 37–61 ms
    套用。右側那次 disable 前 20 s 送的是左側（測試工具等 Pi 時還沒選左右，開賽前 1 s 才選），選了之後下一圈就送右側、AMCL 61 ms 套用；
    fake_scan「停著」的誤差 95% 340 cm 就是這段，不是錯
  - 賽前檢查會抓到開賽前 AMCL 在錯的起始框：「掃描對得上地圖」很低、「AMCL 跟 roboRIO 的 /rio/pose 差很多」（如果 roboRIO disable 時的
    /rio/pose 是選好的起點）。11/12 起 roboRIO disable 時每 1 s 把 AMCL 重設到儀表板選的起點，後者一定對得上；車子擺錯框、儀表板選錯
    要看前者（「掃描對得上地圖」）
- [x] **從左邊起始框出發 Nav2 開得很慢，10 s 開車逾時**（11/12 roboRIO 改成 disable 時就送起點之後，對接 `--all` 看到的；**11/12 查到原因：MPPI 的
  `regenerate_noises: false`，見下面「原因」；使用者同意改成 true，11/12 改好、傳到這片 Pi，nav2_test.sh PASS、對接 `--all` 4 種都 PASS，
  左側 6.1 s、下半場 8.6 s 進最後一段，見下面「改法」**）
  - 現象：Nav2 自己送的速度指令在場中間只有 0.2–0.4 m/s（右邊起始框出發 0.7–0.9 m/s），車頭還轉到 20–33°（目標是 0°）；roboRIO 沒有
    限速（紅線防護沒動作）。左側上半場 9.4 s 才進最後一段、10.0 s 碰到 roboRIO 的開車逾時（`AutoConstants.driveTimeoutSec`，剛好在射擊點旁，
    改 roboRIO 之前 16:48 那次也一樣）；右側 6.5 s 進最後一段、7.3 s 到。**下半場（fake_scan 有對手和球）10 s 時還在 (3.71, 3.16)，離射擊點
    (4.52, 2.88) 約 0.85 m，roboRIO 就從那裡開始射**（之前第一段 Nav2 失敗、走直線 3.4 s 就到，所以沒看出來）。nav2_test.sh 的起始框 → 中間
    射擊點是 5.6 s（右邊起始框）
  - TEL-RIO 的 `NavLinkRecorder` 原本沒把「開到射擊點逾時」當成問題；11/12 改成算「注意」（照樣 PASS，對接結果會印「開到射擊點逾時」），
    修好之後重跑 `--all` 看左側、下半場還有沒有這個「注意」
  - 資料：Pi 的紀錄在 TEL-RIO `build/pi-link/20261112-182106_nav/pi/`、`20261112-182453_nav_second/pi/`（launch.log、fake_scan.log），
    roboRIO 的軌跡在同一個資料夾的 `run-11/phase0.csv`（truthX、truthY、speed）、速度指令在 `phase0.wpilog` 的 `/Perception/NavCmdVel`
  - **原因（11/12 查到）：MPPI 的 `regenerate_noises: false`（`nav2.yaml` 的 FollowPath）**。MPPI 每 0.05 s 把目前的速度計畫加上 1000 組
    隨機抖動、算每一條的代價、取好的平均。`false` 時這 1000 組抖動只在 configure、activate、每一趟結束（reset）時產生一次，之後每一圈都用
    同一組；而且 Jazzy 的 MPPI 用 xtensor 預設的亂數（固定種子），開機後產生的次數也固定 → **每次開機後的第一趟都是同一組抖動**。這一組
    剛好在「左邊起始框往右下開」時一直選到 ω > 0（車頭往左轉，+0.05～0.09 rad/s 持續約 5 s），車頭偏了以後要沿著直線走只能放慢（1.0 →
    0.26 m/s）；離目標 1.4 m 內 GoalCritic 接手才轉回來、加速。右邊起始框是鏡像的情況，同一組抖動挑到的是別條，沒事。換一組抖動就不一定
    哪一邊、哪一趟倒楣（不只第一趟：每一趟結束都換一組）
    - 不是 costmap：全域 costmap 場地中間 0 格有代價，局部 costmap 只有操作區牆的膨脹（x ≈ 0.63 m、代價 72）；Theta* 給的是一條直線，
      車子一直貼著路徑（偏 ≤ 2 cm）；roboRIO 照指令開（指令本身就慢、就在轉）
    - 對接 5 次左側（16:27、16:48、18:21、18:24 下半場，開賽 3 s 停 Pi 的前 3 s）都一樣（t = 6 s 車頭約 24°、0.3 m/s），右側 3 次都 ±5°
    - **Pi 單獨重現**（診斷工具，不是專案的檔案：共用筆記資料夾 `local_7503a799…/diag/`，Pi 的 `~/diag/`；nav2_test_rio 改起點、只開一趟，
      fake_scan 沒有對手和球，Nav2 的設定用 `~/diag/` 的副本，安裝的沒動）：
      | 情況 | 原設定 | `regenerate_noises: true` |
      |---|---|---|
      | 左邊起始框 → 中間射擊點 | 8.58、8.61 s（車頭 21–23°、最慢 0.27 m/s） | 5.45、5.35、5.41 s（車頭 ≤ 5°） |
      | 右邊起始框 → 中間射擊點 | 6.05 s | 5.31、5.35 s |
      | 左邊起始框 → 左欄射擊點（有對手和球） | 6.21 s（車頭 14°） | 6.49、6.61 s（車頭 ≤ 5°） |
      另外原設定、正式那趟前先開一小段（多 reset 一次 = 換一組抖動）：左 → 中間 6.36 s、車頭 ≤ 7°
    - 代價：controller_server 的 CPU（一個核心）原設定 23–38%、改了 31–49%（另開一條執行緒每圈重新產生雜訊），controller「missed its
      desired rate」0 次。Nav2 文件說 false 是為了少一點執行緒喚醒造成的時間抖動，這片 Pi 8 核心夠用
  - **改法（11/12 使用者同意，改好了）**：`nav2.yaml` 的 FollowPath `regenerate_noises: true`（加了註解）、`test_nav2_config.py` 的
    `test_mppi_follows_plan` 加一條檢查；筆電 pytest 230 個都過。`python tools/push.py --build --restart` 傳到這片 Pi（傳之前比對過：Pi 跟
    筆電只差這兩個檔）、編譯、`tel-nav.service` active
    - `nav2_test.sh` **PASS**（Pi 的 `~/e2e/20261102-024759_nav2`，Pi 的時鐘不準）：7 趟都對；起始框 → 中間射擊點 5.57 s（改之前那次 5.65 s）；
      controller_server 40.6% 一個核心（改之前那次 29.8%）、整片 Pi 240%／800%；「missed its desired rate」0 次
    - TEL-RIO `nav_link_test.sh --all` **4 種都 PASS**，左側、下半場的開車都是 OK（沒有「開到射擊點逾時」的注意）；紀錄 TEL-RIO
      `build/pi-link/20261112-2152*`～`-2158*`：
      | 條件 | 進最後一段／到 | 開車時車頭 | 改之前（18:21 那輪） |
      |---|---|---|---|
      | 左側上半場 | 6.1 s／7.0 s | −2～+3° | 9.4 s／10.0 s 逾時，車頭到 24° |
      | 右側上半場 | 5.9 s／6.7 s | −3～+1° | 6.5 s／7.3 s |
      | 下半場（左側，有對手和球） | 8.6 s／9.5 s | −5～+4° | 10 s 逾時時還差 0.85 m |
      | 開賽 3 s 停 Pi | 3.5 s 改走直線、5.2 s 到 | — | 5.6 s |
    - 下半場還是比上半場慢（8.6 s 進最後一段、9.5 s 到，離 roboRIO 的 10 s 開車逾時只剩約 0.5 s；逾時算到最後一段結束）：路徑要從 fake_scan 的對手（約 (2.3, 2.2)）跟左牆中間擠過去
      （y ≈ 3.2，兩邊都在膨脹區裡），Nav2 自己的指令在那段就只有約 0.5 m/s、車頭沒有亂轉，是避障的正常行為、不是這個問題。實車的對手、
      球擺法不一樣；想要再快可以看 CostCritic 的權重、`cost_scaling_factor`（★）
  - 順便記：roboRIO disable 時每 1 s 送 `/rio/initial_pose` 之後，這片 Pi 的 log 每 1 s 多 5 行：nav_bridge INFO 兩行（「起始位姿 →
    /initialpose」「AMCL 套用開賽起點了：清 costmap」，disable 時其實不是開賽）、AMCL WARN「Failed to transform initial pose in time」、
    兩個 costmap 的 WARN「KeepoutFilter: New filter mask arrived」（清 costmap 造成的）。不影響動作；要安靜的話 nav_bridge 可以在起點跟上次
    一樣、AMCL 已經在那裡時不重設也不清 costmap，或 disable 時只印第一次
- [ ] 還沒跟真的 roboRIO 對接測過這片（視覺 Pi 10/31 用 `pi_link_test.sh` 測過）
  - **11/12 先用 TEL-RIO 的模擬對接過**（`simulateMatch -PrealPi -Pwhich=nav`，「電腦＋Pi：對接測試（roboRIO 模擬）」，見「測試方式」和
    「進度」第 6 項）：真的 roboRIO 程式＋這片 Pi 真的 nav_bridge、AMCL、Nav2、對手追蹤＋合成掃描，PASS。時間換算、LidarPoseGate、
    Nav2 開車、射完一場都對得上
  - 接真的 roboRIO 時看：「Pi：賽前檢查」的 NT 那幾項；AdvantageScope 的 `Perception/NavPiOnline`、`LidarGate/*`、`Auto/Drive/UsedNav2`、
    `Auto/Drive/FallbackReason`、`Perception/OpponentsLatencySec`。模擬裡 roboRIO 的 /rio/odom 是 50 Hz（`ModuleIOSim` 每個迴圈一筆；
    nav_bridge 的統計「odom 50/s」），真的 roboRIO 是 SparkOdometryThread 100 Hz（`DriveConstants.odometryFrequency`），賽前檢查要 80 Hz 以上

## 進度

- [x] 1 環境與骨架（11/01）：FRC 的 Pi 改成這片（沒有重燒）、install.sh 裝好、3 個套件編好、`tel-nav.service` 開機啟動，重開機測過；見「這片 Pi 的現況」「套件結構」。VS Code tasks 對應的指令（scp、colcon build、重新啟動服務、看 log、安裝環境）都實際跑過；還沒接 LiDAR 測 `/scan`（第 3 部分）
- [x] 2 nav_bridge（11/01）：`tel_nav_bridge`（核心邏輯是純 Python，ROS 節點只做包裝；topic 和給第 3–5 部分的約定見 `nav_bridge.py` 開頭），加進 `nav.launch.py`，傳到 Pi、編譯、重新啟動 `tel-nav.service`，log 正常。電腦和 Pi 上的 pytest 77 個都過；Pi 上 `e2e_test.sh` PASS（假的 roboRIO＋假的 Nav2／AMCL／對手追蹤：每個 topic、取消和換目標、規劃失敗、roboRIO 重開機、nav_bridge 被關掉重開；時間換算的誤差在 1–2 個迴圈內）。測的時候發現 ntcore 的幾個問題都處理了（見「ORANGE_PI_NT.md 裡最容易出錯的幾條」）。還沒跟真的 roboRIO 對接（見「待確認」）
- [x] 3 LiDAR＋地圖＋AMCL（11/10，還沒接 LiDAR：位置、場地尺寸用 ★ 範例值，見「待確認」）
  - 寫好的：base_link → laser 靜態 TF（`lidar_mount.yaml`）；scan_stamp（sllidar 的時間戳查過原始碼是一圈的開始，改成中間）；laser_filters（`too_close`、車身長方形、四個模組、ScanShadowsFilter → `/scan_filtered`）；地圖產生器（`field_spec.py` → `maps/field.pgm`＋`.yaml`，跟 `FieldConstants.java` 比對）；map_server＋AMCL（OmniMotionModel、set_initial_pose、update_min_d／a 0.02、粒子 300–1000、max_beams 60、likelihood_field、sigma_hit 0.05）由 lifecycle_manager_localization 開，都在根 namespace；全部加進 `nav.launch.py`（launch 參數 `localization`、`map`、`scan_restamp`）；測試工具 fake_scan、amcl_test_rio、`amcl_test.sh`；`e2e_test.sh` 改成 `localization:=false`；`record_bag.sh` 加 `--out`；VS Code task「Pi：AMCL 測試（合成掃描）」。沒有新的 apt 套件（install.sh 第 1 部分就裝了）
  - 驗證過的：電腦上 pytest 105 個都過（原本 77＋第 3 部分 28：地圖、跟 FieldConstants／amcl.yaml／lidar_mount.yaml 一致、合成掃描、路線、里程計誤差、時間戳、amcl_test_rio 的判斷）；Pi 上 tel_nav_bringup 27 個過、1 個跳過（Pi 上沒有 TEL-RIO），tel_nav_bridge 77 個過。Pi 上編譯、`tel-nav.service` 重新啟動，log 正常（地圖 431 × 252、AMCL「Setting pose 0.300 0.300」、lifecycle「Managed nodes are active」）。`amcl_test.sh` PASS（2 m/s）：1.2 s 收斂；移動中 9.4 Hz、誤差中位數 2.0 cm、95% 3.7 cm、最大 5.0 cm、θ 95% 0.96°；AIM／SHOOT 停著 10 Hz、誤差中位數 0.9 cm、最大 3.0 cm、0.28°；送到 roboRIO 時擷取時間約 107 ms 前（測試的 fake_scan 故意晚 30 ms 發，實車約 75 ms）；σ 98% 過 LidarPoseGate；時間戳偏差 +7 ms。對照：`--no-restamp` 偏差 +47 ms、移動中 95% 12.1 cm、停著中位數 4.4 cm（FAIL）；`--speed 3.0 --accel 5.0` 移動中 95% 6.2 cm，停著最大 4.2 cm、σ 只有 83% 過 LidarPoseGate（FAIL，門檻是照 2 m/s 訂的；roboRIO 的 LidarPoseGate 本來就不收 2 m/s 以上的）。`e2e_test.sh`（localization:=false）照樣 PASS
  - 測的時候發現的：AMCL 的 likelihood_field 把每道光束的機率相加（`p += pz³`），不是相乘，sigma_hit 0.1 時差 3 cm 的分數幾乎一樣，停著的誤差 3.4 cm → 改成 0.05；停著時粒子縮在一起（見「待確認」）；AMCL 開賽收到 `/initialpose` 時 WARN 一次「Failed to transform initial pose in time」（/odom 比現在晚 10–20 ms，AMCL 就不補這段時間的位移；開賽時車子是停的，不影響）；AMCL 剛開好時發的第一筆 `/amcl_pose` 共變異數是 0，nav_bridge WARN 一次「共變異數不對，不送」（正確）
  - 11/10 接著做：AIM 開始時 nav_bridge 重新散開 AMCL 的粒子（見「待確認」），停著的誤差 3 m/s 時從中位數 2.5 cm 降到 1.0 cm；電腦 pytest 107 個過（`test_convert.py` 多 2 個）、Pi 上 amcl_test.sh（2、3 m/s）、e2e_test.sh PASS
  - 11/10 再接著做：AMCL 比賽中當掉重開時，用 roboRIO 的 `/rio/pose` 重設，加了 lifecycle_watchdog（lifecycle_manager 的 bond 會卡死，不用了；見「待確認」）。電腦 pytest 124 個過（多了 `test_amcl_watch.py` 8 個、`test_lifecycle_watch.py` 6 個、`test_nt_link.py` 1 個、`test_amcl_test_rio.py` 2 個）；Pi 上 amcl_test.sh（一般、`--kill-amcl` 9.5／12.5／16.5）、e2e_test.sh PASS；`tel-nav.service` 重新啟動、正常
  - 還沒做的：接真的 LiDAR（`/scan` 實測、時間戳、車身濾波、安裝角度）；到現場量場地；跟真的 roboRIO 對接（`/rio/pose` 重設也要在實車上試一次：比賽中 `sudo systemctl restart tel-nav.service`，或 `pkill -KILL -f /nav2_amcl/amcl`）
- [x] 4 Nav2（11/10，還沒接 LiDAR、roboRIO：速度、紅線邊界、footprint 等用 ★ 範例值，見「待確認」）
  - 寫好的：`config/nav2.yaml`（Theta\*；MPPI Omni、20 Hz、model_dt 0.05、batch 1000、vx／vy 1.5、wz 3.0、ax 3.0；velocity_smoother 50 Hz、[1.5, 1.5, 3.0]、加速度 [3.0, 3.0, 3.2]；到點 0.1 m；footprint 0.5 × 0.5 m；膨脹半徑 0.554 m ＝ OpponentGuard.safeCenterDistance − 對手半對角線；兩個 costmap 用 `/scan_filtered`＋地圖＋紅線 KeepoutFilter；開機等 TF 等到為止）；簡化行為樹 `behavior_trees/navigate_tel.xml`（新目標、路徑被擋住、每 0.5 s 重新規劃；不原地轉、不倒退、沒有恢復行為，失敗就回報）；`nav_spec.py`（TEL-RIO 的常數照抄、註明出處）；紅線遮罩 `keepout_mask.py` → `maps/keepout.*`；`nav.launch.py` 加了 Nav2 的 6 個節點＋lifecycle_manager_navigation（launch 參數 `navigation`、`keepout_mask`；lifecycle_watchdog 也看 Nav2）；測試工具 `nav2_test_rio.py`＋`scripts/nav2_test.sh`、VS Code task「Pi：Nav2 測試（合成掃描）」；`e2e_test.sh` 改成 `navigation:=false`、`amcl_test.sh` 的 CPU 多列 Nav2；`package.xml` 加 Nav2 的 exec_depend。沒有新的 apt 套件（install.sh 第 1 部分就裝了，只改註解）。nav_bridge 不用改（速度指令的 topic、型別跟預設一樣）
  - 驗證過的（下面是第一輪；接著查 SIGKILL 之後的數字在下一點）：電腦上 pytest 147 個都過（原本 124＋第 4 部分 23：`test_nav2_config.py`（跟計畫書的數字、MPPI 和 velocity_smoother 一致、速度指令一路接到 nav_bridge、costmap、lifecycle 的順序、行為樹只用允許的節點、跟 TEL-RIO 的 Java 比對）、`test_keepout_mask.py`、`test_nav2_test_rio.py`、`test_lifecycle_watch.py` 多 2 個）；Pi 上 tel_nav_bringup 57 個過、2 個跳過（Pi 上沒有 TEL-RIO），tel_nav_bridge 88 個過。Pi 上編譯、`tel-nav.service` 重新啟動，log 正常（沒有 roboRIO 時 Nav2 停在等 TF，見「這片 Pi 的現況」）。**nav2_test.sh PASS**（最後一次）：起始框 → 中間射擊點的目標點 5.6 s 到達、離目標 11.6 cm、最快 1.23 m/s；開到一半換目標 → 左欄 5.3 s；繞過對手 6.7 s（車框離對手最近 7.6 cm）；roboRIO 取消後 0.3 s 沒有舊編號的指令；目標在紅線 keepout 裡、在對手身上都 60 ms 回報失敗；左邊備用點 4.2 s；第一個速度指令 40–101 ms（roboRIO 等 0.5 s）；車框離紅線最近 42 cm；速度指令 1118 筆經 nav_bridge 送出、編號和時間都對、0–39 ms 前；controller 趕不上 20 Hz 0 次。`e2e_test.sh`（`navigation:=false`）、`amcl_test.sh`（Nav2 開著）照樣 PASS（AMCL 移動中 95% 4.6 cm、停著最大 3.3 cm）。CPU 見「待確認」nav_bridge CPU 那項
  - 測的時候發現、改好的：keepout 遮罩的 topic 要寫絕對的 `/keepout_filter_mask`（相對的會被 costmap 訂成 `/global_costmap/keepout_filter_mask`，一直收不到）；local costmap 用 odom 座標系時 MPPI 在起始框完全不動（見「待確認」起始框那項），改成 map；lifecycle_watchdog 跟 lifecycle_manager 開機時搶著 activate（改好，見「待確認」）；MPPI 原本最快只到 0.66 m/s（Theta\* 的路徑點 2 cm 一個），調了 critic 的 offset 和取樣的 std
  - 11/10 接著查 SIGKILL：Nav2 的 4 個節點被 SIGKILL 都會在 8–14 s 內重新 active、之後照常（之前以為收不到 /tf 是測試腳本的問題）；`nav2_test.sh` 加了 `--kill 節點`、`nav2_test_rio.py` 加了 KILL_STEPS；找到 velocity_smoother 在 controller 當掉後會盲發 1 s 的舊速度（撞上對手），`velocity_timeout` 改成 0.2 s；progress_checker 改成 5 s、0.25 m（最後一段慢慢收時被當成卡住）；nav2_test.sh 等 Nav2 開好的 grep 修好（manager 的 log 有顏色碼）。電腦 pytest 149 個過（多 3 個）、Pi 上 59＋2 跳過、88 個過；nav2_test.sh 連跑 2 次 PASS；服務重新啟動正常
  - **進行中（11/10，使用者同意照「待確認」的建議改）：costmap 標記用扣掉地圖上的點的掃描**。步驟（照順序；中斷的話從沒打勾的那一步重做）：
    1. [x] 純 Python `tel_nav_bringup/map_points.py`：點離 `field_map.obstacle_boxes()`（牆、板子、柱子，都是長方形）多遠，`margin`（★ 0.10 m，跟第 5 部分一樣）內的設成 NaN；`test_map_points.py`
    2. [x] 節點 `scan_obstacles`（`/scan_filtered` → `/scan_obstacles`，TF map → laser 用掃描的時間戳；查不到 TF 時原樣轉送＋WARN，不要讓對手消失 → **11/11 改成最多等 0.5 s、等不到就丟掉這圈**，原樣轉送會把牆的雜訊標成障礙物，見下面 11/11 那一點）；`setup.py` 的 console_scripts；`nav.launch.py`（`navigation` 為 true 時開、respawn）
    3. [x] `nav2.yaml` 兩個 costmap 的 obstacle_layer：`observation_sources: scan_mark scan_clear`，`scan_mark`＝`/scan_obstacles`（marking true、clearing false），`scan_clear`＝`/scan_filtered`（marking false、clearing true）；`test_nav2_config.py` 跟著改；`record_bag.sh` 加 `/scan_obstacles`
    4. [x] 電腦 pytest；傳到 Pi、編譯；nav2_test.sh 跑 5 次以上（起始框原本約 16 次 3 次失敗），看 scan_obstacles 的 CPU；e2e_test.sh；服務重開（11/10 做完）
       - 結果（11/10）：電腦 pytest 153 個過（多 `test_map_points.py` 4 個；`test_nav2_config.py` 檢查兩個來源）；Pi 上編譯、tel_nav_bringup 63 個過＋2 跳過；**nav2_test.sh 5 次：起始框 5 次都成功**（4 次 PASS）；scan_obstacles 約 15% 一個核心、每圈扣掉約 330 點、留下約 105 點、30 s 裡查不到 TF 原樣轉送 5–10 圈；服務開著、scan_obstacles 有起來
       - 第 4 次的 FAIL：左邊備用點，車子離目標 10 cm 時每 0.5 s 的重新規劃失敗（「start or goal pose are an obstacle」，零星的假障礙物，第 2 種），整趟就失敗。可以考慮：行為樹裡「已經有路徑時重新規劃失敗不算失敗」（只有新目標規劃失敗才回報），要測過
       - e2e_test.sh 連 2 次 FAIL（只有延遲：`/odom` 最多 350–405 ms、AMCL 位姿 325–370 ms、對手 200–354 ms）**查到了、改好了**：不是這次改的，也不是 Pi 本身（純 Python 迴圈 60 s 最長只停 10–18 ms、Fast DDS 共享記憶體清掉也一樣、NT 短暫 client 開關只要 1 ms）。nav_bridge 加了自我檢查（100 Hz 的迴圈晚到 0.1 s 以上就 WARN「nav_bridge 停了 N ms」，實車上也有用），看到停 335 ms 的那一次在 **e2e 故意關掉 nav_bridge、launch 重開、剛連上 roboRIO 之後**：剛開的程式第一秒會停一下（DDS 探索、初始化），heartbeat 的檢查本來就不算這段，延遲的檢查卻有算，所以以前 PASS 是運氣。改成延遲只檢查穩定的時候（fake_rio、fake_nav2：roboRIO 重開機、nav_bridge 重開，重新連上後 3 s（`fake_rio.SETTLE_SEC`）內不算），之後 e2e_test.sh 連 3 次 PASS（穩定時 `/odom` 7–34 ms、AMCL 位姿 51–85 ms、對手 88–120 ms，nav_bridge 沒有停超過 0.1 s）；電腦 pytest 153、Pi 上 tel_nav_bridge 88 個過
    5. [x] 更新 HANDOFF（這裡、「待確認」規劃偶爾失敗那一項、「套件結構」）
  - **11/10 再接著做（行為樹：途中重新規劃失敗不算失敗）**：`navigate_tel.xml` 加了 `have_path`（每一趟、每次換目標開始時由 GoalUpdatedController 設成 false，規劃成功設成 true）：重新規劃失敗時，這個目標規劃成功過、舊路徑還能走（IsPathValid）就照舊路徑開；新目標一開始就規劃不出來、舊路徑被擋住才失敗；開不過去由 progress_checker（5 s、0.25 m）回報。`test_nav2_config.py` 允許的節點多了 Sequence、GoalUpdatedController、Script、ScriptCondition，並檢查這個結構。電腦 pytest 153 個過。Pi 上 nav2_test.sh 6 次：**4 次 PASS**；keepout 裡、對手身上的目標照樣 40–60 ms 回報失敗；第 2 次的 NG 是起始框第一段失敗（scan_obstacles 之後第一次看到，原因還沒查）、第 4 次的 NG 是「換目標 → 左欄」失敗（原因還沒查）
    - 下一步 (1)–(4) 11/11 做完，見下一點
  - **11/11 接著查（規劃偶爾失敗：行為樹改完還剩的 2 種）**：兩種都找到原因、改好了
    - 起始框「Could not generate path」、換目標後失敗（MPPI「Optimizer fail」、只敢 0.02–0.15 m/s 爬，5 s 後 progress_checker 說卡住；11/10 那次是快到左欄時 Theta\* 說起點是障礙物）：**車子自己的模組雜訊**。合成掃描的模組（±0.1875 ± 0.04）加 2 cm 雜訊，有些點落在 laser_filters 車框濾波（±0.26）外面一點點（離車中心 0.31–0.34 m，約 21% 的掃描有），scan_obstacles 照樣送去標記 → LETHAL 貼著 footprint；那個方向的光束都是模組（被濾掉），清除的 raytrace 掃不到，車子停著（起始框等開賽、換目標時停下來）一直累積 → 起點被圍住、MPPI 判定 footprint 撞到。另外開機時 AMCL 還沒發 map → odom，scan_obstacles 查不到 TF 就原樣轉送（約 5 圈），牆的雜訊也被標上去
    - 改法：`map_points.remove_self_points`＋`SELF_MARGIN` ★ 0.06（base_link ±0.31 內的點不標，見「待確認」）；`scan_obstacles` 查不到 TF 時排隊等（每 20 ms 再查、最多 0.5 s），等不到就丟掉這圈、不再原樣轉送；30 s 統計多了「車子自己的 N 點」「等過 TF」「等不到丟掉」（< range_min 的點不算，laser_filters 濾掉的有些是 0）
    - 結果：電腦 pytest 156 個過（`test_map_points.py` 多 3 個）、Pi 上 tel_nav_bringup 66 個過＋2 跳過；只改 TF 那一半時 nav2_test.sh 6 次 4 次 PASS（兩種 NG 各 1 次）；兩個都改之後 **nav2_test.sh 9／9 PASS**，看不到貼著車子的點；keepout 裡、對手身上的目標照樣 60 ms 回報失敗；scan_obstacles 約 20% 一個核心（原本約 15%，多了每 20 ms 的 timer）、每圈扣掉地圖上約 320 點、車子自己約 14 點；e2e_test.sh PASS；`tel-nav.service` 重開了（e2e_test.sh 最後開回來）、active，log 跟以前一樣（沒接 LiDAR 的 sllidar 錯誤、Nav2 停在 Activating controller_server），另外看到 watchdog 的「→ None」（以前就有，見「待確認」）
    - 診斷工具在共用筆記資料夾：`probe_near.py`（/scan_obstacles 離車中心 < 0.40 m 的點、global costmap 車子 0.30 m 內 ≥ 99 的格子）、`loop_nav2.sh N`（nav2_test.sh 跑 N 次、旁邊跑 probe）
  - **11/11 再接著做（watchdog 每個節點都「→ None」）**：分成兩種，詳見「待確認」那一項。(a) controller_server 卡在 activating 時 get_state 沒回應 → watchdog 訂閱 transition_event，記成 activating（改好了）；(b) 全部節點一起問不到、不會恢復（DDS 層，懷疑共享記憶體，**沒證實**，重現率低）。防誤判：watchdog、nav_bridge 連續 4 次問不到才算；watchdog 問不到時不動作；AmclWatch 只有看到不是 active 或 /amcl_pose 發布者 GID 換了才算重開（`lifecycle_watch.py`、`lifecycle_watchdog.py`、`amcl_watch.py`、`nav_bridge.py`）。電腦 pytest 161 個過（多 5 個）；Pi 上 tel_nav_bringup 69＋2 跳過、tel_nav_bridge 90 個過；nav2_test.sh 3／3、e2e_test.sh、amcl_test.sh、`--kill-amcl 12.5` 都 PASS；服務重開、沒接 roboRIO 開著 5 分鐘：只有「controller_server：None → activating」，沒有「→ None」。重現、診斷工具在共用筆記資料夾（`ask_state.py`、`repro_kill.sh`、`repro_ab.sh`）
  - 還沒做、沒解決的：全部節點一起問不到的原因（11/11 決定先不做長時間比較，實車測試時注意 log，見「待確認」）；實車量 `self_margin`；MPPI 開不到 1.5 m/s；接真的 LiDAR、roboRIO 實測、分段調速
- [x] 5 對手偵測與追蹤（11/11，還沒接 LiDAR、roboRIO：對手的尺寸、球、量測雜訊等用 ★ 範例值，見「待確認」第 5 部分的幾項）
  - 寫好的：`tel_opponents`（`opponent_spec.py` 參數、`detection.py` 偵測、`tracker.py` α-β 追蹤、`opponent_tracker.py` 節點、`sim.py` 300 次模擬），細節見「套件結構」第 5 部分。照計畫書：扣掉地圖上 10 cm 內的點、分群、0.6 m 內合併、去掉小群（球）、中心沿視線往後推、α-β（0.07 m、3 m/s²）、1 s 直線擬合判斷在不在動（0.35／0.18 m/s）、只在下半場跑。模擬時發現、照計畫書以外加的：估中心用「最近那一面＋看到的寬度的一半」（比重心往後推準 2–3 倍）、deskew（一圈 5 個時間的 TF；車子 3 rad/s 轉時不做會差 15 cm 以上）、模組的死角（BlindSectors：死角旁邊補一個車寬、隔著死角的段接起來、死角裡的對手留 5 s）、「不確定」的群（兩三顆球、只看得到輪子的對手）要看到在動才送、小段要貼著車身 15 cm 內才併進來、被球切開的同一面接起來、一圈頭尾接起來、新的對手確認時刪掉沒看到的舊的、送出的位置限制在場地裡。`nav.launch.py` 加了 opponent_tracker（respawn）和 launch 參數 `opponents`、`avoid_balls`（球要不要繞的開關，預設照舊）；`fake_scan` 加了劇本（`opponent_sim.py`）；測試工具 `opponents_test_rio.py`＋`scripts/opponents_test.sh`；VS Code task「Pi：對手追蹤測試（合成掃描）」「電腦：對手追蹤 300 次模擬」；`e2e_test.sh` 改成 `opponents:=false`；`record_bag.sh` 多錄 `/scan_no_balls`。沒有新的 apt 套件（只用 numpy；scipy 沒用到）。roboRIO 那邊要配合改的見「待確認」（延遲補償、Pi 在線但對手資料停了），TEL-RIO 沒有改
  - 驗證過的：電腦上 pytest **202 個**都過（原本 161＋41：`tel_opponents` 33 個（偵測、追蹤、25 次模擬）、`test_opponent_sim.py` 5、`test_opponents_test_rio.py` 2、`test_nav2_config.py` 1）；**300 次模擬 PASS**（`--seed 0`／`1`：位置誤差中位數 5.4／5.9 cm、95% 20.9／21.0 cm；停著被當成在動 6／9 次；開始動 0.63／0.64 s、停下 0.62／0.61 s 判斷出來；假目標 13／29 次；編號換掉 20／24 次；處理一圈平均 0.9 ms（筆電））。Pi 上 pytest：tel_opponents 33、tel_nav_bringup 77＋2 跳過、tel_nav_bridge 90 個過；編譯、`tel-nav.service` 重新啟動，log 正常（opponent_tracker 印「追蹤對手（SECOND）」，沒有 roboRIO 時不處理掃描）。**opponents_test.sh PASS**（跑了 6 次，最後的程式 2 次都 PASS）：上半場 0 筆；下半場 344 筆，A 位置誤差中位數 6.5 cm、95% 21.0 cm、最大 38.1 cm，速度誤差中位數 0.10 m/s，漏掉 2 筆、編號一直是 1；在不在動 224／228 對，開始動 0.50–0.61 s、停下 0.59–0.95 s 判斷出來，原地轉 0／30 被當成在動（其他次 0–10／30）；假目標 0；roboRIO 收到時擷取時間是 **100 ms 前**（95% 120 ms、最大 125 ms）、間隔最久 127 ms（roboRIO 0.5 s 才算過期）；opponent_tracker 每圈處理 4.6–4.9 ms。`--no-avoid-balls` 也 PASS（A 中位數 7.4 cm、假目標 0、`/scan_no_balls` 10.0 Hz；那次有一筆 287 ms 前、間隔最久 382 ms）；改之前那次 `--no-avoid-balls` 有 24 筆假目標（場地角落牆的雜訊，車子邊開邊轉時定位偏了，加了 `WALL_BAND` 之後沒有了）。B（只看得到輪子，參考）：停著時輪子前後重疊、認得出來（87–127 筆）；開到新的地方之後在我們模組的死角旁邊，3.8–3.9 s 後才重新送出或一直沒送。`e2e_test.sh`（`opponents:=false`）、`nav2_test.sh` 照樣 PASS。CPU 見「待確認」nav_bridge CPU 那項
  - 測的時候發現的：筆電傳資料給 Pi 時網路線會斷（見「待確認」）；Pi 上 opponent_tracker 約 26% 一個核心（處理掃描只佔約 5%，其他是 Python 的 TF listener 收 100 Hz 的 /tf，跟 scan_obstacles 一樣），以後要省 CPU 可以讓 opponent_tracker 直接吃 scan_obstacles 的 `/scan_obstacles`（不用再扣一次地圖、查一次 TF），或兩個併成一個節點
  - roboRIO 那邊要配合的（對手資料的延遲補償、Pi 在線但 `/pi/opponents` 停了時限速）11/11 TEL-RIO 已經改好（見「待確認」roboRIO
    那邊要配合改的那一項），這片不用改
  - 還沒做的：接真的 LiDAR、看真的對手和球（★ 值）、量死角；跟真的 roboRIO 對接（第 6 部分先用 roboRIO 的模擬對接過，見第 6 項）；
    球要不要繞（`avoid_balls`，第 6 部分起改 `config/nav_options.env` 的 `AVOID_BALLS`）要決定
- [x] 6 整合與文件（11/12，還沒接 LiDAR、真的 roboRIO：用合成掃描、roboRIO 的模擬測）
  - 寫好的（細節見「套件結構」第 6 部分、「測試方式」、`README.md`）：
    - **賽前檢查**「Pi：賽前檢查」：`scripts/prematch_check.sh` → `prematch_check.py`，判斷在純 Python 的 `checks.py`（照 TEL-PI 的結構和
      用語；多了「沒接」「--」）。服務、logind 的 RemoveIPC、節點（重複、測試用的）、lifecycle、「連續 4 次問不到」、NT（heartbeat、
      /rio/odom、/rio/pose、時鐘漂移、重新對時）、LiDAR（USB、/scan 頻率、量得到幾成）、掃描沒有假點（對得上地圖、/scan_obstacles 車框外
      25 cm、車框外 6 cm 的雜訊、場地裡的東西和拉得很長的點、global costmap 的起點）、AMCL（σ、起始框、跟 /rio/pose 比）、溫度、降頻、SD 卡
    - 賽前檢查自己的測試 `scripts/prematch_test.sh [rio|no-rio|service]`；`nav2_test_rio --idle`
    - **一鍵全部測試**「Pi：全部測試」`scripts/run_tests.sh`
    - **一鍵部署、分塊傳程式**：`tools/push.py`，「Pi：傳程式」「Pi：傳程式＋編譯」「Pi：部署」
    - **一鍵啟動、依階段開關**：服務本來就開機啟動；比賽要改的開關放 `config/nav_options.env`（`AVOID_BALLS`，`start_nav.sh` 讀）；
      依階段開關計畫書的三項第 2–5 部分就做到了（見「套件結構」）
    - **roboRIO 模擬對接**「電腦＋Pi：對接測試（roboRIO 模擬）」：Pi 那邊 `scripts/rio_link_test.sh`；TEL-RIO 只改了測試和模擬：
      `scripts/nav_link_test.sh`、`build.gradle`（`-Pwhich=nav`、`-Phalf`、`-PsettleSec`）、`src/test/java/frc/robot/sim/` 的
      `LinkRecorder.java`、`NavLinkRecorder.java`（新）、`PiLinkRecorder`、`SimRecorder`、`SimScenarios`、`MatchSimulation`，TEL-RIO 的
      README「跟真的定位避障 Pi 對接測試」。roboRIO 的程式（`src/main`）沒改
    - **找到「全部節點一起問不到」的原因、改好**：systemd-logind 的 RemoveIPC（見「待確認」那一項）；`systemd/90-tel-logind.conf`、
      install.sh 第 8 步，Pi 上裝好、重開機了
    - **開賽重設起點後先等 AMCL、清 costmap 再送目標**（`tel_nav_bridge/reset_gate.py`＋nav_bridge 參數 `reset_hold_sec`、
      `clear_costmaps`，`nav.launch.py` 照 `localization`、`navigation` 設）：對接測試發現的，還沒完全解決，見「待確認」開賽第一段那一項
    - `README.md`（給隊員）
  - 驗證過的：
    - 電腦上 pytest **230 個**都過（原本 202＋`test_checks.py` 25＋`test_reset_gate.py` 3）；Pi 上 tel_nav_bringup 101＋2 跳過、tel_nav_bridge 90、tel_opponents 33
    - 「Pi：部署」：230 KB 分 8 塊、5 s、0 次重傳，編譯、服務重開、log 正常（`nav.launch.py avoid_balls:=true`）
    - 賽前檢查 `prematch_test.sh`：**service**（服務、什麼都沒接）PASS：沒接 roboRIO、LiDAR，Nav2 停在 controller_server、NT、掃描印
      「--」，沒有 NG；**no-rio**（fake_scan、沒有假的 roboRIO）PASS；**rio**（fake_scan＋假的 roboRIO 停在起始框）PASS：lifecycle 8 個
      active、heartbeat 10.0/s、/rio/odom 100 Hz、/rio/pose 50 Hz、時鐘漂移 +0.0 ms、/scan 10.0 Hz、掃描對得上地圖 96%（對得上的中位數
      0.6 cm）、車框外 25 cm 0 點、costmap 車中心 76、AMCL 跟 /rio/pose 差 0.0 cm；NG 只有「服務沒在跑」「測試用的程式還開著」（測試
      本來就這樣）。合成掃描上「場地裡地圖上沒有的東西」列了 4 群（fake_scan 的對手、球）
    - **run_tests.sh 全部 PASS**（194 s）：e2e 48 s、amcl 32 s（移動中 95% 3.8 cm、停著最大 1.7 cm、多舊中位數 110 ms、時間戳偏差
      +10 ms）、nav2 42 s（7 次開車都對、車框離對手最近 17 cm）、opponents 50 s、prematch 22 s
    - **roboRIO 模擬對接 PASS**（左側上半場，`build/pi-link/20261112-162711_nav`）：roboRIO 收到 /pi/lidar/pose 時是擷取後 97 ms
      （95% 117 ms，超過 250 ms 0%）；跟模擬的真值比：停著中位數 0.7 cm、在動中位數 1.0 cm／95% 1.8 cm、θ 最大 0.7°；時間戳偏差 −0 ms；
      LidarPoseGate 收了 95%（AVERAGING 158、MOVING 93、ROTATING 拒收 12）；融合後的位姿最多差 2.0 cm；開往中間射擊點用了 Nav2（9.8 s）；
      自動射出 27 顆（視覺 Pi 沒接，不射 TEL）；Pi 這邊 nav_bridge 連上、Nav2 開好、沒有節點掛掉、沒有「連續 4 次問不到」。
      `--all`（4 種）：改 reset_gate 之前左側、下半場、開賽 3 s 停 Pi 都 FAIL（前兩種是開賽第一段 Nav2 規劃失敗，見「待確認」；
      第三種是判斷寫太嚴：停 Pi 時 Nav2 先回報失敗也算對，`NavLinkRecorder` 改成看改走直線的時間）；改之後左側、右側、開賽 3 s 停 Pi
      PASS，**下半場 FAIL**（第一段還是從舊的起點規劃：AMCL 的 transform_tolerance 0.5 s，見「待確認」）。下半場那次其他都對：對手資料
      100% 新、收到時中位數 149 ms 前
    - 改 reset_gate 之後 `run_tests.sh`：e2e、amcl、nav2、prematch PASS；opponents 那次 FAIL（假目標 19 筆，(4.39, 3.80) 場地角落靠牆，
      第 5 部分就有的偶發；這個測試不送目標，跟 reset_gate 無關），單獨重跑 PASS（假目標 0）
  - 測的時候發現、改好的：logind 的 RemoveIPC（上面）；賽前檢查的 node list 要等 DDS 探索（20 幾個節點 3 s 還沒找齊）、laser_filters
    的 5 個濾波器都叫 scan_filter（node list 本來就重複）、get_state 要等服務出現 3 s；fake_scan 要有 nav_bridge 的 /odom 才合成掃描
    （沒有 roboRIO 時沒有 /scan，賽前檢查印「--」是對的）
  - ~~開賽第一段的 AMCL 重設~~：11/12 TEL-RIO 改成 disable 時就送 `/rio/initial_pose`，對接 `--all` 4 種都 PASS（「待確認」那一項）；
    從左邊起始框出發 Nav2 很慢、10 s 開車逾時：11/12 查到是 MPPI 的 `regenerate_noises: false`，改成 true，對接 `--all` 左側 6.1 s
    進最後一段（「待確認」那一項）。還沒做的：接真的 LiDAR、
    真的 roboRIO 之後各跑一次「Pi：賽前檢查」，照實際數字調 `checks.py` 開頭的 ★ 門檻（掃描對得上地圖
    75%／50%：真的場地旁邊有人、桌子；車框外 25 cm；拉得很長 1 m）
