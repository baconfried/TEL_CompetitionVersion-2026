# TEL-PI 交接檔（視覺 Pi）

新對話開始時先讀這份，再讀 `../TEL-RIO/ORANGE_PI_NT.md`（NT 介面，已改成兩片 Pi 的版本，roboRIO 端已照它寫好）。需要細節時查 `plan.md`（計畫書的文字版，就在這個資料夾）的對應章節（「整體程式架構」「視覺」）。每做完一部分，更新最下面的「進度」和「待確認」。給隊員看的是 `README.md`（啟動、測試、看 log、賽前檢查），改了操作方式要一起改。

## 2026/10/29 的更動

Orange Pi 改成兩片：

- **這片（視覺 Pi）**：RealSense D455 → LED 指定格判斷、YOLO 瞄準偏角，還有 YOLO 模型；自己的 `vision_bridge`。
- **定位避障 Pi**：LiDAR、AMCL、Nav2、對手偵測與追蹤，程式在 `../TEL-NAV/`（交接檔 `../TEL-NAV/HANDOFF.md`）。

原本 8 個部分裡的「LiDAR＋地圖＋AMCL」「Nav2」「對手偵測與追蹤」，還有 nt_bridge 裡定位導航的部分，都搬到 TEL-NAV。這裡剩 5 個部分（見下面）。

## 這片 Pi 的現況（2026/10/30，第 1–5 部分做完）

使用者 10/30 確認：原本裝好系統的這片（隊上 FRC 用的 PhotonVision 視覺協同處理器）就是視覺 Pi。

| 項目 | 現況 |
|---|---|
| 板子 | Orange Pi 5，8 GB RAM；16 GB microSD（`mmcblk1`），裝完 ROS 後剩 7.5 GB |
| 系統 | PhotonVision 的 Orange Pi 5 映像（v2026.1.3，底層是 ubuntu-rockchip v2.4.0 的 Ubuntu 24.04.1 server），核心 `6.1.0-1025-rockchip`，NPU 驅動 v0.9.7。沒有重灌、沒有換核心 |
| 帳號 | `ros2`（10/30 新增，跑 ROS 程式）：筆電的 SSH 金鑰、sudo 不用密碼、群組 `video`（NPU 的 `/dev/dri/card1`）`render` `plugdev`（RealSense）`systemd-journal`（不用 sudo 就能看服務的 log）；密碼鎖住，要接螢幕登入時用 `sudo passwd ros2` 設。原本的 `photon`（sudo 不用密碼，也有筆電的金鑰，SSH 預設密碼印在登入前的說明裡）、`pi`（FRC 程式）、`ubuntu` 都還在 |
| 主機名稱 | `tel-vision`（原本 `photonvision1`） |
| 網路 | 網卡 `end1`：`10.69.98.12/24`，沒有閘道，IPv6 關閉。NetworkManager 只剩 `tel-end1` 一組設定（存在 `/etc/netplan/90-NM-1a6d5c80-….yaml`）。原本 PhotonVision 的 `static-end1`（`10.69.98.19/8`、閘道 `.4`）、`dhcp-end1`、cloud-init 的 `zz-all-en`／`zz-all-eth` 都刪了，備份在 Pi 的 `/var/backups/tel-net-2026-10-30/`；`/etc/cloud/cloud.cfg.d/99-tel.cfg` 叫 cloud-init 不要管網路和主機名稱（cloud-init 本來就停用） |
| ROS 2 | Jazzy ros-base 0.11.0、ros-dev-tools（colcon 等）、realsense2-camera（librealsense2 2.58.4，udev 規則 `/etc/udev/rules.d/99-realsense-libusb.rules`）、cv_bridge、image-transport-plugins、rosbag2 的 mcap、foxglove_bridge；工作區 `~/ros2_ws` |
| Python | 3.12.3；pyntcore 2026.2.2、rknn-toolkit-lite2 2.3.2（pip，裝在 `/usr/local`，systemd 跑的節點也看得到；lite2 用 `--no-deps` 裝，相依的 psutil、ruamel.yaml 用 apt，numpy 不會被換掉）；OpenCV 4.6、numpy 1.26.4（apt） |
| NPU | 驅動 v0.9.7（在核心裡）；librknnrt 2.3.2（`/usr/lib/librknnrt.so`，install.sh 第 8 步，SHA-256 寫在 install.sh）。版本、來源記在 `models/README.md`。FRC 的三個模型複製到 `~/models/frc/`（測試用，不能拿去比賽） |
| 自動更新 | 關了（`unattended-upgrades`、`apt-daily`、`apt-daily-upgrade`）。核心 8 個套件、`u-boot-orangepi-5`、`rockchip-firmware`、`mali-g610-firmware`、`linux-firmware` 都 `apt-mark hold`（`apt-mark showhold` 看得到）。ubuntu-rockchip 的 PPA 優先順序是 1001，跑 `apt upgrade` 可能換掉核心：只用 `apt install` 裝指定的套件 |
| 開機啟動 | `tel-vision.service`（enable 了，重開機測過）：vision_bridge、RealSense、led_detector、yolo_aim。沒接相機時 realsense 節點每 6 秒印一次 `No RealSense devices were found!`、led_detector 提醒沒收到影像，不會一直重開。還沒有 TEL 模型：yolo_aim 開著但不跑 YOLO（`yolo_aim.yaml` 的 `model_path` 是空的）。`KillMode=mixed`（10/30 第 5 部分加的，見「待確認」）：停服務時節點都 `finished cleanly` |
| logind | 11/12：`/etc/systemd/logind.conf.d/90-tel-logind.conf`（`RemoveIPC=no`，install.sh 第 7 步從 `systemd/90-tel-logind.conf` 裝；這次 Pi 沒有網路，用同樣的指令手動裝），重開機套用了（`busctl get-property org.freedesktop.login1 /org/freedesktop/login1 org.freedesktop.login1.Manager RemoveIPC` 是 `b false`）。原因見「待確認」logind 的 RemoveIPC 那一項 |
| 時鐘 | 沒有 RTC 電池，斷電時時鐘不走，開機後接著上次關機的時間（fake-hwclock、timesyncd 會往前補）。`install.sh` 用 HTTP 回應的 Date 標頭對時。ROS 和 NT 只用相對時間，不受影響；只有 rosbag 資料夾名稱的日期可能不準。時區是 UTC |
| 相機 | 還沒接（第 3 部分用合成影像測過，見「進度」） |
| 其他 | 沒有對外網路（裝套件見「怎麼上網」） |

- 從電腦連：筆電接 Pi 的網卡要有 `10.69.98.x/24` 的位址（這台筆電是在「乙太網路 6」加了 `10.69.98.5`），再 `ssh ros2@10.69.98.12`（管理用 `photon@10.69.98.12` 也可以）。
- FRC 的東西：10/30 把程式（不含 venv）、兩個 venv 的套件清單、PhotonVision 的設定和模型（含隊上的 `fuelV1-yolo11n.rknn`、`best_rk3588_int8.rknn`）、服務檔、netplan 備份到 `../_backup/pi-frc-2026-10-30/`（裡面的 README 寫了怎麼還原）。`photonvision`、`FRC_vision`，還有壞掉的舊版 `frc_vision` 都停用了，檔案沒刪；FRC 要用時 `sudo systemctl enable --now photonvision FRC_vision`。**PhotonVision 啟動時會把網路改回 `10.69.98.19/8`**，用完要照「這片 Pi 壞了要重裝」第 2 步改回來。
- 錄含影像的 rosbag 會很快用完 SD 卡；到駁二前考慮加一顆 NVMe SSD 專門放 rosbag（不用重灌）。
- 10/30 08:17 和 08:20 左右（Pi 的時間）Pi 斷電重開兩次：是使用者拔插電源，不是供電問題。直接拔電的樣子：日誌沒有正常關機的紀錄、PMIC 沒記下關機原因（`OFF: 0x0`）、時鐘停在拔電的時候。檔案系統沒有錯誤；要拔電之前最好先 `sudo poweroff`，等它關好，SD 卡比較不會壞。

## 怎麼上網（裝套件）

Pi 沒有對外網路。要裝東西時，從筆電開 SSH 反向通道，借筆電的網路（不用搬 Pi，也不用改筆電或 Pi 的網路設定）：

```bash
ssh -t -R 1080 ros2@10.69.98.12 "TEL_PROXY=socks5h://127.0.0.1:1080 bash ros2_ws/src/tel_vision_bringup/scripts/install.sh"
```

- 這就是 VS Code 的「Pi：安裝環境（經筆電上網）」。`-R 1080` 在 Pi 的 `127.0.0.1:1080` 開一個 SOCKS 代理，連線從筆電出去，SSH 一斷就沒了。`install.sh` 的 apt、curl、pip 都走這個代理，可以重複執行（裝好的會跳過）。
- 自己裝別的東西時（例如轉 RKNN 用的 rknn-toolkit2，見 `training/README.md`），一樣先開 `ssh -R 1080 ros2@10.69.98.12`，然後：pip、curl 加 `--proxy socks5h://127.0.0.1:1080`；apt 加 `-o Acquire::http::Proxy=socks5h://127.0.0.1:1080 -o Acquire::https::Proxy=socks5h://127.0.0.1:1080`。pip 走 SOCKS 要有 `python3-socks`（已經裝了）。
- 時鐘慢太多時 HTTPS 的憑證檢查會失敗、apt 會說套件清單「還沒生效」：`install.sh` 會先對時，自己裝的話先跑一次 `install.sh` 或手動 `sudo date -s "…"`。

## 環境

| 項目 | 內容 |
|---|---|
| 板子 | Orange Pi 5（RK3588），NPU 跑 YOLO |
| 系統 | Ubuntu 24.04 aarch64，核心 `6.1.0-1025-rockchip`（ubuntu-rockchip 的原廠核心，NPU 驅動在這裡面） |
| ROS 2 | Jazzy（10/30 裝好） |
| 使用者／工作區 | `ros2`，`~/ros2_ws`（10/30 建好） |
| 主機名稱 | `tel-vision`（10/30 設好） |
| Python | 3.12。Ubuntu 24.04 的 pip 要加 `--break-system-packages`，或用 `--system-site-packages` 建 venv（rclpy 才看得到） |
| 感測器 | RealSense D455（USB 3），往上仰約 25°，安裝位置 ★ 待量（估計值在 `config/led_detector.yaml`） |
| 網路 | 有線、固定 IP `10.69.98.12/24`（10/30 設好，沒有閘道）；roboRIO 是 NT server `10.69.98.2`；定位避障 Pi `10.69.98.11`（11/01 設好） |
| NT client 名稱 | `tel-vision`（定位避障 Pi 是 `tel-nav`） |
| ROS 環境變數 | `ROS_DOMAIN_ID=98`、`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`（ROS 只在本機，見「兩片 Pi 之間」）；寫在 `tel_vision_bringup/config/ros.env`，服務、錄 rosbag、`ros2` 的 `~/.bashrc` 都讀這一份 |
| 開機啟動 | systemd `tel-vision.service`（10/30 建好） |

- 建議原本已經裝好系統的那片當這片（NPU 驅動在現在的核心裡）。ubuntu-rockchip 專案已封存，不會再有核心更新；比賽前不要重灌、不要換核心。
- 程式在電腦的 `C:\competition programs\TEL 2026\TEL-PI\` 寫，`src/` 傳到 Pi 的 `~/ros2_ws/src/`。

## VS Code

用 VS Code 打開 `TEL-PI` 資料夾，`.vscode/` 已經設好（照 TEL-NAV 複製，改成這片的位址、服務名稱和套件）：

- `settings.json`：Pi 的位址 `tel.piTarget`（`ros2@10.69.98.12`）和服務名稱 `tel.piService`（`tel-vision.service`），IP 改了改這裡（VS Code 會把這兩個標成「未知的設定」，不影響）。換行一律 LF：shell 腳本、systemd 檔存成 CRLF，在 Pi 上會執行失敗。
- `tasks.json`（Ctrl+Shift+P →「Tasks: Run Task」）：
  - 「Pi：傳程式（scp）」「Pi：編譯（colcon，Release）」「Pi：傳程式＋編譯」（Ctrl+Shift+B）。這邊都是 Python 套件（`--symlink-install`）：只改 `.py` 傳過去就生效，新增檔案、launch、config、entry point 才要重編
  - 「Pi：安裝環境（經筆電上網）」
  - 「Pi：傳模型（models/*.rknn）」：傳到 Pi 的 `~/models/`（yolo_aim.yaml 的 `model_path` 指到那裡）
  - 「Pi：重新啟動服務」「Pi：看 log」「Pi：溫度與 CPU 頻率」
  - 「Pi：賽前檢查」（`scripts/prematch_check.sh`）
  - 「Pi：端到端測試（LED）」「Pi：端到端測試（YOLO，FRC 測試模型）」「Pi：端到端測試（自訂參數）」（`scripts/e2e_test.sh`，見「測試方式」）
  - 「Pi：錄 rosbag」「Pi：錄 rosbag（含影像）」
  - 「電腦：跑核心邏輯測試（pytest）」：`src` 和 `training`；要先 `pip install pytest pyntcore==2026.2.2`（這台筆電 10/30 裝好了）。`training/` 的訓練環境另外在 `training/.venv`（`training/README.md`）
- 這台筆電的 SSH 金鑰（`~/.ssh/id_ed25519`）已經放進 Pi 的 `ros2` 和 `photon`。換一台電腦的話（PowerShell；`photon` 的密碼印在登入前的說明裡）：

  ```powershell
  ssh-keygen -t ed25519
  type $env:USERPROFILE\.ssh\id_ed25519.pub | ssh photon@10.69.98.12 "sudo tee -a /home/ros2/.ssh/authorized_keys >/dev/null"
  ```

- `scp` 不會刪 Pi 上的舊檔：改名或刪掉的檔案，Pi 上要自己刪。傳檔改用 git 的話，再改 tasks.json。
- scp 傳過去的檔案沒有執行權限，所以腳本一律用 `bash 腳本.sh` 執行（tasks、systemd 都是這樣寫的）。

### 這片 Pi 壞了要重裝

SD 卡壞掉、要燒新的映像時（燒 PhotonVision 的 Orange Pi 5 映像或 ubuntu-rockchip 原版都可以；核心要是有 NPU 驅動的 `6.1.0-*-rockchip`）：

1. 用映像原本的帳號（`photon` 或 `ubuntu`）建 `ros2`，放進筆電的金鑰：

   ```bash
   sudo useradd -m -s /bin/bash -G sudo,video,render,plugdev,systemd-journal ros2
   echo 'ros2 ALL=(ALL) NOPASSWD: ALL' | sudo tee /etc/sudoers.d/010_ros2-nopasswd && sudo chmod 440 /etc/sudoers.d/010_ros2-nopasswd
   sudo install -d -m 700 -o ros2 -g ros2 /home/ros2/.ssh
   sudo install -m 600 -o ros2 -g ros2 ~/.ssh/authorized_keys /home/ros2/.ssh/authorized_keys
   ```

2. 改 IP 和主機名稱。改錯會連不上：先加一個 3 分鐘後自動復原的保險，新位址連得上再取消（10/30 就是這樣改的）：

   ```bash
   sudo nmcli con add type ethernet ifname end1 con-name tel-end1 ipv4.method manual \
     ipv4.addresses "10.69.98.12/24,<原本的位址>" ipv6.method disabled connection.autoconnect-priority 10
   sudo systemd-run --unit=tel-net-rollback --on-active=180 /usr/bin/nmcli con up <原本的設定名稱>
   sudo systemd-run --on-active=2 /usr/bin/nmcli con up tel-end1
   # 從筆電 ssh 10.69.98.12 連得上之後：
   sudo systemctl stop tel-net-rollback.timer
   sudo nmcli con delete <其他會自動連線的設定>     # nmcli con show 看
   sudo nmcli con mod tel-end1 ipv4.addresses 10.69.98.12/24 && sudo nmcli dev reapply end1
   sudo hostnamectl set-hostname tel-vision        # /etc/hosts 也加 127.0.1.1 tel-vision
   ```

3. `ssh ros2@10.69.98.12 mkdir -p ros2_ws` → VS Code「Pi：傳程式（scp）」→「Pi：安裝環境（經筆電上網）」（含 NPU 的 librknnrt、rknn-toolkit-lite2）→「Pi：傳程式＋編譯」→「Pi：傳模型」（TEL 的 `.rknn`；FRC 的測試模型在 `../_backup/pi-frc-2026-10-30/` 的 tar 檔裡）→「Pi：重新啟動服務」。

## 不能改的原則

- roboRIO 是唯一融合位姿、做決策和瞄準的地方。這片只送「帶擷取時間的量測」（指定格、偏角）。
- 這片離線時 roboRIO 照樣跑：指定格還沒鎖定就不射 TEL，瞄準只用幾何目標角。所以可以一部分一部分接上去測。
- 時間一律用 NT server 時間（秒），換算見「時間」。
- 座標系跟 roboRIO 一樣：原點在作業區「靠操作區、右手邊」的角落，+x 朝九宮格板，+y 朝左，θ 逆時針為正，0 = 車頭朝九宮格板。
- 位姿用 roboRIO 的融合位姿 `/rio/pose`（這片沒有 AMCL），不跟定位避障 Pi 要。
- 直接跟 roboRIO 溝通，不經過定位避障 Pi 轉送。
- LED 判斷不出來就送 −1，不要猜（判斷錯的話，射 TEL 的球全部白費）。

## 時間

ROS 的時間戳是系統時鐘，ntcore 是另一個時鐘，不能直接相加。先在 ROS 時鐘裡算「這張影像多舊」，再換成 NT server 時間：

```python
age   = (node.get_clock().now() - Time.from_msg(img.header.stamp)).nanoseconds / 1e9
off   = inst.getServerTimeOffset()            # µs；None = 還沒跟 roboRIO 同步
t_srv = (ntcore._now() + off) / 1e6 - age     # /pi/vision/aim 的「擷取時間」（秒）
```

- `off` 是 None 時不要送，連上 roboRIO 之後才開始送。
- `/rio/pose` 的時間已經是 NT server 時間：保留最近約 1 s，投影 LED ROI 時用影像的 `t_srv` 內插出拍照當下的位姿。車子轉得快（ω 超過約 1 rad/s ★）的幀不投票，位姿差一點 ROI 就偏掉了。vision_bridge 收到時就把時間換成 ROS 時間、發到 `/tel/rio_pose`，所以 led_detector 直接用影像的 header.stamp 內插（見「這片 Pi 上的 ROS topic」）。
- 時間換算寫成純 Python 模組（`tel_vision_bridge/nt_time.py`），跟 TEL-NAV 的那份一樣，改一邊就同步改另一邊。10/30 先寫在這邊；TEL-NAV 還沒有，它的第 2 部分直接複製這一份。
- 每秒在 ROS 上發一次 `/tel/server_time_offset`（std_msgs/Float64，NT server 時間 − ROS 時間，秒），rosbag 一起錄，賽後才能跟 roboRIO、定位避障 Pi 的紀錄對齊。
- pyntcore 只在連上 roboRIO 時對時一次（之後不重算；10/31 實測筆電和這片的時鐘差約 42 ppm，8 分鐘就差 20 ms），所以 vision_bridge 每 30 s 另開一個短暫的 NT client（`tel-vision-sync`，約 1 s）重新量時差，主 client 不用斷線、比賽中也會修（`nt_time.py` 的 `ServerTimeResync`，TEL-NAV 照抄；10/31 第一版每 60 s，11/01 照使用者的規格改）。防呆：用最近 3 次量測的中位數（不到 3 次不修正），跟中位數差超過 20 ms 的不採用（連續 3 次都一樣才接受）；小步：每秒最多改 1 ms，NT server 時間不會往回跳；主 client 重連（時差變了）就從頭來。`/pi/vision/aim` 的擷取時間、`/tel/rio_pose` 的時間戳、`/tel/server_time_offset` 都用修正後的；狀態每秒發在 `/tel/server_time_resync`。log「NT 重新對時：累積修正 … ms（連上 … s，約 … ppm）」10 分鐘印一次，ppm 就是兩邊時鐘本身的漂移速度；量到跳太多（不採用）、量不到時 WARN。「Pi：賽前檢查」的「NT 時鐘漂移」是修正後剩下的誤差，下一行印累積修正（見「待確認」）。roboRIO 的 NT 連線列表每 30 s 會多一個 `tel-vision-sync` 連上又斷線。

## 兩片 Pi 的介面

| | Topic |
|---|---|
| 這片送 | `/pi/vision/heartbeat`（int，每次加一，10 Hz）、`/pi/vision/designated`、`/pi/vision/aim` |
| 這片收 | `/rio/phase`、`/rio/aim/target`、`/rio/pose` |
| 定位避障 Pi 送（這片不要送） | `/pi/heartbeat`、`/pi/lidar/pose`、`/pi/nav/cmd_vel`、`/pi/nav/status`、`/pi/opponents` |

- roboRIO 把兩片的 heartbeat 分開判斷。這片離線時：指定格還沒鎖定就不射 TEL（NT 上留著的舊值不採用），瞄準只用幾何目標角；定位和 Nav2 不受影響。
- 開機和每場開始（`/rio/phase` 第一次變成 DRIVE）時，先送 −1、投票重來，上一場或測試時的結果不能留著。每場結束（DISABLED、DONE）也送 −1（10/31 對接測試後加：roboRIO 重開、這片重新連上時，ntcore 會把最後送的值再送一次）。
- 細節（陣列順序、單位、pyntcore 範例）以 ORANGE_PI_NT.md 為準。

## ORANGE_PI_NT.md 裡最容易出錯的幾條

- `/pi/vision/aim` 的目標編號 = 欄 × 4 ＋ 排（排 3 = TEL），跟 `/rio/aim/target` 一樣；偏角是相對相機朝向的**水平方位角**、往左為正。相機仰 25°，不能直接用 atan((cx − u)／fx)（10/30 使用者同意改，ORANGE_PI_NT.md 也改了；計畫書 `plan.md` 還是舊的寫法）。YOLO 只量 `/rio/aim/target` 指定的那一格。
- `/pi/vision/aim` 要 `sendAll=True`，每次 `set()` 後 `flush()`。
- 三個 publisher（heartbeat、designated、aim）都設 `periodic=0.005`：`flush()` 有 5 ms 的限速，上一個 flush 不到 5 ms 又 flush 時這次不送，值要等 publisher 的 periodic（預設 0.1 s）才出去。heartbeat 和偏角各自 flush，會撞在一起：heartbeat flush 完 1–3 ms 後送的偏角，Pi 上量到晚 167–198 ms（筆電 78–188 ms），改了之後 Pi 上 7–19 ms（筆電約 16 ms，Windows 的計時器 15.6 ms 一格）。緊接著送（沒有間隔）的話會跟 heartbeat 一起送出去，不會晚，所以 `test_nt_link.py` 隔 2 ms 才送。periodic 到了也只送有變的值，流量不會變多；e2e 的數字見「進度」。（11/01 TEL-NAV 寫 nav_bridge 時發現，這條和下面兩條同一天改）
- `/pi/vision/designated` 設 `keepDuplicates=True`：ntcore 不送「跟上次送出去的一樣」的值，而且重連後還是拿斷線前送出去的比（重連時重送的那一筆不算）。不加的話，roboRIO 重開、這片沒重開時：斷線前送過 2、斷線時送 −1（重連時重送 −1），重開後又判斷出 2 會送不出去，roboRIO 讀到 −1、不射 TEL（筆電上重現過）。`send_designated` 自己會擋重複的，不會多送。
- `VisionNtLink.close()` 會把每個 publisher、subscriber 關掉：NetworkTableInstance 刪掉再開新的時，新的會用到一樣的 handle 編號，舊的物件晚一點才被回收（`self.clock` 的 lambda 參照 self，要等循環回收）的話會把新的關掉，電腦上的測試會偶發失敗。測試裡重開 server 時，舊的 subscriber 也要先設成 None 再開新的。
- 訂閱 `/rio/pose` 要 `sendAll=True`、`periodic=0.02`（NT4 的 server 預設每 100 ms 才送一次，不然只收得到 100 ms 一筆），`/rio/aim/target`、`/rio/phase` 也用 0.02。
- `/pi/vision/designated`：6 幀中至少 4 幀同一格才送；判斷不出來送 −1。roboRIO 到射擊點時讀一次就固定下來。
- YOLO 在 AIM 和 SHOOT 都要跑（連射同一格時是 SHOOT，roboRIO 還是會用相機確認車頭沒跑掉）；LED 從開賽（第一次出現 DRIVE）開始判斷。

## 這片 Pi 上的 ROS topic（vision_bridge，第 2 部分）

vision_bridge 是唯一碰 NT 的節點，其他節點只跟它講 ROS（只在這片 Pi 上）。完整的說明在 `src/tel_vision_bridge/tel_vision_bridge/vision_bridge.py` 開頭。

| Topic | 型別 | 誰送 | 內容 |
|---|---|---|---|
| `/tel/phase` | std_msgs/String（latched） | vision_bridge | `/rio/phase` 的階段：DISABLED、IDLE、DRIVE、AIM、SHOOT、DONE |
| `/tel/match_id` | std_msgs/Int32（latched） | vision_bridge | 每場開始加一（0 = 開機後還沒開始過） |
| `/tel/aim_target` | std_msgs/Int32（latched） | vision_bridge | `/rio/aim/target`（−1 = 沒有） |
| `/tel/rio_pose` | geometry_msgs/PoseStamped | vision_bridge | `/rio/pose` 的每一筆（50 Hz），時間戳換成 ROS 時間，frame_id `map` |
| `/tel/server_time_offset` | std_msgs/Float64 | vision_bridge | 1 Hz，NT server 時間 − ROS 時間（秒） |
| `/tel/nt_connected` | std_msgs/Bool | vision_bridge | 1 Hz，有沒有連上 roboRIO |
| `/tel/server_time_resync` | std_msgs/String（JSON） | vision_bridge | 1 Hz，重新對時的狀態：correction_ms（累積修正）、since_s（主 client 對時後幾秒）、ppm、last_sample_s（上次量到幾秒前）、samples、rejected、failed、period_s（`nt_time.py` 的 `ServerTimeResync.status`） |
| `/tel/vision/designated` | std_msgs/Int8 | led_detector（第 3 部分） | 投票結果 −1、0、1、2 |
| `/tel/vision/led_debug` | std_msgs/String（JSON） | led_detector | 判斷時每一幀一筆：狀態、三個 ROI 的分數、紅光偏移（offsets）、位姿、最近 6 幀、目前結果（欄位見 `led_detector.py` 開頭）；rosbag 會錄到 |
| `/tel/vision/aim` | geometry_msgs/PointStamped | yolo_aim（第 4 部分） | header = 影像的 header（stamp = 拍照的時間）；point.x = 目標編號；point.y = 水平方位角（rad，往左為正，`aim_select.py`）；point.z = 目標格那個框的分數（用別的洞推的是 0） |
| `/tel/vision/aim_debug` | std_msgs/String（JSON） | yolo_aim | 跑 YOLO 時每一幀一筆：status（found、neighbors 才送）、配到幾個洞、yaw、pred_yaw（照位姿應該在的方位角）、shift_deg（整片洞跟預測位置差幾度）、偵測框、各段時間（欄位見 `yolo_aim.py` 開頭）；rosbag 會錄到 |
| `/yolo_aim/debug_image` | sensor_msgs/Image | yolo_aim | `debug_image: true` 才送（約 10 Hz）：畫上偵測框（目標格紅色）和預測的洞（黃色小圓）；不在 `/tel/` 底下，rosbag 不錄 |
| `/camera/camera/color/image_raw`、`…/camera_info` | sensor_msgs/Image（rgb8）、CameraInfo | realsense2_camera（namespace、名稱都是 `camera`） | 1280×720、30 fps；led_detector、yolo_aim 都吃這一路。`…/image_raw/compressed`（JPEG）有人訂閱才壓縮，錄 rosbag 用 |
| `/led_detector/debug_image` | sensor_msgs/Image | led_detector | `debug_image: true` 才送（約 10 Hz）：畫上 ROI，練習時用 Foxglove 看對不對準；不在 `/tel/` 底下，rosbag 不錄 |

- latched（TRANSIENT_LOCAL）的三個 topic：晚開的節點也拿得到目前的值，訂閱的 QoS 也要設 `TRANSIENT_LOCAL`（照 `fake_vision.py`）。命令列要兩個選項都加才看得到：`ros2 topic echo --once --qos-reliability reliable --qos-durability transient_local /tel/match_id`。
- **每場開始**＝開機後、DISABLED 或 DONE 之後、或換半場之後，第一次出現 DRIVE（開機時已經在 AIM／SHOOT 也算，例如比賽中 Pi 重開）。roboRIO 的迴圈裡沒有指令回報時就送 IDLE，指令交接的空檔也會短暫出現，所以 IDLE 不算結束。每場開始時 vision_bridge 先送 −1 到 NT，再把 `/tel/match_id` 加一；每場結束（DISABLED、DONE、換半場）也送 −1 到 NT（10/31 加：不然 roboRIO 重開、這片重新連上時，ntcore 會把這一場的結果再送一次，下一場開始前 roboRIO 讀到的是舊的；10/31 用真的 Pi 連跑兩場模擬確認過，改之前第二場 disable 時讀到 2，改之後是 −1）。roboRIO 手動期間按射擊時一開始就是 AIM，也算一場新的（先送 −1、重新判斷）：roboRIO 那時已經不用指定格，沒有影響。
- **led_detector（第 3 部分）要照這個約定**：`/tel/match_id` 變了就投票重來，並馬上送 −1；之後投票結果改變時送一次。vision_bridge 只在比賽中（每場開始到 DISABLED／DONE）轉送，上一場的結果不會帶到下一場。roboRIO 到射擊點（AIM）後會等 LED 判斷（`MatchAuto.isSettled()`，最多等 `designatedWaitSec`），判斷出來就讀一次固定下來（`shootingCommand()`）：所以到 AIM 還沒判斷出來就繼續投票，判斷出來後才固定。第 3 部分照這個做了（`led_voter.py` 的 `LedMatchState`）。
- **影像要用 reliable 訂閱**（depth 1，只留最新一張）：Pi 上只有 Fast DDS，1280×720 的影像用 best effort（`SENSOR_DATA`）訂閱，每秒 30 張只收到約 7 張（一張影像切成很多片傳，掉一片整張就丟了），reliable 收到 30 張（10/30 實測）。yolo_aim 也一樣；`realsense.yaml` 也不要把影像的 QoS 改成 `SENSOR_DATA`。
- **yolo_aim（第 4 部分）**：只量 `/tel/aim_target` 那一格，在 AIM、SHOOT 時送；vision_bridge 換成 NT server 時間後送出（sendAll、每筆 flush）。時間戳超過 0.5 s 前（或沒填）的不送。不在 AIM／SHOOT 時不訂閱影像（收影像本身就要約三分之一顆核心），離開超過 1 s 才取消（指令交接時會短暫出現 IDLE）；進 AIM 到第一幀結果約 70–110 ms。選框用 `/tel/rio_pose` 預測 12 個洞在畫面上的位置，跟偵測框對齊（整片洞一起偏最多 5°），細節在 `aim_select.py` 開頭。相機位置、板子位置讀 `led_detector.yaml`（跟 LED 同一份）。
- `/tel/rio_pose` 給 led_detector 存進 `PoseBuffer`（`tel_vision_bridge/pose_buffer.py`）：用影像的 header.stamp 內插拍照當下的位姿（θ 跨 ±π 也對；掉資料超過 0.1 s 不內插；最多往後外插 0.05 s），`yaw_rate()` 算那一刻的角速度。

## 兩片 Pi 之間

- **預設不直接通訊。** 這片要的資料（比賽階段、瞄準目標、位姿）都從 roboRIO 來。ROS 設成只在本機（`LOCALHOST`），不會有跨板的 DDS 問題。
- 以後真的要互傳（用 ROS 2），照 `../TEL-NAV/HANDOFF.md`「兩片 Pi 之間」：`ROS_STATIC_PEERS` 填對方 IP、chrony 對時（這片當 client：`server 10.69.98.11 iburst`，等不到同步也照樣啟動）、只傳結果，先寫進兩個交接檔。
- 練習時想在電腦上看影像和偵測結果：Pi 上開 `foxglove_bridge`（已經裝了），電腦用 Foxglove 連 `ws://10.69.98.12:8765`。比賽時不要開（傳影像很吃 CPU 和網路）。注意 `LOCALHOST` 只限制 ROS 的 DDS，foxglove_bridge 是自己開 WebSocket，從電腦連得到。

## 效能

- 裝散熱片＋風扇。RealSense、YOLO 前後處理一起跑時，看溫度和 CPU 頻率有沒有掉（`/sys/class/thermal/thermal_zone*/temp`、`/sys/devices/system/cpu/cpufreq/policy*/scaling_cur_freq`）。
- 影像不經 NT 傳、也不跨板傳；NT 只送結果。
- YOLO 只在 AIM、SHOOT 跑；LED 到 AIM 固定之後就停止判斷。
- vision_bridge 本身約占一顆核心的 4%、記憶體 77 MB（10/30，閒著時）；溫度約 40 °C（沒有負載）。
- led_detector 約占一顆核心的 37%、記憶體 167 MB（10/30，合成影像 1280×720、30 fps）：大部分花在收影像，判斷一幀只要約 3 ms；到 AIM 固定之後不判斷，但影像照收。那時整片 Pi 約 16%（含測試用的 fake_camera 55%），溫度 48 °C。沒接相機時 realsense 節點 0.2%。真的相機（錄 rosbag 時還有 JPEG 壓縮）還沒量；CPU 不夠時 `realsense.yaml` 可以改 848×480，但遠處的燈條會更細，要重新確認判斷得出來。
- yolo_aim（10/30，FRC 的 fuel 模型 yolo11n、合成影像 30 fps，fake_rio `--aim-pose`）：每一幀前處理 1.9 ms、NPU 21.8 ms（中位數，最慢 50 ms）、後處理 1.1 ms、選框 1.0 ms；拍照到算完 89 ms（含 fake_camera 故意加的 30 ms），roboRIO 收到時 78–167 ms 前。NPU 用 1 顆核心：3 顆一起沒有比較快（±3 ms），預設 `npu_core: 0`，另外兩顆留著。記憶體 260 MB。
- 一起跑時（AIM／SHOOT，一顆核心的 %）：yolo_aim 48%、led_detector 45%、vision_bridge 20%，整片 Pi 25%（含 fake_camera 68%）。最吃的情況（LED 一直判斷不出來，AIM 時還在判斷）：led_detector 50%、yolo_aim 50%，最高 62 °C，CPU 沒降頻（小核 1.8 GHz、大核 2.26–2.35 GHz）。不在 AIM／SHOOT 時 yolo_aim 不收影像（約 0–20%，平均含剛離開 AIM 那 1 秒）。真的相機＋realsense 節點還沒量。
- 第 5 部分的端到端測試（10/30，每次都印這些）跟上面一致：YOLO 模式 AIM／SHOOT 時 yolo_aim 50–52%、led_detector 45–49%、vision_bridge 17–21%，整片 25–26%，最高 61 °C，沒降頻。yolo_aim 沒有模型、不收影像時也有 15–20%：收 `/tel/rio_pose`（50 Hz）和 camera_info（30 Hz）在 rclpy 就這麼多（見「待確認」）。

## 套件結構

```
TEL-PI/
  README.md                     給隊員看的：啟動、測試、看 log、賽前檢查（人工的清單也在這裡）
  .vscode/                      VS Code 設定和 tasks（見「VS Code」）
  pytest.ini                    電腦上跑測試用（不會傳到 Pi）
  src/                          → Pi 的 ~/ros2_ws/src/
    tel_vision_bringup/
      launch/vision.launch.py     整套程式：vision_bridge、RealSense、led_detector、yolo_aim（nt_server:=… 改 NT server 的位址；
                                  camera:=false 不開相機；yolo_config:=… yolo_aim 多載入一個參數檔）
      config/ros.env              ROS_DOMAIN_ID、ROS_AUTOMATIC_DISCOVERY_RANGE
      config/realsense.yaml       RealSense：只開彩色，固定曝光／增益／白平衡 ★
      config/led_detector.yaml    相機的安裝位置 ★、燈環／板子的位置 ★、判斷的門檻（yolo_aim 也讀這份的相機和板子）
      config/yolo_aim.yaml        模型（model_path，現在是空的）、類別、門檻、選框、九宮格洞的高度 ★
      config/yolo_aim_frc_fuel.yaml  測試用：FRC 的 fuel 模型（還沒有 TEL 模型時測流程，比賽不要用）
      systemd/tel-vision.service  開機啟動（install.sh 裝到 /etc/systemd/system/；KillMode=mixed）
      systemd/90-tel-logind.conf  RemoveIPC=no：ssh 登出時不要刪掉 ros2 的共享記憶體（install.sh 裝到 /etc/systemd/logind.conf.d/，
                                  重開機生效；11/12，見「待確認」）
      scripts/install.sh          環境安裝（見「怎麼上網」）
      scripts/start_vision.sh     服務執行的指令（手動測試也可以用）
      scripts/record_bag.sh       錄 rosbag（--images 含影像）
      scripts/e2e_test.sh         一鍵端到端測試（led／yolo；rio = 接筆電上的 roboRIO 模擬，見「測試方式」）
      scripts/prematch_check.sh   賽前檢查
      tel_vision_bringup/
        checks.py                 端到端測試、賽前檢查的判斷（純 Python：讀溫度／CPU 頻率／USB、LED／YOLO 的結果對不對…）
        e2e_collect.py            端到端測試的紀錄和總結（e2e_test.sh 開的節點）
        prematch_check.py         賽前檢查（rclpy＋另一個 NT client）
      test/                       pytest（checks.py；電腦和 Pi 上都能跑）
    tel_vision_bridge/
      tel_vision_bridge/
        nt_time.py                NT server 時間換算（跟 TEL-NAV 的一樣）
        pose_buffer.py            /rio/pose 的緩衝、內插、角速度（給 led_detector）
        match_state.py            /rio/phase、每場開始的判斷
        nt_link.py                NT 的 topic 和收送（pyntcore，不依賴 rclpy）
        vision_bridge.py          ROS 節點
        fake_rio.py               假的 roboRIO（測試用；--aim-pose：AIM 時停在射擊點對著目標）
        fake_vision.py            假的 led_detector＋yolo_aim（測試用）
      test/                       pytest（電腦和 Pi 上都能跑）
    tel_vision/                   led_detector（第 3 部分）、yolo_aim（第 4 部分）
      tel_vision/
        camera_model.py           相機的投影（針孔模型、相機裝在車上的位置）
        led_rings.py              三個 TEL 燈環的位置、ROI、分數、每一幀的判斷
        led_voter.py              投票（6 幀中 4 幀，DesignatedCellVoter）、每場重來、到 AIM 固定
        led_detector.py           LED 指定格的 ROS 節點
        yolo_detect.py            YOLO 的前處理（letterbox）、後處理（rknn_model_zoo／ultralytics 兩種輸出、NMS）
        aim_select.py             12 個洞的位置、哪個框是目標格、水平方位角
        rknn_model.py             NPU（rknn-toolkit-lite2）包一層
        yolo_aim.py               YOLO 瞄準的 ROS 節點
        synthetic.py              合成影像：三個燈環（LED 測試）、整片九宮格板（yolo_aim 測試、fake_camera）
        fake_camera.py            假的 RealSense：照 /tel/rio_pose 畫燈環或整片板子（測試用）
      test/                       pytest（電腦和 Pi 上都能跑）
  models/                       YOLO 權重（.pt）、轉好的 .rknn；README.md 記每一版的資料集、分數、NPU 執行環境的版本
  training/                     拍照、標註、訓練、轉 RKNN 的說明（README.md）和腳本（在電腦上跑；.venv 是這台筆電的訓練環境）
  plan.md                       計畫書
```

- 核心邏輯（時間換算、位姿內插、ROI 投影、投票、YOLO 前後處理、選框、偏角，還有端到端測試、賽前檢查的判斷）寫成不依賴 rclpy 的純 Python 模組，ROS 節點只做包裝。這樣在沒有 ROS 的電腦上也能測。`training/` 的腳本也用同一份 `yolo_detect.py`（letterbox、解框），電腦上量的跟 Pi 上跑的一樣。
- `scripts/`、`systemd/` 直接從 `src` 執行，Pi 上還沒編譯也能用（`e2e_test.sh`、`prematch_check.sh` 例外：它們開的 `e2e_collect`、`prematch_check` 是 tel_vision_bringup 的 entry point，要先編譯）。
- 資料集（照片、標註）放 Roboflow，不放進這個資料夾。

## 分成 5 個部分

估計用量以「把 roboRIO 剩下的程式全部寫上去」那一次當 1 份（約 810 萬加權 token），每項可能差正負一半。建議每 1–2 個部分開一個新對話：1＋2、3、4、5。

| # | 部分 | 重點（細節見 plan.md） | 估計 |
|---|---|---|---|
| 1 | 環境與骨架 | 3 個套件、安裝腳本（apt：realsense2-camera；pip：pyntcore 等）、固定 IP、主機名稱、ROS 環境變數、systemd 開機啟動、錄 rosbag 腳本、傳檔方式（VS Code 設定照 TEL-NAV 複製） | 0.1 |
| 2 | vision_bridge | `/pi/vision/heartbeat` 10 Hz；`/rio/phase`、`/rio/aim/target` 轉成 ROS topic 給其他節點開關；`/rio/pose` 緩衝與內插；送 `/pi/vision/designated`、`/pi/vision/aim`（時間換算、sendAll、flush）；開機和每場開始送 −1；`/tel/server_time_offset`；用假的 roboRIO（pyntcore NT server）測 | 0.1 |
| 3 | LED 指定格 | RealSense 只開彩色、固定曝光／增益／白平衡；用 `/rio/pose`（擷取時間內插）把三個 TEL 燈環投影成 ROI；ω 大的幀不投票；最亮的要是另外兩個的 2 倍；6 幀中 4 幀投票；到射擊點（AIM）後固定；判斷不出來送 −1 | 0.2 |
| 4 | YOLO 瞄準 | 資料集與標註說明（Roboflow，依場次切訓練／驗證）、訓練腳本（電腦）、轉 RKNN（x86 電腦上的 rknn-toolkit2）、NPU 推論節點（rknn-toolkit-lite2，要有 Python 3.12 版）、偏角 = 水平方位角（相機沒仰時 = atan((cx − u)／fx)，10/30 改）；只在 AIM、SHOOT 跑；模型版本記在 `models/` | 0.35（實測後修改再加 0.15–0.25） |
| 5 | 整合與文件 | 一鍵啟動、依階段開關、端到端測試工具、README、賽前檢查（heartbeat、溫度、曝光設定） | 0.1 |
| — | 上實車除錯 | 每個問題（貼錯誤訊息、在新對話裡） | 0.05–0.1 |

## 測試方式

- Claude 的工作環境沒有 ROS：能跑純 Python（核心邏輯、NT 那一半用 pyntcore 測），ROS 的部分要在 Pi 上驗證。
- 電腦：VS Code「電腦：跑核心邏輯測試（pytest）」（11/01 ntcore 修正後 236 項）。`test_nt_link.py` 會在本機開一個 NT server 實際收送（沒有 pyntcore 時跳過）。Pi 上也能跑：`cd ~/ros2_ws/src/tel_vision_bridge && python3 -m pytest test`，`tel_vision`（約 50 s）、`tel_vision_bringup` 一樣（42＋157＋30 = 229 項；電腦多的 7 項是 `training/`）。用 `ssh ros2@10.69.98.12 "…"` 直接下指令時要先 `source ~/ros2_ws/install/setup.bash`（互動的終端機 `~/.bashrc` 已經載入），不然 `tel_vision` 的測試找不到 `tel_vision_bridge`。
- **一鍵端到端測試（第 5 部分，10/30）**：下面「沒有 roboRIO 時」「LED」「YOLO」三個終端機的步驟寫成 `scripts/e2e_test.sh`（VS Code「Pi：端到端測試（LED）」「（YOLO，FRC 測試模型）」「（自訂參數）」）：

  ```bash
  bash ~/ros2_ws/src/tel_vision_bringup/scripts/e2e_test.sh led    # fake_rio 繞圈轉＋fake_camera 三個燈環，60 秒
  bash ~/ros2_ws/src/tel_vision_bringup/scripts/e2e_test.sh yolo   # fake_rio --aim-pose＋整片板子和黃色的球＋FRC fuel 模型
  # 選項：-d 秒數、-c 格（-1 = 都不亮）、--aim-pose（led 也用）、--yolo-config 檔名、--no-markers、fake_camera 的 名稱:=值
  bash … e2e_test.sh yolo -d 40 yaw_error_deg:=2.0
  bash … e2e_test.sh yolo --yolo-config /home/ros2/models/test/yolo_aim_synth.yaml --no-markers   # 合成資料的模型
  ```

  停服務 → 開 launch（`nt_server:=127.0.0.1 camera:=false`）、fake_camera、`e2e_collect` → 等每個 topic 都找到送的節點（`e2e_collect` 寫 `ready`，約 5 秒）才開 fake_rio → 時間到關節點、確認沒有留下的、開回服務 → 印總結，最後一行 PASS／FAIL（結束碼 0／1）。Ctrl+C 中途停也會關乾淨、開回服務。紀錄在 Pi 的 `~/e2e/日期時間_模式/`（`report.txt` 總結、`data.json` 收到的原始資料、各程式的 log），只留最近 20 次。
  總結的判斷在 `checks.py`：fake_rio 的總結照抄；LED：亮的那格和 −1 以外的值一次都不行、每一場幾秒判斷出來、到 AIM 時是多少（`--aim-pose` 和 yolo 模式每一場到 AIM 都要判斷出來，繞圈轉的話至少一場）、`led_debug` 的狀態統計和延遲；YOLO（yolo 模式）：找到目標格的比例（< 90% 注意、< 50% NG）、`yaw − pred_yaw` 的中位數要在 −`yaw_error_deg` ± 0.5° 內、`/tel/vision/aim` 有送、各段時間、進 AIM 到第一幀；launch.log（只看 fake_rio 結束前的，之後的斷線是 fake_rio 結束造成的）：節點掛掉、Traceback、ERROR 都 NG，led_detector 每 5 秒收到的影像不到 95% 注意、不到 80% NG；CPU、溫度（到降頻點 NG）、有沒有降頻。
  10/30 在 Pi 上跑過：led（繞圈轉、`--aim-pose`）、yolo（FRC 模型、合成資料的模型、`yaw_error_deg:=2.0` 量到 −1.98°）都 PASS，數字跟第 3、4 部分一樣；故意讓 fake_camera 亮別格（`cell:=1`，後面的 `-p` 蓋過 `-c` 的）→ FAIL（送了錯的格）；經過 `ssh -t` 按 Ctrl+C → 節點都關掉、服務開回來。**先開節點、等接上才開 fake_rio** 是因為：節點一起開的時候 DDS 找到彼此可能要一兩秒，原本照下面的順序先開 fake_rio，有一次 `e2e_collect` 的訂閱還沒接上、漏了第一場（`--aim-pose` 會誤報 FAIL）。
- **跟真的 roboRIO 程式對接（10/31）**：`e2e_test.sh rio` 沒有 fake_rio，roboRIO 換成筆電上的 TEL-RIO 模擬（`./gradlew simulateMatch -PrealPi`，照真實時間跑一場上半場：disable 等 Pi 連上 → 自動 60 s → 手動 10 s）。它經筆電的 SSH 反向通道連進來（`ssh -R 5810:127.0.0.1:5810 ros2@10.69.98.12`，Pi 上 `nt_server:=127.0.0.1`，不用改 Windows 防火牆）。其他跟 yolo 模式一樣（`vision.launch.py camera:=false yolo_config:=yolo_aim_frc_fuel.yaml`＋fake_camera 整片板子和球）；`--stop-at 秒`：開賽後幾秒停掉整套視覺程式（Pi 中途離線）。筆電一鍵（Git Bash）：

  ```bash
  bash TEL-RIO/scripts/pi_link_test.sh -c 2          # 也可以 -c 0／1／-1、-y 2.0（相機多轉 2°）、-s 12（開賽 12 秒停掉 Pi）
  bash TEL-RIO/scripts/pi_link_test.sh --all         # 標準的 7 種，約 20 分鐘
  ```

  VS Code「電腦＋Pi：對接測試（roboRIO 模擬，亮 2）」「（自訂參數）」。腳本：開反向通道跑 `e2e_test.sh rio` → Pi 印 `ready` → 筆電跑模擬 → 跑完 touch Pi 的 `~/e2e/rio.done`（Pi 收尾、開回服務）→ 兩邊的總結都印，兩邊都 PASS 才 PASS。roboRIO 那邊的判斷在筆電的 `TEL-RIO/build/pi-link/日期時間_條件/run-11/phase0.md`（Pi 的紀錄也複製到同一個資料夾的 `pi/`），說明在 `TEL-RIO/README.md`「跟真的視覺 Pi 對接測試」。Pi 這邊的總結多一段「roboRIO（筆電上的模擬）」：連線、`/tel/phase`、`/tel/rio_pose` 的頻率（≥ 45 Hz）和晚多少（負的 = 時間換算錯）。LED 只要求有 DRIVE 的場到 AIM 時判斷出來：roboRIO 手動期間按射擊時一開始就是 AIM，vision_bridge 也當成新的一場（先送 −1、重新判斷），不算錯。
- **賽前檢查（第 5 部分，10/30）**：`scripts/prematch_check.sh`（「Pi：賽前檢查」；內容在 `prematch_check.py` 開頭，人工的清單在 `README.md`）。10/30 在 Pi 上跑過：現在的樣子（沒接相機、roboRIO）→ NT 兩項、相機一項 NG，YOLO「注意」（沒有 TEL 模型），約 7 秒；停服務、手動 launch 連 fake_rio（`--nt-server 127.0.0.1`）→ heartbeat 10.0 次/秒、`/rio/pose` 50 Hz OK，fake_rio 還開著 → NG；再多開一個 vision_bridge → 重複的節點、程式數量、heartbeat 跳來跳去（`88, 228, 89, 229…`）三項都抓到。相機那段（USB 3、camera_info 的頻率、realsense 參數跟 `realsense.yaml` 比）只用假的 USB 裝置＋fake_camera 走過程式，還沒在真的相機上跑過。
  10/31 加「NT 時鐘漂移」（NT 那一段，見「待確認」）後在 Pi 上跑過：停服務 → fake_rio ＋ `vision.launch.py nt_server:=127.0.0.1 camera:=false` → 等 vision_bridge 連上 → `prematch_check.sh --nt-server 127.0.0.1` 兩次（隔 37 秒）→ 關掉、開回服務：兩次都 `OK   NT 時鐘漂移 0.0 ms`（±0.05 ms 內）。fake_rio、vision_bridge、新的 client 都是這片 Pi 的時鐘（pyntcore 2026.2.2 的 `ntcore._now()` 在程式剛開時就是 `time.time()`，µs，Pi 和筆電上都量過），所以這個測試只驗證算法、單位和接線，量不出漂移；手動 launch 的 log 不在 journal 裡，所以沒印「連上 roboRIO 多久」。
  兩個時鐘的實測（10/31）：筆電開一個 pyntcore 的 NT server（只聽 127.0.0.1:5810），`ssh -R 5810:127.0.0.1:5810` 讓 Pi 的 127.0.0.1:5810 連到筆電；Pi 上停服務、手動 launch（`nt_server:=127.0.0.1 camera:=false`，不開 fake_rio），每 3 分鐘跑一次 `prematch_check.sh --nt-server 127.0.0.1`，最後把筆電的 NT server 重開（vision_bridge 重連）再跑一次。結果見「待確認」的「NT 只在連上時對時一次」（`/rio/pose` 0 Hz 的 NG 是因為沒有人送，正常）。
  加了重新對時（vision_bridge 每 60 s）之後用同樣的方法跑 4 分鐘：`tel-vision-sync` 每 61 s 連上一次、約 1 s 就斷，主 client 一直沒斷；`/tel/server_time_offset` 每次跳 −2.59／−2.67／−2.46 ms（約 −42 ppm，跟上面一樣）；賽前檢查在連上後 0／106／213 s 是 −0.1／−2.1／−1.7 ms，都 OK（沒有重新對時的話 213 s 時約 −9 ms）；log 印了第一次的「NT 重新對時：修正 -0.1 ms」，之後的 10 分鐘內不印。
  11/01 改版（每 30 s、中位數、防跳、小步）後的驗收（筆電 NT server 連 11 分鐘，再重開一次讓 vision_bridge 重連）：賽前檢查在連上後 0／187／373／560 s 是 −0.3／−2.5／−1.5／−1.6 ms，都 OK（沒修正的話 560 s 時約 −24 ms）；下一行的累積修正 −5.4／−14.4／−22.2 ms（約 −28／−38／−39 ppm，前幾分鐘中位數還在追）。`/tel/server_time_offset` 每秒最多變約 1 ms；`tel-vision-sync` 每約 31 s 連一次、約 1 s，主 client 一直沒斷（heartbeat 9.5–10.5 次/秒）。NT server 重開、重連後約 97 s 是 −1.3 ms，累積修正從頭算（−2.6 ms、量了 4 次）；重連那一下直接用主 client 新對的時差（這次跳了約 3 ms，斷線期間本來就不送），之後再小步修正。
- **沒有 roboRIO 時**：Pi 上開三個終端機（`ssh ros2@10.69.98.12`），先 `sudo systemctl stop tel-vision.service`：

  ```bash
  ros2 run tel_vision_bridge fake_rio --duration 40                      # 假的 roboRIO（NT server），時間到印總結
  ros2 launch tel_vision_bringup vision.launch.py nt_server:=127.0.0.1   # 或 bash ~/ros2_ws/src/tel_vision_bringup/scripts/start_vision.sh nt_server:=127.0.0.1
  ros2 run tel_vision_bridge fake_vision                                 # 假的 led_detector＋yolo_aim（-p cell:=-1 模擬判斷不出來）
  ```

  `fake_rio` 照 roboRIO 的格式送 `/rio/phase`（一場 13 秒：DISABLED → DRIVE → IDLE → AIM → SHOOT → AIM → SHOOT → DONE，重複）、`/rio/aim/target`、`/rio/pose`（50 Hz），每秒印出收到的 heartbeat、designated、aim。總結檢查 client 名稱、heartbeat 頻率和最長間隔、開機和每場開始的 −1、aim 的時間和目標編號，有問題時結束碼是 1。測完 `sudo systemctl start tel-vision.service`。
- **LED（第 3 部分）沒有相機時**：一樣三個終端機，launch 加 `camera:=false`，fake_vision 換成 fake_camera（照 `/tel/rio_pose` 畫三個燈環、亮一格；參數見 `fake_camera.py` 開頭）：

  ```bash
  ros2 run tel_vision_bridge fake_rio --duration 60
  ros2 launch tel_vision_bringup vision.launch.py nt_server:=127.0.0.1 camera:=false
  ros2 run tel_vision fake_camera --ros-args --params-file \
      ~/ros2_ws/install/tel_vision_bringup/share/tel_vision_bringup/config/led_detector.yaml -p cell:=2
  ```

  fake_rio 印的 designated 每場要先 −1、再變成亮的那格（`cell:=-1` 都不亮 → 一直 −1）。fake_rio 的位姿是繞圈轉，燈環約五分之一的時間在畫面裡，有的場到結束都沒看到（一直 −1 是對的）。一開場燈環就在畫面裡時 0.15 s 內就判斷出來（總結的「第 N 場開始時 designated 回到 -1」只看開始時有沒有先回到 −1，10/30 改過）。led_detector 每 5 秒印收到幾張影像、各種狀態幾幀：影像不到 150 張就是有掉。
- **用錄好的 rosbag 重播給 led_detector**（改相機角度、門檻之後比較結果）：指令在 `led_detector.py` 開頭（只播影像、camera_info、`/tel/rio_pose`、`/tel/phase`、`/tel/match_id`）。10/30 用合成影像錄（JPEG）再重播，判斷結果跟現場一樣。
- **YOLO（第 4 部分）還沒有 TEL 模型時**：用 FRC 的 fuel 模型（偵測黃色的球），fake_camera 畫整片九宮格板、每個洞中間放一顆黃色的球（球的中心就是洞的中心）。fake_rio 加 `--aim-pose`（DRIVE 從起始框開到射擊點，AIM／SHOOT 停在射擊點、車頭對著目標那一欄，左右擺 ±0.5°）：

  ```bash
  ros2 run tel_vision_bridge fake_rio --duration 60 --aim-pose
  ros2 launch tel_vision_bringup vision.launch.py nt_server:=127.0.0.1 camera:=false yolo_config:=yolo_aim_frc_fuel.yaml
  ros2 run tel_vision fake_camera --ros-args --params-file \
      ~/ros2_ws/install/tel_vision_bringup/share/tel_vision_bringup/config/led_detector.yaml \
      -p scene:=board -p markers:=true -p cell:=1        # 加 -p yaw_error_deg:=2.0 模擬相機角度沒量準
  ```

  fake_rio 的總結多檢查 aim 是不是在 AIM／SHOOT 拍的、目標編號對不對（拍照時間前後 0.15 s 內），並印每個目標的偏角範圍。`/tel/vision/aim_debug` 的 `yaw − pred_yaw` 在合成影像上應該約 0（`yaw_error_deg:=2.0` 時約 −2°，就是 roboRIO 會修正的量）。10/30 的結果見「進度」。換目標那一刻 fake_rio 的車頭是一下子轉過去的，會有幾筆「目標 11、偏角 −17°」（照片是轉之前拍的），是對的。
- 腳本裡用 `&` 放到背景的程式會忽略 SIGINT：bash 沒有 job control 時，背景程式的 SIGINT 是 ignore（`/proc/<pid>/status` 的 `SigIgn`），rclpy、launch 不會改回來，`kill -INT` 關不掉（10/30 測試時留下了一個多的 vision_bridge）。腳本裡先 `set -m`（job control）再開背景程式就收得到 SIGINT（10/30 第 5 部分實測）。另外 `ros2 run` 不會把訊號轉給裡面的節點（送 TERM 給它，它自己結束、節點留下），`ros2 launch` 收到 TERM 也是自己先結束、節點留下（第 4 部分測試時，服務重開後跟留下的節點同名、同時在跑）；`ros2 launch` 收到 SIGINT 才會轉給每個節點一次、等它們關好（5 秒沒關再 SIGTERM）。所以腳本裡：背景的節點直接開執行檔（`~/ros2_ws/install/<套件>/lib/<套件>/<執行檔>`），launch 只對它本身送一次 SIGINT（`e2e_test.sh` 就是這樣）。`ros2 node list` 出現兩個同名節點就是有沒關掉的（「Pi：賽前檢查」會抓）。
- roboRIO 端的模擬模式有兩片假的 Pi（`PerceptionIOSim`），SmartDashboard 的 `Sim/VisionPiOnline` 取消勾選＝這片離線，可以先看 roboRIO 的備援。這片接上實車模式後，AdvantageScope 的 `Perception/*`（`VisionPiOnline`）、`Aim/*` 可以看 roboRIO 收到什麼。
- 定位避障 Pi 不用開也能測這片：`/rio/pose` 是 roboRIO 送的。
- 錄 rosbag：「Pi：錄 rosbag」錄 `/tel/` 底下的全部（第 3、4 部分的 topic 也放在 `/tel/` 底下就會自動錄到：LED 投票結果、YOLO 偵測與偏角），「Pi：錄 rosbag（含影像）」再加壓縮過的彩色影像和 camera_info（`/camera/camera/color/image_raw/compressed`、`/camera/camera/color/camera_info`，10/30 實際錄過；改了相機的 namespace 要一起改 `record_bag.sh`）。存在 Pi 的 `~/bags/`，SD 卡剩不到 1 GB 就不錄。影像很佔空間，只在練習時錄。到駁二現場一定要錄一份（含影像，也是 YOLO 的資料）。

## 待確認

- [x] **systemd-logind 的 RemoveIPC：筆電的 ssh 登出 10 秒後，服務的節點互相收不到**（11/12，定位避障 Pi 先查到的，TEL-NAV `HANDOFF.md`「待確認」lifecycle_watchdog「→ None」那一項；這片照做，使用者同意）
  - 原因：Ubuntu 預設 `RemoveIPC=yes`。`ros2` 帳號最後一個登入（筆電的 ssh、VS Code 的 task）結束後 10 秒（`UserStopDelaySec`），logind 停掉 `user@1003.service`，同時把 `ros2` 的共享記憶體（`/dev/shm`、System V IPC）全部刪掉。`tel-vision.service` 也是 `ros2` 跑的，Fast DDS 在本機用共享記憶體傳資料（影像就是這樣從 realsense 傳到 led_detector、yolo_aim）
  - 11/12 在這片上看到的（改之前）：開機後 ssh 結束 16.5 s → 26.5 s `Stopped user@1003.service`，`/dev/shm` 的 fastrtps 檔從 32 個變 0 個，新開的 `ros2 node list --no-daemon` 一個節點都找不到、收不到 `/tel/nt_connected`。**已經在傳的資料也斷**：用 `systemd-run` 開 fake_camera 和 `ros2 topic hz`（系統的服務，不屬於 ssh）一直 30 Hz，ssh 登出 → 212.1 s logind 刪掉共享記憶體 → hz 214.1 s 之後一筆都沒有，服務裡的 led_detector 223 s 又印「沒收到影像」（fake_camera 還在跑）。**`journalctl -u tel-vision.service` 沒有任何錯誤**：這片沒有 watchdog，比賽中會是安靜地斷掉（vision_bridge 的 heartbeat 照送，roboRIO 以為這片在線，但指定格、偏角都不會再更新）。**比賽時插筆電跑賽前檢查、拔掉，10 秒後就會這樣**；只有重開服務或重開機才好
  - 改法：`systemd/90-tel-logind.conf`（`RemoveIPC=no`，跟 TEL-NAV 同一份）由 `install.sh` 第 7 步放到 `/etc/systemd/logind.conf.d/`，要重開機才生效。11/12 Pi 上已經裝好（Pi 沒有網路，用 install.sh 裡同樣的指令手動裝）、重開機。賽前檢查「服務」那段多一項「logind 的 RemoveIPC 關了」（`checks.remove_ipc_check`）
  - 重開機後驗證（11/12）：RemoveIPC `b false`；同樣用 `systemd-run` 開 fake_camera 和 hz、ssh 登出（36.9 s）→ logind 照樣在 47.0 s、59.3 s 停掉 `user@1003.service`，但 `/dev/shm` 的 fastrtps 檔一直是 48 個、hz 到 83 s 都是 30 Hz（47 s 之後 56 筆）、led_detector 沒有再印「沒收到影像」；登出 40 s 後新開的 `ros2 node list --no-daemon` 找得到全部節點、收得到 `/tel/nt_connected`。賽前檢查印 `OK   logind 的 RemoveIPC 關了`。測完把 fake_camera、hz 停掉，服務照常在跑
  - 賽前檢查這行 NG（Pi 重灌後忘了跑 install.sh）：「Pi：安裝環境（經筆電上網）」或 `sudo install -D -m 644 ~/ros2_ws/src/tel_vision_bringup/systemd/90-tel-logind.conf /etc/systemd/logind.conf.d/90-tel-logind.conf`，再 `sudo reboot`（`README.md`「賽前檢查」）
- [ ] 程式怎麼傳到 Pi（目前用 scp，VS Code tasks；改用 git 再改 tasks.json）
- [x] TEL 的照片、模型（11/16–11/18）：D455 接上（要插藍色 USB 3 孔，插得不夠快會先用 USB 2 連上＝480M、640×480）；白平衡 4600→5800（realsense.yaml，使用者比過 4600／5200／5800／6400）；鏡頭仰角 26°（算的：中間射擊點到備用射擊點 12 個洞上下都留最多空間）。錄 3 個場次（playfield-afternoon1／evening2／bright3，每 0.5 秒抽一張共 1730 張，bag 和照片在 `training/bags/`、`training/frames/`），標 200 張（Roboflow object-detection-ruwkz v3：先手標 50 張訓練 tel-v0 預標另外 150 張、人工審核）→ `tel-v1`（Colab 轉 RKNN），`yolo_aim.yaml` 的 `model_path` 指到 `/home/ros2/models/tel-v1.rknn`（使用者同意）。分數、轉檔坑見 `models/README.md`
- [ ] 偏角對不對準要在實車上確認：選框靠 `/tel/rio_pose` 預測 12 個洞的位置，車頭角（或相機的偏角 `camera_yaw_deg`）錯超過約 12° 會整欄配錯（隔壁欄在 17° 外、`max_shift_deg` 5°；超過 5° 就不送）。`/tel/vision/aim_debug` 的 `shift_deg` 一直偏同一邊 = 相機角度或位姿有偏差，可以拿來校正（跟 LED 的 offsets 一起看）
- [ ] yolo_aim 沒有模型、不在 AIM／SHOOT 時也佔一顆核心的 15–20%（收 `/tel/rio_pose` 50 Hz、camera_info 30 Hz，rclpy 就這麼多；10/30 端到端測試量的）：可以改成只在 AIM／SHOOT 才訂閱位姿、camera_info 收到一筆就取消。不急（整片 Pi 最多 25%）
- [ ] 端到端測試只能用假相機：接上 RealSense 後，可以在 `e2e_test.sh` 加「真的相機」的模式（不開 fake_camera、launch 用 `camera:=true`；LED 對不對要自己看亮的是哪一格）
- [ ] fake_rio 看到的 NT client 名稱一直是 `tel-vision@1`（NT4 server 遇到同名的 client 會加 `@1`），vision_bridge 只有一個、一連上就是這樣（10/30 第 5 部分每次都這樣，原因沒查）。roboRIO 只看 topic、不看名稱，不影響；接上 roboRIO 時順便看 AdvantageScope 的 NT 連線列表
- [x] 停服務時三個 Python 節點都被第二次 SIGINT 打斷（log 有 KeyboardInterrupt、`exit code -2`；第 1–4 部分都這樣）：systemd 預設 `KillMode=control-group`，`KillSignal=SIGINT` 送給整個 cgroup，launch 又轉送一次。10/30 `tel-vision.service` 加 `KillMode=mixed`（使用者同意；SIGINT 只送給 ros2 launch，由它轉給每個節點一次，過了 `TimeoutStopSec` 15 秒還沒關的才全部 SIGKILL；代價：launch 本身意外掛掉、節點還留著時，要等 15 秒才重開服務）。之後 12 次停服務，三個 Python 節點都 `finished cleanly`。realsense 節點沒接相機時收到 SIGINT 5 秒還沒關（在等相機的迴圈裡），launch 改送 SIGTERM 才關，停服務約 6 秒：接上相機後再看。服務剛啟動 1 秒內就停的話，ros2 launch 本身還在載入模組，會印一個 KeyboardInterrupt（無害）。終端機手動 `ros2 launch` 按 Ctrl+C 也是 `finished cleanly`（10/30 測過）
- [ ] rknn-toolkit2 已經出到 2.5.0：Pi 上用 2.3.2（FRC 的模型也是 2.3.2 轉的）。要換版本的話 librknnrt、rknn-toolkit-lite2（install.sh）、轉檔用的 rknn-toolkit2（`training/requirements-rknn.txt`）三個一起換，模型重轉
- [x] 偏角送水平方位角（不是 atan((cx − u)／fx)）：相機仰 25°，roboRIO 的 AimHeadingTracker 拿它跟水平方位比（使用者 10/30 同意；ORANGE_PI_NT.md 改了，roboRIO 程式不用改）
- [ ] 相機的安裝位置和角度（★）：估計值在 `config/led_detector.yaml`（前 0.20 m、高 0.50 m、仰 25°、偏 0°）。偏角要準到約 ±1°（起始框）、±2.5°（射擊點）才會投票，差更多就一直送 −1（不會猜錯格）。量好後用 `/tel/vision/led_debug` 的 `offsets` 微調（步驟在 `led_detector.py` 開頭）
- [ ] 九宮格板、TEL 燈環的位置（`config/led_detector.yaml` 的 `board_x`、`board_tilt_deg`、`tel_height` 等 ★，照 TEL-RIO 的 FieldConstants）：到駁二實量
- [ ] RealSense 的參數（`config/realsense.yaml` ★，還沒在相機上試過）：`rgb_camera.exposure` 50（預設 156，單位應該是 0.1 ms，沒查到確定的說法）、`rgb_camera.gain` 16、`rgb_camera.white_balance` 4600.0 的名稱、型別、範圍，接上相機後用 `ros2 param describe /camera/camera rgb_camera.exposure` 看。設好後看 led_debug 的 `scores`：亮的那格要明顯、不要過曝；燈環的 LED 如果是 PWM，看 `dim` 的幀有多少
- [ ] LED 和 YOLO（第 4 部分）共用同一路彩色影像、同一個曝光：要短到燈環以外夠暗，又要讓 YOLO 看得到洞
- [ ] 相機接上後：`lsusb -t` 是 USB 3（5000M）；`ros2 topic list` 有 `/camera/camera/color/image_raw/compressed`（`record_bag.sh --images` 錄這個）；量 CPU（led_detector＋realsense 節點；錄 rosbag 時還要加 JPEG 壓縮）。「Pi：賽前檢查」會看 USB 3、camera_info 約 30 Hz、realsense 的參數跟 `realsense.yaml` 一不一樣（參數名稱不對、值被拒絕都會列出來），第一次接上就跑一次
- [ ] 可以考慮：用 YOLO 找到的 TEL 洞位置檢查 LED 的 ROI 有沒有對準（相機角度、位姿偏掉時提早發現）。yolo_aim 只在 AIM／SHOOT 跑，`aim_debug` 的 `shift_deg` 就是整片洞跟預測位置差多少（10/30 第 4 部分做好了，還沒接到 LED）
- [ ] NT 只在連上時對時一次：pyntcore 連上之後不會重算時差（10/31 對接測試時，模擬的時鐘在 Pi 連上之後才開始走，Pi 算的 NT server 時間一直錯、75 秒都沒有修正；測試工具已經改成時鐘一開始就走）。實車上 roboRIO 的時鐘不會跳，但兩邊時鐘的漂移在連線期間不會被修正，`/pi/vision/aim` 的擷取時間、`/rio/pose` 換成的 ROS 時間都跟著偏。**10/31「Pi：賽前檢查」加了「NT 時鐘漂移」**：新的 NT client（tel-vision-check）剛對時算的「NT server 時間 − ROS 時間」跟 vision_bridge 每秒發的 `/tel/server_time_offset`（同一個量，`nt_time.py` 的 `server_minus`）比，差多少就是 vision_bridge 用的 NT server 時間偏了多少（正的 = roboRIO 的時鐘比 Pi 快）。門檻 ★ 在 `checks.py`（11/01 改成修正後剩下的誤差）：< 5 ms OK、5–10 ms 注意（跟不上）、> 10 ms NG（重新對時沒在做；10 ms × 0.5 rad/s ≈ 0.3°，AimHeadingTracker 只在 ω < 0.5 rad/s 時用相機），注意／NG 時提示看 log 的「NT 重新對時」、重開服務；下一行（`resync_check`）印 `/tel/server_time_resync` 的累積修正（ms、ppm）和上次量到幾秒前（3 個週期沒量到 → 注意）。量到的（步驟見「測試方式」的賽前檢查）：Pi 上 fake_rio 0.0 ms（同一個時鐘，只驗證算法）；筆電當 NT server（`ssh -R 5810`，筆電和 Pi 兩個時鐘）：連上後 0／187／373／560 秒是 −0.4／−7.8／−16.0／−24.1 ms，約 −42 ppm（每分鐘 2.5 ms，約 8 分鐘超過 20 ms），賽前檢查照順序 OK → 注意 → NG；把筆電的 NT server 重開（vision_bridge 重連）後約 95 秒是 −3.9 ms（照 −42 ppm 從重連算是 −4.4 ms，沒重新對時的話會是約 −32 ms），所以斷線重連會重新對時。哪一邊的時鐘不準不知道（Pi 沒有對時；筆電的 ntcore 時間不一定有被 Windows 校正）。機器人上場前通常開著超過 8 分鐘，而且漂移的方向如果是這片快（這次量到的），`/tel/rio_pose` 的時間戳會看起來太舊，差到幾十 ms 時 led_detector 查不到拍照當下的位姿（`PoseBuffer` 最多往後外插 0.05 s），所以改成 vision_bridge 自己定期重新對時（10/31 第一版每 60 s；11/01 照使用者的規格改成每 30 s、中位數、防跳、小步，見「時間」）。**還沒在真的 roboRIO 上看**：接上後「Pi：賽前檢查」的 NT 時鐘漂移要 OK，下一行的 ppm（= roboRIO 和這片的漂移速度）記下來
- [x] ntcore 的 flush 限速、重複值跨過重連（11/01 TEL-NAV 寫 nav_bridge 時發現，這片同一天改，見「ORANGE_PI_NT.md 裡最容易出錯的幾條」「進度」）。重連那條（roboRIO 重開、這片沒重開）只在電腦和 Pi 上用本機的 NT server 測過（`test_nt_link.py`），e2e 的 fake_rio 不會重開：接上真的 roboRIO 後遇到 roboRIO 重開時，看下一場 AdvantageScope 的 `Perception/DesignatedCell` 有沒有變成亮的那格
- [ ] 停服務時 yolo_aim 如果正在 NPU 推論（AIM／SHOOT），rknnlite 會印 KeyboardInterrupt 的 Traceback 和「NPU 推論失敗」，節點照樣 finished cleanly（10/31 對接測試 `--stop-at` 時看到）。不影響；要乾淨的話把 NPU 推論放到另一個執行緒（SIGINT 只打斷主執行緒）
- [ ] 板子傾斜（`board_tilt_deg`）、相機位置（`camera_x`、`camera_y`）TEL-RIO 也有一份（`FieldConstants.boardTiltDeg`、`AimHeadingTracker.cameraPositionOnRobot`，10/31 跟這邊對齊）：到駁二量好兩邊一起改
- [ ] 對接測試只用了筆電上的模擬當 roboRIO：接上真的 roboRIO 後跑一次自動，看 AdvantageScope 的 `Perception/*`、`Aim/*`（判斷照 `TEL-RIO/README.md`「跟真的視覺 Pi 對接測試」那幾項）
- [ ] 這片的降壓模組（5 V 4 A 以上，電池掉到 7 V 仍能穩定輸出）
- [ ] 要不要加 NVMe SSD 放 rosbag（SD 卡剩 7.5 GB）
- [x] 計畫書提到的 `pi_filters.py`（DesignatedCellVoter）：找不到（Pi 上、電腦的 `C:\competition programs` 都沒有；FRC 程式的 `utils/filters.py` 是 KalmanFilter2D／EMAFilter2D，不是同一份），第 3 部分照計畫書自己寫了 `led_voter.py`（10/30）
- [x] fake_rio 總結的每場開始檢查：原本是「開始後 0.5 s 內最後一筆是 −1」，真的 led_detector 一開場就看到燈環時 0.15 s 內就判斷出來，會誤報 NG。改成「開始時已經是 −1，或開始後收到的第一筆是 −1、0.5 s 內收到」（`fake_rio.py` 的 `match_start_check`，測試在 `test/test_fake_rio.py`；使用者 10/30 同意改）
- [x] 哪一片當視覺 Pi：原本裝好系統的這片（使用者 10/30 確認）
- [x] 帳號：新增 `ros2`（10/30）
- [x] Pi 怎麼暫時上網：筆電的 SSH 反向通道（見「怎麼上網」，10/30）
- [x] 這片的固定 IP：`10.69.98.12/24`，沒有閘道（10/30）
- [x] 自動更新：關掉，核心、u-boot、韌體 `apt-mark hold`（10/30）
- [x] 10/30 08:17、08:20 左右 Pi 斷電重開兩次：使用者拔插的，不是供電問題（10/30）
- [x] FRC 的東西：10/30 備份到 `../_backup/pi-frc-2026-10-30/` 後停用（`photonvision`、`FRC_vision`、`frc_vision`）
- [x] ROS 2 版本：Jazzy（10/30 裝好）
- [x] NPU 驅動：v0.9.7（10/30）
- [x] TEL-RIO 改好 `/pi/vision/heartbeat` 和兩片各自的備援（10/29，ORANGE_PI_NT.md 也更新了）

## 進度

- [x] 1 環境與骨架（10/30）：`ros2` 帳號、IP、主機名稱、關自動更新、ROS 2 Jazzy 等套件、3 個套件、`tel-vision.service`、錄 rosbag、VS Code；重開機後網路和服務都正常
- [x] 2 vision_bridge（10/30）：電腦上 24 項測試通過（Pi 上也過）；Pi 上用假的 roboRIO＋假的 LED／YOLO 端到端測過：heartbeat 10.0 次/秒（最長間隔 141 ms）、三場都先回到 −1、aim 416 筆（31–53 ms 前，其中 30 ms 是 fake_vision 自己加的延遲）、`/tel/rio_pose` 50 Hz（換成 ROS 時間後晚 5–18 ms）、rosbag 錄得到。**還沒接真的 roboRIO**：接上後看 AdvantageScope 的 `Perception/VisionPiOnline`、`Aim/*`
- [x] 3 LED 指定格（10/30，用合成影像測；**還沒接真的相機**）：
  - 核心是純 Python（`camera_model.py`、`led_rings.py`、`led_voter.py`），電腦上 92 項測試通過（全部 123 項），Pi 上也過（51 s）。合成影像模擬整場（從起始框開到射擊點）：約 7.8 m 外、開賽後約 0.17 s 就判斷對；一半的幀是暗的（PWM）、時間戳差 20 ms、整片板子偏紅也都對
  - 分數 = 紅色程度 R − max(G, B) 超過 ROI 中位數的平均。板子傾斜 85° 有算（TEL 洞比底邊後退約 0.25 m）。TEL-RIO 原本沒算（只瞄底邊），10/31 對接測試時發現側欄的相機修正因此一直有 ±0.55–1.28°，使用者同意後 TEL-RIO 也改成瞄洞真正的位置（`FieldConstants.boardTiltDeg`、`holeTarget`；傾斜角兩邊要一起改）
  - **計畫書以外多一條**：最近 6 幀至少 4 幀是 off_center（紅光離 TEL 洞中心超過 0.15 m＝ROI 對不準）→ 結果收回成 −1。合成影像掃過相機偏角（config 寫 0°、實際偏 x°）：起始框 ≤ 1° 投對、1.5–5.5° 不投、6–7.5°（13° 左右也會）投錯格（亮的燈剛好落在隔壁格的 ROI 中間），開近了變成 off_center，到射擊點前就收回；射擊點 ≤ 2.5° 投對、3–14° 不投。整場模擬偏到約 14° 都沒有錯的最後結果
  - Pi 上端到端（fake_rio＋`vision.launch.py camera:=false`＋fake_camera，60 s、5 場）：每場先送 −1、再判斷出亮的那格，沒有錯的值，到 AIM 就固定；拍照到判斷完 64 ms（中位數，含 fake_camera 故意加的 30 ms）。影像訂閱一定要用 reliable（見「這片 Pi 上的 ROS topic」，10/30 因為這個改過）
  - 沒接相機時 realsense 節點不會一直重開；`record_bag.sh --images` 錄到 `/camera/camera/color/image_raw/compressed`＋`camera_info`，用 bag 重播給 led_detector，判斷結果跟現場一樣
  - 接上相機後：照「待確認」裡 RealSense 參數、相機位置、相機接上後的那幾條確認；練習時錄含影像的 rosbag，重播調門檻
- [x] 4 YOLO 瞄準（10/30，用 FRC 的 fuel 模型、合成資料訓練的模型和合成影像測；**還沒有 TEL 模型（照片還沒拍）、還沒接真的相機和 roboRIO**）：
  - NPU：librknnrt、rknn-toolkit-lite2 2.3.2（install.sh 第 8 步，版本記在 `models/README.md`）。FRC 的三個模型都是 rknn_model_zoo 的 9 個輸出格式，yolo11n 一張約 22 ms
  - 核心是純 Python（`yolo_detect.py` 前後處理、`aim_select.py` 選框和偏角），yolo_aim 只做包裝；電腦上 199 項測試通過（多 76 項，含 `training/` 的 7 項），Pi 上 192 項也過
  - 偏角改送水平方位角（使用者同意，ORANGE_PI_NT.md 也改了，見「待確認」）。選框：照 `/tel/rio_pose` 預測 12 個洞，在方位角／仰角上找整體平移對齊（車頭角錯 ±5° 以內都配得對，錯 8–9° 時不送、不會配到隔壁欄）；目標格被擋住時用其他洞推（`use_neighbors`）
  - Pi 上端到端（fake_rio `--aim-pose`＋`vision.launch.py camera:=false yolo_config:=yolo_aim_frc_fuel.yaml`＋fake_camera 畫整片板子和黃色的球，60 s、5 場）：aim 848 筆，目標編號不對 0 筆、不是在 AIM／SHOOT 拍的 0 筆，roboRIO 收到時 78–167 ms 前；偏角跟照位姿算的差 −0.05°～+0.16°；相機多轉 2°（`yaw_error_deg:=2.0`）時量到 −1.95°。LED 同時也照常判斷（每場 −1 → 亮的那格）。CPU、溫度見「效能」
  - `training/`：拍照、標註（Roboflow，類別 `hole`、`tel`）、依場次切、訓練、匯出、轉 RKNN、NPU 上量準度的說明和腳本。用合成資料把整條跑過一次（結果在 `models/README.md`）；這台筆電建好了訓練環境 `training/.venv`（RTX 3050）
  - `yolo_aim` 在 `tel-vision.service` 裡跑，`model_path` 是空的（不送偏角）。有 TEL 照片之後的步驟見最下面
- [x] 5 整合與文件（10/30；**還沒接真的相機和 roboRIO、還沒有 TEL 模型**）：
  - 一鍵啟動、依階段開關：第 1–4 部分就做好了（`tel-vision.service`；led_detector 到 AIM 固定後不判斷、yolo_aim 只在 AIM／SHOOT 收影像）
  - 一鍵端到端測試 `scripts/e2e_test.sh`（led／yolo）＋ `e2e_collect`（記錄、總結）＋ VS Code tasks：Pi 上 led、yolo 各種組合都 PASS，故意亮錯格會 FAIL，Ctrl+C 會關乾淨（見「測試方式」）
  - 賽前檢查 `scripts/prematch_check.sh`＋`prematch_check.py`＋「Pi：賽前檢查」：服務、節點（重複、測試用的）、NT（另一個 client 直接看 roboRIO 收到的 heartbeat；10/31 加 NT 時鐘漂移）、相機、YOLO 模型、溫度、CPU 頻率、SD 卡（見「測試方式」）
  - 判斷寫在純 Python 的 `checks.py`，電腦上 25 項測試（全部 224 項），Pi 上 217 項都過
  - `tel-vision.service` 加 `KillMode=mixed`：停服務不再有 KeyboardInterrupt（見「待確認」）
  - 給隊員看的 `README.md`：連線、啟動／停止、看 log（常見訊息）、測試、賽前檢查（程式＋人工清單）、不要做的事
- [x] 跟真的 roboRIO 程式對接（10/31；**還沒有真的 roboRIO**：用筆電上的 TEL-RIO 模擬當 NT server，經 SSH 反向通道連進來；相機還是 fake_camera、YOLO 還是 FRC 的 fuel 模型）：
  - `e2e_test.sh rio`＋筆電的 `TEL-RIO/scripts/pi_link_test.sh`（`--all` 跑 7 種，見「測試方式」）。亮 0、1、2、都不亮、相機多轉 2°、開賽 12 s（鎖定之後）和 2 s（鎖定之前）停掉 Pi：兩邊都 PASS。數字在 `TEL-RIO/SIMULATION_REPORT.md` 最後一節
  - 時間戳：roboRIO 收到偏角時是拍照後約 104 ms，車子在轉的幀擬合出來的時間差在 ±1 ms 內；`/rio/pose` 到這片晚 20–35 ms、50 Hz；這片送的偏角 roboRIO 每一筆都收到，`/rio/phase` 每一次變化這片都收到（sendAll 兩邊都對）
  - 指定格：每場開始後 0.11–0.15 s 判斷出來（相機多轉 2° 時 2.15 s，起始框太遠不投票），roboRIO 到點後讀一次固定，TEL 只射亮的那欄；都不亮 → 不射 TEL；鎖定之後這片離線 → TEL 照射、只用幾何目標角；鎖定之前離線 → 不射 TEL
  - 對接之後（10/31）：pyntcore 只對時一次，筆電和這片實測差約 42 ppm → 賽前檢查加「NT 時鐘漂移」、vision_bridge 自己定期重新對時（11/01 改成每 30 s、中位數、防跳、小步；見「時間」「待確認」）
  - 對接時改的：vision_bridge 每場結束也送 −1（見「兩片 Pi 的介面」）；TEL-RIO 照板子傾斜瞄準、相機位置改成跟這邊一樣（往前 0.20 m），使用者同意；e2e 的判斷多了 rio 模式，launch 收到 SIGINT 之後的 log 不看
- [x] ntcore 的兩個問題（11/01，TEL-NAV 寫 nav_bridge 時發現的，見「ORANGE_PI_NT.md 裡最容易出錯的幾條」）：
  - `nt_link.py`：三個 publisher 加 `periodic=0.005`、`/pi/vision/designated` 加 `keepDuplicates=True`、`close()` 把每個 publisher、subscriber 關掉。ORANGE_PI_NT.md「共通規則」加一句；roboRIO 端不用改（`/pi/vision/designated`、heartbeat 用 `.get()`，aim 用 `readQueue()`；roboRIO 是 server，沒有 flush，client 重連時 server 會送目前的值）
  - `test_nt_link.py` 加兩個測試：heartbeat flush 完 2 ms 後送的偏角、指定格要在 60 ms 內到；server 關掉再開（斷線前送 2、斷線時送 −1），重開後送 2 要收得到。舊的程式在電腦和 Pi 上兩個都失敗（晚 78–188 ms；2 收不到），改了之後電腦上 229 個連跑都過、Pi 上 229 個都過
  - Pi 上傳程式、編譯，`e2e_test.sh led`、`yolo` 都 PASS（紀錄 `~/e2e/20261030-213342_led`、`20261030-213450_yolo`；Pi 沒有對時，資料夾的日期不準）。yolo 跟同一天先用舊程式跑的對照（`20261030-213013_yolo`）比：aim「資料多舊」最小／中位數／最大 83／102／161 → 77／102／149 ms，heartbeat 最長間隔 201 → 121 ms。中位數沒變：大部分是 YOLO 這段（拍照到送出中位數 88–89 ms），而且 e2e 裡被 5 ms 限速擋下的偏角會跟下一筆（約 33 ms 後）一起送出去，不會等到 0.1 s。`tel-vision.service` 重開後 active
- [x] logind 的 RemoveIPC（11/12，定位避障 Pi 查到的，照做；使用者同意裝、重開機）：ssh 登出 10 秒後 logind 刪掉 `ros2` 的共享記憶體，服務的節點互相收不到、log 沒有錯誤（見「待確認」第一項）。`systemd/90-tel-logind.conf`＋`install.sh` 第 7 步、賽前檢查多一項（`checks.remove_ipc_check`，測試 `test_remove_ipc_check`）、`README.md` 賽前檢查表和「看 log」。Pi 上裝好、重開機、驗證過；電腦上 pytest 237 項、Pi 上 tel_vision_bringup 31 項都過。這次傳到 Pi 的是改過的 6 個檔（先比對過 Pi 上的版本跟電腦改之前一樣），沒有重新編譯（`--symlink-install`，只改了 .py 和腳本）
- [x] TEL 模型 tel-v1 上 Pi＋真相機實測（11/18；使用者同意改程式；**還沒接真的 roboRIO**）：
  - 相機位置改成實量／計算值（`led_detector.yaml`：camera_x 0.180、camera_z 0.467、camera_pitch_deg 26.0，使用者同意）。**TEL-RIO 的 `AimHeadingTracker.cameraPositionOnRobot` 還是 (0.20, 0)，要一起改成 0.18**
  - Pi NPU 上（bright3 驗證集 50 張，int8）：hole P 0.995 R 1.000、tel P 0.993 R 1.000，框中心誤差中位數 0.6 像素，NPU 一張 22.6 ms
  - fake_rio `--aim-pose`＋真相機（車停中間射擊點、對中欄）：每幀都偵測到 12 個洞；前處理 2.0＋NPU 21.7＋後處理 1.2＋選框 1.9 ms，33 fps，拍照到送出 55–60 ms；瞄中欄偏角 +2.30°（+2.19～+2.44）
  - 實測發現兩個問題、改了：
    1. **no_pose 一半的幀**：yolo_aim 單執行緒，影像 callback（NPU 約 28 ms）佔住時，rclpy 每輪每個訂閱只拿一筆，位姿 50 Hz 進來比消化快，佇列越積越舊（最多落後 2 s），超過 PoseBuffer 外插上限 0.05 s 就 no_pose（假相機以前故意晚 30 ms 所以沒出現）。改成另一個節點 `yolo_aim_pose`（`use_global_arguments=False`）在背景執行緒收位姿、PoseBuffer 加鎖；NPU 還是只在主執行緒。**不要用 MultiThreadedExecutor**：試過，影像 callback 換執行緒後 NPU 一張 0.4–1.4 s、librknnrt `std::bad_alloc` 掛掉。賽前檢查的節點清單多了 `/yolo_aim_pose`（`checks.NODE_NAMES`）。改後 fake_rio 送位姿的期間 no_pose 0 幀
    2. **車頭角錯一欄（約 17°）時配錯欄**：整片洞錯開一欄也有 8 個對得上、平移又在 max_shift_deg 內，瞄右欄 TEL 卻送了中欄 TEL 的偏角。`aim_select` 加檢查：平移不限制時能配到的洞比限制在 5° 內的多超過 `alias_margin`（2，`yolo_aim.yaml`）→ `inconsistent`、不送；aim_debug 多 `alt_matched`。錄到的真實框重播：位姿對 634/634 found（12 vs 12），錯一欄 634/634 inconsistent（8 vs 12）；改後實測瞄右欄 199/199 inconsistent、roboRIO 端 0 筆目標 11。原本的 `test_large_heading_error_is_not_matched_to_wrong_column` 狀態從 not_found 改成 inconsistent
  - 測試：電腦上 243 項（多 8 項）、Pi 上 tel_vision 163 項、tel_vision_bringup 31 項都過；`systemctl restart` 時四個節點都 finished cleanly；賽前檢查只有 NT 兩項 NG（roboRIO 沒開）
  - 剩下：接真的 roboRIO 跑一次自動（AdvantageScope `Aim/CameraCorrectionDeg`、`Aim/CameraUsed`）；垂直 shift 還有 −2.45°（練習板尺寸跟規則圖不同？到駁二實量 row_heights、tel_height）；駁二現場錄一個場次當驗證集；`training/README.md` 的 Colab 步驟要補（Python 3.13 沒 rknn wheel → uv 建 3.12 venv、setuptools<70、onnx==1.16.1、numpy<=1.26.4）
- [x] LED 全暗時誤投左欄（11/20 查，使用者同意改程式；**11/20 已傳到 Pi、服務重啟**）：roboRIO 紀錄 11/18、11/20 兩次 LED 沒開，開賽後 `/Perception/DesignatedCell` 變 0 約 1.1 s 又變回 −1（roboRIO 跟著轉了 15° 又轉回）。
  - 原因：`led_rings.judge()` 只看分數 ≥ 2.0、≥ 第二亮 2 倍、紅光中心 ≤ 0.15 m。LED 全暗時另外兩格只有雜訊（約 0.3），2 倍一定成立，一小塊**不是燈環的紅色**（4 cm 就有 2.8 分）就投；投票會沿用結果，只有 off_center ≥ 4/6 才收回，所以那段時間畫面上真的有紅光（先在中心附近，開近了因為視差偏離 → off_center → 收回）。不是時間戳：11/20 投 0 時車幾乎沒動。紅色東西是什麼不知道（Pi 沒連上，沒有 led_debug）：下次練習 LED 不開也錄 `/tel/vision/led_debug`、開 `debug_image` 看。
  - 改法：新狀態 `not_ring`（棄權）：夠亮的紅光繞紅光中心 12 個扇形至少占 `min_ring_coverage` 0.6，而且中間是空的（離紅光中心不到燈環半徑一半的紅光 ≤ `max_center_fill` 0.05）。off_center 先檢查（相機偏角沒量準時收回的機制不變）。`led_debug` 多 `coverage`、`center_fill`（亮的燈環約 1、0）。合成影像：亮燈環一律 1.0／0.0（實際路徑×三格×偏角 0／±1.5／2.5°）；LED 全暗＋4–30 cm 紅球照兩次實際路徑掃 3000 次以上都沒判斷出結果。**還沒用實拍的燈環驗證**：實拍亮燈時 coverage 不到 0.6 或 center_fill 超過 0.05 就會一直送 −1；要關掉這個檢查只改 yaml：`min_ring_coverage: 0.0`、`max_center_fill: 1.0`。
  - 測試：`test_led_rings.py` 多 8 項、`test_led_simulation.py` 多 18 項（LED 全暗＋不是燈環的紅色東西，整趟要是 −1；改之前其中 16 項失敗）；電腦上 `src` 372 項都過。改的檔：`led_rings.py`、`led_detector.py`（開頭說明）、`led_detector.yaml`、兩個測試檔。
  - 11/20 現場 rosbag（Pi `~/bags/tel-vision_20261031-061621`，手動開 10 分鐘、phase 只有 DISABLED／IDLE）又有兩次誤判（293.6 s 投左欄、有送 0；489.7 s 投右欄）：里程計沒重設、跑到作業區外（y 6.9、5.0 m），ROI 投到透明側牆外**隔壁場地亮著的紅色燈環**。重播那 14 幀：原版 6 幀 vote；not_ring 全擋下但餘裕很小（coverage 0.58–0.75、center_fill 0.02–0.16）。所以再加 **off_field**（使用者同意）：位姿在作業區 x 0–5、y 0–4 m 外超過 `max_field_margin_m` 0.5 m 的幀不看（跟 no_pose 一樣不算進投票），14 幀全部 off_field。正式比賽自動開始會重設位姿，到射擊點只開約 4.5 m，正常碰不到；這條主要擋練習、手動開和里程計壞掉的時候。起始框選錯邊（位姿錯 3.3 m 但還在作業區內）擋不住，靠賽前看儀表板。`test_led_rings.py` 再多 5 項；電腦上 `src` 377 項都過。**11/20 已傳到 Pi。**
  - `max_center_fill` 0.05 → **0.5**（11/20 晚，使用者同意；**11/21 已傳到 Pi、服務重啟**：傳之前比對 Pi 上三個檔跟電腦改之前一樣，Pi 上舊檔備份在 `~/backup_fill05_10311009`（Pi 時鐘不準），Pi 上 tel_vision 308 項過，`ros2 param get /led_detector max_center_fill` = 0.5）：自家場地亮燈被擋掉（洞後面的國旗）之後，用駁二現場 bag 325–425 s 我們板子亮著的燈環量（位姿是錯的，在影像上擬合亮燈環換算回板面）：分數 5–18、coverage 都是 1.0，但遠處（起始框那麼小）光暈相對粗、中間被填進去，center_fill 最大 0.44，**0.05 會擋掉大部分真的燈環**（177 幀擋 126 幀）。0.5 現場全過；LED 全暗時實心紅塊 4–6 cm 還擋得住，8 cm 有些位置、12 cm 以上擋不住。`test_led_simulation.py` 的大紅塊案例改成 6 cm；電腦上 `src` 381 項都過。只改了 `led_detector.yaml` 和 `LedParams` 預設值，Pi 上改 yaml、重啟服務就生效。
- [x] YOLO 照左中右順序認欄（11/19 加 `order_columns`，11/20 用練習日實拍改；使用者同意；**11/20 已傳到 Pi、服務重啟**）：`aim_select._identify_by_order`
  - 11/19：看得到三欄時照方位角排序認欄，整體平移不受 `max_shift_deg` 限制（打滑、起點擺歪位置差半欄以上也認得對）；認不出來照舊流程。
  - 11/20 實拍驗證（練習日 bag 已搬到 `training/bags/tel-vision_20261031-061621/`，每 30 張取 1 張共 661 張，tel-v1.onnx 用 OpenCV dnn 跑）：中欄 TEL 有 32% 被標成九宮格類別（右欄 16%、左欄 3%），原本只用九宮格類別分群，那欄變 4 個框整張認不出來，成功率只有 124/661。
  - 改法：九宮格和 TEL 的框一起分群（跟 TEL 框 IoU > 0.3 的九宮格框先拿掉）；每欄 2–4 個框；一欄剛好 4 個框時最上面一定是 TEL（一欄最多 3 個九宮格＋1 個 TEL，不管模型給的類別），框比較少時最上面那個要是 TEL 類別才算；剩下剛好 3 個九宮格才認排。不用框的大小判斷 TEL（只露出一半的九宮格洞框也比較小，會誤判；11/20 試過又拿掉）。成功率 367/661（看得到板子的畫面約 6 成），兩版都認得出的 116 張認法完全一樣；抽查畫面欄、TEL 都對。
  - 還認不出來的原因（逐張分類）：模型漏框、一欄只剩 1 個框（約 90 張，暗的洞在黑板子上看不出來，要重新訓練）；板子外的亮燈、隔壁燈環被框到，多出一群（58 張；「兩端單獨一個框的群丟掉」可再多認 40 多張，但真的某欄只框到 1 個時會整排錯開一欄，決賽前沒加）；沒對著板子或太遠（約 100 張，射擊時不會）。
  - 測試：`test_aim_select.py` 162 項（多 4 項：中欄 TEL 被標成九宮格、TEL 被框兩次、漏一個九宮格洞、一欄 4 個框最上面是 TEL），電腦上 `src` 全部通過。要關掉只改 yaml：`order_columns: false`。

有 TEL 的照片之後（第 4 部分剩下的）：

- 照 `training/README.md`：錄 rosbag（含影像）→ `extract_frames.py` → Roboflow 標 `hole`、`tel` → `split_by_session.py` → `train.py` → `export_onnx.py --check` → `convert_rknn.py`（Colab，或 Pi 上的 venv）→ Pi 上 `eval_rknn.py` → `models/README.md` 記一列 →「Pi：傳模型」、改 `yolo_aim.yaml` 的 `model_path`。
- 用練習時錄的 rosbag 重播給 yolo_aim（`yolo_aim.py` 開頭；`max_image_age_sec` 要改大），看 `aim_debug` 的 `found` 比例、`shift_deg`；再接 roboRIO 看 AdvantageScope 的 `Aim/CameraCorrectionDeg`、`Aim/CameraUsed`。
- 調門檻（`conf_threshold`、`gate_frac`、`max_shift_deg`）、`use_neighbors` 要不要開：用實拍的資料。

接上真的相機、roboRIO 之後（上實車除錯）：

- RealSense 接上：「Pi：賽前檢查」看 USB 3、camera_info 約 30 Hz、realsense 參數（名稱、範圍不對的話照「待確認」的 RealSense 那條用 `ros2 param describe` 查，改 `realsense.yaml`）；量 CPU。然後照「待確認」調相機位置、曝光，練習時錄含影像的 rosbag。
- roboRIO 接上：「Pi：賽前檢查」的 NT 那幾項要 OK（vision_bridge 連上、roboRIO 收到的 heartbeat 10 Hz、`/rio/pose` 50 Hz）；AdvantageScope 看 `Perception/VisionPiOnline`、`Aim/*`。
- 出問題時請使用者貼「Pi：看 log」或 `journalctl -u tel-vision.service -b` 存下來的 log（`README.md`「看 log」）。
