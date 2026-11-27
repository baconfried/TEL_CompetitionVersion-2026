# 定位避障 Pi（隊員用）

TEL 2026 機器人上的定位避障 Orange Pi 5（主機名稱 `tel-nav`，IP `10.69.98.11`）：怎麼啟動、怎麼看狀態、怎麼測、比賽前檢查什麼、出問題怎麼辦。
細節（為什麼這樣做、目前的進度和待確認的事）在 `HANDOFF.md`。另一片視覺 Pi 的說明在 `../TEL-PI/README.md`，兩片的用法一樣。

## 這片在做什麼

| | 內容 |
|---|---|
| LiDAR 定位 | RPLIDAR C1 掃描 → 扣掉車身 → AMCL 對場地地圖，送 roboRIO `/pi/lidar/pose`（約 10 Hz，帶掃描的擷取時間）。roboRIO 的 LidarPoseGate 檢查過才融合 |
| Nav2 開車 | roboRIO 送目標點（`/rio/nav/goal`）→ Nav2（Theta\* 規劃、MPPI 控制，繞開對手、球、紅線）→ 速度指令 `/pi/nav/cmd_vel` 給 roboRIO 開。離射擊點 0.3 m 內 roboRIO 自己接手 |
| 對手追蹤 | 只有下半場：掃描裡扣掉地圖上的東西、分群、追蹤，送 `/pi/opponents`（位置、速度、在不在動） |
| heartbeat | `/pi/heartbeat` 每秒 10 次。roboRIO 0.5 秒沒收到就當這片離線，照樣能跑：改走 roboRIO 的直線路徑、只用里程計，下半場速度上限 1 m/s |

roboRIO 是 NT server（`10.69.98.2`），這片自己連過去；跟視覺 Pi（`10.69.98.12`）不直接溝通。

依比賽階段（roboRIO 送的 `/rio/phase`）：AMCL 一直跑；Nav2 只在 roboRIO 送目標點（DRIVE）時開車；AIM／SHOOT 時車子停著 AMCL 也照樣更新，AIM 一開始把 AMCL 的粒子重新散開（停著時位姿才收得準）；對手追蹤只在下半場跑。

## 連線

1. 筆電接 Pi（或機器人的 switch）的網卡設 `10.69.98.x/24`（這台筆電是「乙太網路 6」加了 `10.69.98.5`；不要加 `.11`，會跟這片衝突）。
2. `ssh ros2@10.69.98.11`：用筆電的 SSH 金鑰，不用打密碼（換電腦見 `HANDOFF.md`「VS Code」）。
3. VS Code 打開 `TEL-NAV` 資料夾，Ctrl+Shift+P →「Tasks: Run Task」：下面寫的「Pi：…」「電腦：…」都在這裡。

## 啟動、停止

- **開機就自動跑**（`tel-nav.service`：nav_bridge、LiDAR、掃描前處理、地圖＋AMCL、Nav2、對手追蹤），不用做任何事。某個節點掛掉時會自己在 2 秒後重開（LiDAR 5 秒）。
- 重開：「Pi：重新啟動服務」（`sudo systemctl restart tel-nav.service`）。開好要約 20 秒。
- 停：`sudo systemctl stop tel-nav.service`。自己在終端機跑程式之前一定要先停，不然會有兩份同名的節點一起跑；跑完 `sudo systemctl start tel-nav.service` 開回來。
- 關機：`sudo poweroff`，等它關好再拔電。直接拔電 SD 卡可能會壞。
- **改了程式：「Pi：部署（傳程式＋編譯＋重新啟動服務）」**一鍵做完，接著跑「Pi：賽前檢查」。也可以分開：「Pi：傳程式＋編譯」（Ctrl+Shift+B）→「Pi：重新啟動服務」。
- 改了設定（`src/tel_nav_bringup/config/` 底下的 yaml）：「Pi：傳程式」→「Pi：重新啟動服務」，不用編譯。
- **比賽要改的開關在 `src/tel_nav_bringup/config/nav_options.env`**：現在只有 `AVOID_BALLS`（Nav2 要不要繞開地上的球，還沒決定，預設 `true` = 繞）。改了「Pi：傳程式」→「Pi：重新啟動服務」，「Pi：賽前檢查」的「設定：」那一行會印現在用的值。
- 「Pi：傳程式」把 `src/` 打包、切成小塊傳過去（筆電這張 USB 網卡傳資料時偶爾會斷線 2 秒，一塊失敗就重傳，最後比對檔案），Pi 上每個套件的資料夾整個換掉：筆電上刪掉的檔案 Pi 上也會不見。上一版留在 Pi 的 `~/tel-nav-src-prev/`。一直斷的話在終端機跑 `python tools/push.py --chunk 4096`（塊小一點）。

## 看狀態、看 log

最快的是「Pi：賽前檢查」（約 10 秒，下面「賽前檢查」）。要看細節：「Pi：看 log」（`journalctl -u tel-nav.service -f`，Ctrl+C 結束）。常見的訊息：

| 訊息 | 意思 | 怎麼辦 |
|---|---|---|
| `[nav_bridge]: 連上 roboRIO` | NT 連上了 | — |
| `還沒連上 roboRIO（10.69.98.2）` | 連不到 roboRIO 的 NT（每 10 秒說一次） | roboRIO 開了沒、網路線、Pi／筆電的 IP |
| `Error, unexpected error, code: 80008004`（sllidar_node，每 5 秒） | 找不到 LiDAR | USB 線；LiDAR 有沒有在轉 |
| `Managed nodes are active` | 定位（開機約 10 秒）、Nav2（接上 roboRIO 之後）開好了 | — |
| `controller_server：None → activating` | 沒有 roboRIO 時 Nav2 停在這裡等 roboRIO 的里程計 | 正常，接上 roboRIO 就會開好 |
| `AMCL 開好了…；開賽時用 /rio/initial_pose` | 定位開好了，開賽時 roboRIO 會告訴它起點 | — |
| `階段：FIRST DRIVE` | roboRIO 送的比賽階段 | — |
| `AIM 開始：AMCL 的粒子重新散開` | 到射擊點了，讓定位重新收斂 | — |
| `最近 30 s：odom 100/s、AMCL 位姿 9.8/s、速度指令…` | nav_bridge 每 30 秒的統計 | odom 要約 100/s；開車時 AMCL 位姿約 10/s |
| `NT 重新對時：累積修正 … ms` | 每 30 秒跟 roboRIO 重新對時（10 分鐘印一次） | — |
| `/scan_filtered → /tel/opponents：追蹤對手（SECOND）` | 對手追蹤開好了，下半場才追 | — |
| `Publisher already registered for node name: 'scan_filter'`（開機 5 次） | laser_filters 的小毛病 | 正常 |
| `AMCL 不見了`、`→ None（連續 4 次問不到…）` | 節點突然都問不到。11/12 查到的原因：ssh 登出後系統刪掉共享記憶體，已經改好（賽前檢查的「logind 的 RemoveIPC 關了」那行） | `sudo systemctl restart tel-nav.service`；RemoveIPC 那行 NG 的話「Pi：安裝環境」再 `sudo reboot`；都好的還出現，記下時間、那時在做什麼 |
| `nav_bridge 停了 N ms` | nav_bridge 卡了一下 | 剛開機、重開後一次是正常的；常常出現的話把 log 存下來 |
| `process has died` | 某個節點掛掉了（會自己重開） | 把 log 存下來給人看（下面） |

把這次開機以來的 log 存下來帶回電腦：

```bash
ssh ros2@10.69.98.11 "journalctl -u tel-nav.service -b --no-pager > nav-log.txt"
scp ros2@10.69.98.11:nav-log.txt .
```

Pi 沒有 RTC 電池，log 和檔名上的日期時間不一定準，看先後就好。

**錄 rosbag**：「Pi：錄 rosbag」（掃描、AMCL 位姿、Nav2 的路徑和速度指令、costmap、對手追蹤的結果、時間對齊用的 `/tel/server_time_offset`），存在 Pi 的 `~/bags/`，在終端機按 Ctrl+C 結束。練習時錄；到駁二現場一定要錄一份。錄完搬到電腦（Pi → 筆電方向傳大檔沒問題）。

**在電腦上看**：練習時 Pi 上開 `foxglove_bridge`，電腦用 Foxglove 連 `ws://10.69.98.11:8765`，看 `/scan_filtered`、`/map`、`/amcl_pose`、costmap。比賽時不要開。

## 測試（沒有 roboRIO、沒有 LiDAR 也能測）

- **「Pi：全部測試（約 4 分鐘）」**：依序跑下面 5 個 Pi 上的測試，最後印總結（每個一行 PASS／FAIL）。先停服務、跑完開回來。
  - 「Pi：端到端測試（假的 roboRIO）」：nav_bridge 跟假的 roboRIO、假的 Nav2 收送每一種資料（目標、取消、失敗、roboRIO 重開機）。約 1 分鐘。
  - 「Pi：AMCL 測試（合成掃描）」：真的定位＋合成的 LiDAR 掃描，假的 roboRIO 照路線開，比位姿準不準、多舊。約 45 秒。
  - 「Pi：Nav2 測試（合成掃描）」：真的 Nav2，假的 roboRIO 照 Nav2 的速度指令開（繞對手、不能過紅線、取消、失敗）。約 1.5 分鐘。
  - 「Pi：對手追蹤測試（合成掃描）」：會動、會停的對手、球，比位置、速度、在不在動。約 1 分鐘。
  - 「Pi：賽前檢查的測試（假的 roboRIO＋合成掃描）」：看賽前檢查印的對不對。約 1 分鐘。
- **「電腦＋Pi：對接測試（roboRIO 模擬）」**：假的 roboRIO 換成筆電上真的 roboRIO 程式（TEL-RIO 的模擬），經 SSH 連到 Pi 上的整套程式＋合成掃描，車子真的照 Nav2 開、LiDAR 位姿真的融合，跑一場（約 2.5 分鐘，要有 Git Bash）。「（自訂參數）」可以選右側、下半場、開賽 3 秒停掉 Pi，或 `--all` 4 種都跑。roboRIO 那邊的結果在 `TEL-RIO/build/pi-link/` 底下。
- **「電腦：跑核心邏輯測試（pytest）」**：不用 Pi，約 30 秒。改了程式先跑這個。「電腦：對手追蹤 300 次模擬」約 1.5 分鐘。

最後一行是 `PASS` 或 `FAIL`；`NG` 開頭的就是有問題。每次的紀錄存在 Pi 的 `~/e2e/日期時間_種類/`（只留最近 20 次）。

## 賽前檢查

**1. 程式：「Pi：賽前檢查」**（或 Pi 上 `bash ~/ros2_ws/src/tel_nav_bringup/scripts/prematch_check.sh`），接上 roboRIO、LiDAR，車子擺在起始框、開機一分鐘後跑，約 10 秒。最後一行是總結，要「全部 OK」：

- `OK` 正常、`NG` 有問題、`注意` 不算失敗但要看一下。
- **`沒接`**：roboRIO 或 LiDAR 沒接上（不是程式壞了）；跟著沒辦法檢查的項目印 `--`。接好之後再跑一次。

| 項目 | NG 的時候 |
|---|---|
| 服務在跑、這次啟動後沒有節點掛掉（沒接 LiDAR 時 LiDAR 一直重開不算） | 「Pi：看 log」找 `process has died` 前後；「Pi：重新啟動服務」 |
| logind 的 RemoveIPC 關了（不然筆電 ssh 登出 10 秒後節點會全部斷掉） | 「Pi：安裝環境」，再 `sudo reboot` |
| 每個節點各一個、沒有重複、沒有測試用的（fake_scan、fake_rio、*_test_rio…） | 有人手動開了程式沒關：`sudo reboot` 最快 |
| lifecycle：定位、Nav2 都 active；log 裡沒有「連續 4 次問不到」 | 剛開機的話等 30 秒再跑；不然「Pi：重新啟動服務」 |
| roboRIO：nav_bridge 連上、roboRIO 收到的 heartbeat 約 10 次/秒、里程計 100 Hz、NT 時鐘漂移 5 ms 內 | roboRIO 開了沒、網路線、IP |
| LiDAR：USB 上有、`/scan` 約 10 Hz、量得到的點夠多 | USB 線、LiDAR 有沒有在轉、鏡頭髒了 |
| 掃描對得上地圖（75% 以上的點離地圖上的東西 5 cm 內） | 車子用手搬過（AMCL 不知道；開賽時會重設，這行先當參考）、LiDAR 被撞歪了、場地跟地圖不一樣 |
| 車子旁邊 25 cm 內沒有不是地圖上的點；場地裡沒有拉得很長的點 | 有東西靠著車子？LiDAR 歪了打到地板？ |
| global costmap：車中心那格不是障礙物 | 起點被當成障礙物，Nav2 第一段會規劃不出來（roboRIO 改走直線）：車子擺離牆一點，或看旁邊有什麼 |
| AMCL 位姿：σ 夠小、離起始框近、跟 roboRIO 的位姿差不多 | 「注意」的話看儀表板選的左右跟車子擺的一不一樣 |
| 溫度、CPU 沒降頻、SD 卡夠（錄 rosbag） | 風扇；把 `~/bags/` 搬到電腦 |

**2. 人工（程式看不到的）：**

- [ ] 風扇在轉，散熱片沒有鬆
- [ ] 電源（降壓模組 5 V 4 A 以上）的線和接頭鎖緊，**不要從筆電或 USB 集線器供電**；Pi 的燈亮著
- [ ] 網路線（Pi ↔ roboRIO／switch）插緊
- [ ] LiDAR：固定好沒有鬆、鏡頭乾淨、在轉；USB 線有固定；掃描平面水平（歪 1° 在 1.7 m 外就打到地板）
- [ ] 車子擺在儀表板選的那一側的起始框裡
- [ ] 沒有開 Foxglove（`foxglove_bridge`），賽前檢查會提醒
- [ ] 要錄 rosbag 的話 SD 卡剩 1 GB 以上（賽前檢查會看）
- [ ] 上場前 AdvantageScope 的 `Perception/NavPiOnline` 是 true、`LidarGate/LastResult` 是 ACCEPTED 開頭的

## 出問題怎麼辦

這片有問題時 roboRIO 照樣能跑（直線路徑、只用里程計），所以比賽中**不要為了這片 Pi 停下來**，賽後再查。

| 狀況 | 可能的原因 | 怎麼辦 |
|---|---|---|
| roboRIO 顯示這片離線（`NavPiOnline` false） | Pi 沒開、還在開機（要約 30 秒）、網路線、服務沒在跑 | 看 Pi 的燈；`ssh` 得進去的話「Pi：賽前檢查」 |
| 賽前檢查「沒接 LiDAR」 | USB 線鬆了、LiDAR 沒電 | 插好後等 5 秒再跑一次（LiDAR 會自己重開） |
| Nav2 開賽第一段就失敗、roboRIO 改走直線 | 起點被當成障礙物、Nav2 還沒開好 | 賽前檢查的 costmap、lifecycle 那兩項 |
| 定位明顯錯（`LidarGate` 一直拒收） | 車子擺錯側、LiDAR 被撞歪、場地跟地圖不一樣 | 開賽時 roboRIO 會重設起點；賽後錄 rosbag 看 |
| log 有「連續 4 次問不到」 | ssh 登出後系統刪掉了共享記憶體（Pi 重灌後忘了跑 install.sh） | `sudo systemctl restart tel-nav.service`；賽前檢查「RemoveIPC」那行 NG 的話「Pi：安裝環境」再 `sudo reboot` |
| 溫度高、降頻 | 風扇停了、散熱片鬆了 | 檢查風扇 |
| 改了程式之後不對 | — | 上一版在 Pi 的 `~/tel-nav-src-prev/`：`cp -r ~/tel-nav-src-prev/* ~/ros2_ws/src/`，再「Pi：編譯」「Pi：重新啟動服務」 |
| 「Pi：傳程式」一直失敗 | 筆電的 USB 網卡斷線 | `python tools/push.py --chunk 4096`；USB 網卡直接插筆電、不要經過集線器 |

## 不要做的事

- **不要 `sudo apt upgrade`**：會換掉核心。要裝東西只用 `apt install` 指定的套件（Pi 沒有網路，見 `HANDOFF.md`「怎麼上網」）。
- 不要開 PhotonVision（`photonvision.service`）：它一啟動就把 IP 改掉，roboRIO 會連不到。
- 比賽時不要開測試的東西：`fake_scan`、`fake_rio`、`fake_nav2`、`*_test_rio`（賽前檢查會抓）、`foxglove_bridge`。
- 手動跑程式前先停服務，跑完開回來（測試會自己做）。
- 不要直接拔電，先 `sudo poweroff`。

## 檔案在哪

| | |
|---|---|
| `src/tel_nav_bringup/config/nav_options.env` | 比賽要改的開關（`AVOID_BALLS`） |
| `src/tel_nav_bringup/config/lidar_mount.yaml` | LiDAR 裝在車上的位置和角度 ★ |
| `src/tel_nav_bringup/config/laser_filters.yaml` | 扣掉車身、模組的範圍 ★ |
| `src/tel_nav_bringup/config/amcl.yaml`、`nav2.yaml` | AMCL、Nav2 的參數（速度、加速度 ★） |
| `src/tel_nav_bringup/tel_nav_bringup/field_spec.py` | 場地尺寸 ★（改了要重新產生地圖，見 `HANDOFF.md`） |
| `src/tel_opponents/tel_opponents/opponent_spec.py` | 對手、球的大小、追蹤的參數 ★ |
| `src/tel_nav_bringup/scripts/` | `prematch_check.sh`（賽前檢查）、`run_tests.sh`（全部測試）、各個測試、`record_bag.sh`（錄 rosbag）、`start_nav.sh`（服務跑的指令）、`install.sh`（裝環境） |
| `tools/push.py` | 「Pi：傳程式」用的（分塊傳送） |
| `HANDOFF.md` | 全部的細節、進度、待確認的事 |

★ = 範例值，量好、決定之後要改的（清單在 `HANDOFF.md`「待確認」）：LiDAR 的位置和角度、車框和模組的大小、場地尺寸、速度、球要不要繞、對手長什麼樣子、車子自己的雜訊範圍。

Pi 壞了要重灌（SD 卡壞掉）：`HANDOFF.md`「燒映像」。
