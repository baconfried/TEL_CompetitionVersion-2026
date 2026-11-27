# 視覺 Pi（隊員用）

TEL 2026 機器人上的視覺 Orange Pi 5（主機名稱 `tel-vision`，IP `10.69.98.12`）：怎麼啟動、怎麼測、怎麼看 log、比賽前檢查什麼。
細節（為什麼這樣做、目前的進度和待確認的事）在 `HANDOFF.md`。

## 這片在做什麼

| | 內容 |
|---|---|
| LED 指定格 | RealSense D455 拍三個 TEL 燈環，判斷亮的是哪一欄，送給 roboRIO（`/pi/vision/designated`：0 左、1 中、2 右，−1 = 不確定）。每場從開賽判斷到「到射擊點（AIM）」為止 |
| YOLO 瞄準 | NPU 跑 YOLO 找九宮格的洞，量 roboRIO 指定的那一格的偏角（`/pi/vision/aim`），只在 AIM、SHOOT 時跑。**還沒有 TEL 模型（照片還沒拍），現在不送偏角** |
| heartbeat | `/pi/vision/heartbeat` 每秒 10 次。roboRIO 0.5 秒沒收到就當這片離線，照樣能跑：指定格還沒鎖定就不射 TEL、瞄準只用位姿算的角度 |

roboRIO 是 NT server（`10.69.98.2`），這片自己連過去；跟定位避障 Pi（`10.69.98.11`）不直接溝通。

## 連線

1. 筆電接 Pi（或機器人的 switch）的網卡設 `10.69.98.x/24`（這台筆電是「乙太網路 6」加了 `10.69.98.5`）。
2. `ssh ros2@10.69.98.12`：用筆電的 SSH 金鑰，不用打密碼（換電腦見 `HANDOFF.md`「VS Code」）。
3. VS Code 打開 `TEL-PI` 資料夾，Ctrl+Shift+P →「Tasks: Run Task」：下面寫的「Pi：…」都在這裡。

## 啟動、停止

- **開機就自動跑**（`tel-vision.service`：vision_bridge、RealSense、led_detector、yolo_aim），不用做任何事。某個節點掛掉時會自己在 2 秒後重開。
- 重開：「Pi：重新啟動服務」（`sudo systemctl restart tel-vision.service`）。
- 停：`sudo systemctl stop tel-vision.service`。自己在終端機跑程式之前一定要先停，不然會有兩份同名的節點一起跑；跑完 `sudo systemctl start tel-vision.service` 開回來。
- 關機：`sudo poweroff`，等它關好再拔電。直接拔電 SD 卡可能會壞。
- 改了程式：「Pi：傳程式＋編譯」（Ctrl+Shift+B）→「Pi：重新啟動服務」。
- 改了設定（`src/tel_vision_bringup/config/` 底下的 yaml）：「Pi：傳程式」→「Pi：重新啟動服務」，不用編譯。

## 看 log

「Pi：看 log」（`journalctl -u tel-vision.service -f`，Ctrl+C 結束）。常見的訊息：

| 訊息 | 意思 | 怎麼辦 |
|---|---|---|
| `[vision_bridge]: 連上 roboRIO` | NT 連上了 | — |
| `NT 重新對時：累積修正 -25.0 ms（連上 600 s，約 -41.7 ppm）` | vision_bridge 每 30 秒重新跟 roboRIO 對時（10 分鐘印一次）；ppm 是兩邊時鐘差多快 | — |
| `NT 重新對時：這次量到差 … ms，跟前幾次差太多，不採用`、`tel-vision-sync 5 s 沒對好時` | 某一次量歪了或量不到（會自己再試） | 常常出現的話把 log 存下來 |
| `還沒連上 roboRIO（10.69.98.2）` | 連不到 roboRIO 的 NT | roboRIO 開了沒、網路線、Pi／筆電的 IP |
| `No RealSense devices were found!` | 找不到相機（每 6 秒說一次） | USB 線，要插藍色的 USB 3 孔 |
| `沒收到影像` | led_detector／yolo_aim 沒收到影像 | 同上；相機有接的話把整段 log 存下來。剛好在筆電 ssh 登出 10 秒後開始的話，是 logind 刪了共享記憶體：「Pi：重新啟動服務」，賽前檢查「RemoveIPC」那行 NG 的話照那行的做法 |
| `沒有最近的 /tel/rio_pose` | 沒收到 roboRIO 的位姿，LED 不能判斷 | vision_bridge 有沒有連上；roboRIO 有沒有在送 |
| `第 N 場：投票重來，指定格送 -1` | 一場開始了 | — |
| `指定格 → 2` | LED 判斷出右欄（−1 = 還不知道） | — |
| `到射擊點了還沒判斷出來` | 開到射擊點時還沒判斷出來，繼續判斷 | 常常出現的話：相機角度、曝光（`HANDOFF.md`「待確認」） |
| `model_path 是空的`、`沒有可用的 YOLO 模型` | 還沒有 TEL 模型，不送偏角 | 現在是正常的 |
| `process has died` | 某個節點掛掉了（會自己重開） | 把 log 存下來給人看（下面） |

把這次開機以來的 log 存下來帶回電腦：

```bash
ssh ros2@10.69.98.12 "journalctl -u tel-vision.service -b --no-pager > vision-log.txt"
scp ros2@10.69.98.12:vision-log.txt .
```

Pi 沒有 RTC 電池，log 和檔名上的日期時間不一定準，看先後就好。

**錄 rosbag**：「Pi：錄 rosbag」（LED、YOLO 的結果和每一幀的明細）、「Pi：錄 rosbag（含影像）」（再加相機影像，很佔空間）。存在 Pi 的 `~/bags/`，在終端機按 Ctrl+C 結束。練習時錄；到駁二現場一定要錄一份含影像的（也是訓練 YOLO 的照片）。

## 測試（沒有 roboRIO、沒有相機也能測）

- **「Pi：端到端測試（LED）」**：先停服務，開整套程式（不開相機）、假相機（`fake_camera` 畫三個燈環，亮右欄）、假 roboRIO（`fake_rio`，一場 13 秒，跑 60 秒），最後印總結、把服務開回來。約 80 秒，Ctrl+C 可以中途停（服務一樣會開回來）。
- **「Pi：端到端測試（YOLO，FRC 測試模型）」**：一樣，假相機畫整片九宮格板（每個洞放一顆黃色的球）、yolo_aim 用 FRC 的 fuel 模型（只是測流程，比賽不能用）。LED 也一起判斷。
- **「Pi：端到端測試（自訂參數）」**：自己打參數，例如 `yolo -d 40 yaw_error_deg:=2.0`（相機多轉 2°，YOLO 要量到 −2°）、`led -c -1`（都不亮，要一直送 −1）。選項寫在 `src/tel_vision_bringup/scripts/e2e_test.sh` 開頭。
- **「電腦＋Pi：對接測試（roboRIO 模擬，亮 2）」「（自訂參數）」**：假 roboRIO 換成筆電上真的 roboRIO 程式（TEL-RIO 的模擬），經 SSH 連到 Pi 上的整套程式＋假相機，跑一場上半場（約 2.5 分鐘，要有 Git Bash）。兩邊都印總結，roboRIO 那邊的在 `TEL-RIO/build/pi-link/` 底下（說明在 `TEL-RIO/README.md`「跟真的視覺 Pi 對接測試」）。自訂參數例如 `-c 0 -y 2.0`、`-c -1`、`-c 1 -s 12`（開賽 12 秒停掉 Pi）。

最後一行是 `PASS` 或 `FAIL`。總結裡最重要的幾行：

- `沒有送錯的格`：LED 一次都沒送錯（送錯 = 射 TEL 的球全部白費，絕對不行）。
- `跑到 AIM 的 N 場都已經判斷出 2`：每一場到射擊點時都已經判斷出來。
- YOLO 的 `找到目標格 N%`、`偏角 − 照位姿算的`（應該約 0°）、`/tel/vision/aim 送了 N 筆`。
- fake_rio 的 `heartbeat 10.0 次/秒`、`第 N 場開始時 designated 回到 -1`。
- `NG` 開頭的就是有問題。每次的紀錄存在 Pi 的 `~/e2e/日期時間_模式/`（`report.txt` 是總結、`launch.log` 是節點的 log），只留最近 20 次。

改了程式之後，電腦上也跑一次「電腦：跑核心邏輯測試（pytest）」（不用 Pi，約 30 秒）。接上 roboRIO 之後，AdvantageScope 的 `Perception/VisionPiOnline`、`Aim/*` 可以看 roboRIO 收到什麼。

## 賽前檢查

**1. 程式：「Pi：賽前檢查」**（或 Pi 上 `bash ~/ros2_ws/src/tel_vision_bringup/scripts/prematch_check.sh`），接上 roboRIO、開機一分鐘後跑，約 10 秒。要沒有 NG：

| 項目 | NG 的時候 |
|---|---|
| 服務在跑、這次啟動後沒有節點掛掉 | 「Pi：看 log」找 `process has died` 前後；「Pi：重新啟動服務」 |
| logind 的 RemoveIPC 關了（不然筆電 ssh 登出 10 秒後，系統會刪掉服務的共享記憶體，節點互相收不到） | 「Pi：安裝環境（經筆電上網）」，再 `sudo reboot`（沒辦法上網時：`sudo install -D -m 644 ~/ros2_ws/src/tel_vision_bringup/systemd/90-tel-logind.conf /etc/systemd/logind.conf.d/90-tel-logind.conf`，再 `sudo reboot`） |
| 四個節點各一個、沒有重複、沒有測試用的（fake_rio、fake_camera…） | 有人手動開了程式沒關：`sudo reboot` 最快 |
| vision_bridge 連上 roboRIO；roboRIO 收到的 heartbeat 約 10 次/秒；roboRIO 有在送位姿 | roboRIO 開了沒、網路線、IP |
| NT 時鐘漂移：vision_bridge 每 30 秒自己重新跟 roboRIO 對時，這是修正後剩下的誤差：5 ms 以內 OK，5–10 ms「注意」，超過 10 ms NG。下一行印累積修正了多少（ms、ppm） | 重新對時跟不上或沒在做：「Pi：重新啟動服務」；再發生的話把 log 存下來（找「NT 重新對時」） |
| RealSense 在 USB 3、影像約 30 Hz、曝光等設定跟 `realsense.yaml` 一樣 | USB 線插藍色的孔；剛接上的話等幾秒再跑一次 |
| YOLO 模型不是測試用的（FRC、合成資料的） | 改 `yolo_aim.yaml` 的 `model_path`。**還沒有 TEL 模型時，這項是「注意」，正常** |
| 溫度、CPU 沒降頻、SD 卡夠 | 風扇；把 `~/bags/` 搬到電腦 |

**2. 人工（程式看不到的）：**

- [ ] 風扇在轉，散熱片沒有鬆
- [ ] 電源（降壓模組）的線和接頭鎖緊；Pi 的燈亮著
- [ ] 網路線（Pi ↔ roboRIO／switch）插緊
- [ ] RealSense：USB 線插在藍色的 USB 3 孔、線有固定；鏡頭乾淨；相機沒有被撞歪（角度差 1–2° LED 就可能判斷不出來，會一直送 −1）
- [ ] 沒有開 Foxglove（`foxglove_bridge`）、config 裡的 `debug_image` 是 `false`（都會多吃 CPU；賽前檢查會提醒）
- [ ] 要錄 rosbag 的話 SD 卡剩 1 GB 以上（賽前檢查會看）
- [ ] 上場前 AdvantageScope 的 `Perception/VisionPiOnline` 是 true

## 不要做的事

- **不要 `sudo apt upgrade`**：會換掉核心，NPU（YOLO）的驅動在核心裡。要裝東西只用 `apt install` 指定的套件（Pi 沒有網路，見 `HANDOFF.md`「怎麼上網」）。
- 不要開 PhotonVision（`photonvision.service`）：它一啟動就把 IP 改成 `10.69.98.19/8`，roboRIO 會連不到。
- 比賽時不要用測試的東西：`fake_rio`、`fake_camera`、`fake_vision`、`yolo_aim_frc_fuel.yaml`、`~/models/frc/`、`~/models/test/`（賽前檢查會抓）。
- 手動跑程式前先停服務，跑完開回來（端到端測試會自己做）。
- 不要直接拔電，先 `sudo poweroff`。

## 檔案在哪

| | |
|---|---|
| `src/tel_vision_bringup/config/realsense.yaml` | 相機：解析度、曝光、增益、白平衡 |
| `src/tel_vision_bringup/config/led_detector.yaml` | 相機裝在車上的位置和角度、九宮格板和燈環的位置、LED 判斷的門檻（YOLO 也讀這份） |
| `src/tel_vision_bringup/config/yolo_aim.yaml` | YOLO 模型（`model_path`）、門檻 |
| `src/tel_vision_bringup/scripts/` | `e2e_test.sh`（端到端測試）、`prematch_check.sh`（賽前檢查）、`record_bag.sh`（錄 rosbag）、`start_vision.sh`（服務跑的指令）、`install.sh`（裝環境） |
| `models/` | YOLO 模型（`.rknn`），每一版記在 `models/README.md`；「Pi：傳模型」傳到 Pi 的 `~/models/` |
| `training/` | 拍照、標註、訓練 YOLO 的說明（`training/README.md`） |
| `HANDOFF.md` | 全部的細節、進度、待確認的事 |

Pi 壞了要重灌（SD 卡壞掉）：`HANDOFF.md`「這片 Pi 壞了要重裝」。
