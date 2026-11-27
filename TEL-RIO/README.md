# TEL-RIO roboRIO 程式說明

依《TEL 機器人大賽 程式架構與策略計畫》寫的 roboRIO 端程式，架構照計畫書的 AdvantageKit 分層：Drive、Shooter、Feeder、Perception，每個子系統都有 IO 介面、實車 IO 和模擬 IO。比賽狀態機（AutoStrategy）寫在 `auto/`。計畫書裡 roboRIO 負責的部分都在這裡：

- 自動期間（第 1–60 秒）：Nav2 加上保底直線路徑、LiDAR 位姿融合（LidarPoseGate）、相機瞄準修正（AimHeadingTracker）、上／下半場的射擊順序與配球、各種備援，以及「接續」。
- 手動期間（第 61 秒起）：Xbox 搖桿開車、選格、自動瞄準射擊。

Orange Pi 端不在這個專案。Orange Pi 有兩片，各自直接用 NT 跟 roboRIO 溝通：定位避障 Pi（AMCL、Nav2、對手追蹤，程式在 `../TEL-NAV`）和視覺 Pi（LED、YOLO，程式在 `../TEL-PI`）。兩邊交換的資料格式在 **[ORANGE_PI_NT.md](ORANGE_PI_NT.md)**，寫 Pi 端的人照那份送就對得上。

## 一場比賽怎麼跑

**賽前（disable）**

1. 儀表板設定：
   - `Match/Half` 選上／下半場，`Match/Side` 選左右側。
   - `Auto Choices` 選「比賽自動」（預設就是）。
   - TEL 命中率不到上排的一半時，把 `Auto/TelBallsFirstHalf` 改成 1。
2. 機器擺進起始框，角度要擺準（偏 1°，3.5 m 外就偏約 6 cm）。仰角靠在收起止點上。
3. 檢查：
   - AdvantageScope 的 `Perception/NavPiOnline`、`Perception/VisionPiOnline` 都是 true。
   - 儀表板沒有「定位避障 Pi 離線」「視覺 Pi 離線」警示。
   - `Progress/Summary` 是這一場的狀態。
   - `Auto/SendingStartPose` 是 true：disable 時 roboRIO 每 1 s 把 `Match/Side` 選的起點送給定位避障 Pi（`/rio/initial_pose`，換左右側馬上送），AMCL 開賽前就在對的起始框，開賽第一段 Nav2 才規劃得出來。**開機後 enable 過（例如先測試）就不會再送**（比賽中被 disable 時車子不在起始框，不能送），這時在 Driver Station 按 Restart Robot Code 再擺車；選了「接續」也不送（開賽時照樣送）。

**前 60 秒（自動，只能自主控制）**

這段時間搖桿按鍵、推量一律不理（十字鍵選格除外）。

| 階段 | 做什麼 |
|---|---|
| 開始 | 位姿設成起始框的起點（`/rio/initial_pose` 再通知定位避障 Pi 一次；disable 時已經每 1 s 送過，見「賽前」）；射擊紀錄歸零並存檔 |
| DRIVE | 送目標點給 Nav2（射擊點後方 0.2 m），執行 `/pi/nav/cmd_vel`（限速、紅線防護、下半場依對手距離限速）。離射擊點 0.3 m 內（或 Nav2 回報到達）由 roboRIO 用 x、y、θ 三個 PID 收到射擊點。離 1.2 m 內開始預轉，仰角先轉到第一格 |
| 到點 | X 鎖死，等 LiDAR 累積平均收斂（至少 0.3 s、最多 0.5 s），讀亮燈的 TEL 洞（還不知道最多再等 1 s） |
| 射擊 | 照下面的順序一格一格射：解鎖 → 轉車 → 穩定 → 鎖死 → 確認車頭角 → 射 |
| 完成 | 保持鎖死、飛輪停，等第 61 秒換手動 |

**第 61 秒起（手動）**

自動指令會被中斷，搖桿立刻能用。射擊紀錄（每格幾顆、剩幾顆）會接著用。

**斷線或用救援卡重開**

每射一顆，進度就會寫進 roboRIO 的 `/home/lvuser/tel_progress.txt`。重開後照這幾步接著射：

1. 把機器放回起始框（跟開賽一樣的位置和角度），仰角推回止點。
2. `Auto Choices` 選「比賽自動（接續上次進度…）」。
3. 先看 `Progress/Summary` 確認存檔內容對，再 enable。

已經射過的會跳過，接著射剩下的。**接續不會自己判斷機器在哪裡，一定要放回起始框**；放錯位置，車子會照錯的位姿開。

## 射擊順序與配球（`auto/ShotPlanner.java`）

**上半場**（27 顆，站中間點）

- 配球：TEL 3 顆，每欄下排 3、中排 3、上排 2。
- 順序：亮燈那一欄先射（TEL → 上 → 中 → 下），再轉到相鄰那欄由下往上，最後一欄由上往下。亮在中欄就先中欄，再左欄、右欄。
- 例子（亮左欄）：`左TEL×3 左上×2 左中×3 左下×3 中下×3 中中×3 中上×2 右上×2 右中×3 右下×3`
- TEL 改射 1 顆時，多的 2 顆回到前兩欄的上排。LED 判斷不出來時不射 TEL，上排每格補成 3 顆。

**下半場**（18 顆，站我方那一欄正前方）

- 配球：TEL 2 顆，加上九格各 1 顆，再加第二顆 7 顆。
- 第一輪：亮燈那一欄先射（TEL×2，然後那一欄 3 格各 1 顆），再把另外兩欄各射 1 顆。
- 第二輪：從最後那一欄往回補第二顆，補中間格、四個角、下排中間、我方那一欄的中間格。上排中間和遠側中間格只射 1 顆；LED 判斷不出來時這兩格也補第二顆。
- 例子（我方左側、亮右欄）：`右TEL×2 右上 右中 右下 中下 中中 中上 左上 左中 左下 ｜ 左下 左中 左上 中中 中下 右下 右上`

**每一格射的時候**

- 瞄準 2 s 還沒到位就重試一次，再不行就跳過這格。
- 計畫做完還有球（有格子被跳過）時，剩下的球補進還沒滿的格子。
- 沒球、或連續卡球 2 次，就停止射擊。

## 失效時的備援（都會自動切換）

| 失效 | 怎麼發現 | 改成 |
|---|---|---|
| 定位避障 Pi 離線 | `/pi/heartbeat` 0.5 s 沒變 | 直線路徑、只用里程計；下半場看不到對手，速度上限降到 `AutoConstants.noOpponentDataMaxSpeed`（★ 1 m/s）；TEL 照射（看視覺 Pi）；儀表板跳警示 |
| 對手資料停了（下半場，定位避障 Pi 在線） | `/pi/opponents` 0.5 s 沒變（opponent_tracker 當掉、重開中，或 TF 斷了） | 跟 Pi 離線一樣當成看不到對手：自動開往射擊點的速度上限降到 1 m/s（Nav2 照用）；儀表板跳警示（disable 時也會跳，開賽前就看得出來）。手動不會自動依對手限速（Pi 離線時也一樣） |
| 視覺 Pi 離線 | `/pi/vision/heartbeat` 0.5 s 沒變 | 指定格還沒鎖定就不射 TEL（NT 上留著的舊值不採用），已經鎖定就照射；只用幾何目標角；儀表板跳警示 |
| 兩片都離線 | 兩個 heartbeat 都沒變 | 保底自動：直線路徑、只用里程計、不射 TEL |
| Nav2 沒送指令／回報失敗 | 送目標後 0.5 s 沒指令、cmd_vel 0.2 s 沒更新、或狀態是失敗（開車途中換目標，例如 LED 判斷出來，Nav2 重新規劃的 0.5 s 內舊指令照用） | roboRIO 自己的直線路徑（ProfiledPIDController） |
| LED 判斷不出來 | `/pi/vision/designated` 是 −1 | 不射 TEL，球改射九宮格 |
| LiDAR 位姿不可信 | LidarPoseGate 一直不收 | 只用里程計繼續射；定位避障 Pi 在線但 3 s 都沒採用時跳警示 |
| 相機沒偵測到 | 沒有 `/pi/vision/aim` | 只用幾何目標角 |
| 卡球 | 放球 1 s 沒看到球、或 0.5 s 飛輪沒掉速 | 星形輪反轉 0.2 s 再試；連續 2 次不行就停止放球 |
| 仰角零點遺失 | SPARK hasReset | 暫停射擊，自動重新歸零（最多等 4 s）；放球途中發生時，球還沒到星形輪就先停藍輪 |
| 射擊點被對手佔住（下半場） | 對手（現在或 0.4 s 後）在安全範圍內 | 改去備用點 |
| 被推 | LiDAR 最近 3 筆偏差偏向同一邊 | 重新累積（約 0.3 s 修正回來）、重新瞄準 |
| 斷線或救援卡重開 | 機器停住 | 選「接續」（見上一節） |

## 定位：LidarPoseGate（`util/LidarPoseGate.java`）

定位避障 Pi 的 AMCL 位姿每一筆都要依序通過這些檢查，任何一項沒過就不用：

| 檢查 | 不用的條件 |
|---|---|
| 資料多舊 | 超過 0.25 s，或時間在未來 |
| 數值 | NaN，或 σ ≤ 0 |
| 場地範圍 | 超出 0.3 m |
| AMCL 共變異數 | σxy > 0.15 m 或 σθ > 8° |
| 車身傾斜 | 超過 1° |
| 速度 | 超過 2.0 m/s 或 2.5 rad/s |
| 碰撞 | 撞到後 0.15 s 內 |
| 大跳動 | 差超過 0.5 m／15° 先觀察，連續一致 5 筆（剛撞過）或 20 筆才接受 |

通過之後決定信任度：

- **移動中**：σ ×（1 + v + 0.7ω）。
- **靜止**：累積平均，第 k 筆 stdDev = 0.1(k−1)，最多 15 筆。

在電腦上用 WPILib 的估測器實測：起點偏 5.8 cm、1° 時，3 s 後收斂到 0.8 cm、0.1°，靜止抖動 σ 1.4 mm；被推 10 cm 後 0.32 s 修正回來。

- **跟計畫書不一樣的地方**：靜止但原地轉得比 0.3 rad/s 快時（瞄準轉車），那幾筆先不用，但累積平均保留，不重來。照原本的做法，每次轉完車第 1 筆會整筆取代，車頭角跳 0.5° 左右，TEL 洞（當時門檻 ±0.3°，11/18 放寬到 0.6°）會一直重新瞄準、射不出去。
- **車身傾斜和碰撞**：用 Pigeon 2 的 pitch、roll、加速度。disable 時記下的讀數當「水平」基準。碰撞門檻是 `DriveConstants.collisionAccelThresholdGs`（★ 0.8 g）。
- **瞄準時等不等 LiDAR**：LiDAR 正在觀察大跳動時，射擊會先等，但最多等 1 s，之後只用里程計照樣射。
- **純里程計**：`/rio/odom` 送的是純里程計，開機後不重設、不含 LiDAR（AMCL 要連續的里程計）。

## 瞄準：AimHeadingTracker（`util/AimHeadingTracker.java`）

用拍照當下的位姿算出「相機應該看到目標在哪」，跟相機實際看到的相減，就是我們的位姿或車頭角偏了多少：

- 取最近 5 筆（0.3 s 內）的中位數，限制在 ±2.5°，加到幾何目標角上。
- 角速度低於 0.5 rad/s 才開始用。同一格短暫沒資料時，沿用上一次的修正 1 s。
- 電腦模擬：LiDAR 地圖偏 10 cm 時，沒有相機射出時最大偏 2.2°，有相機修正後 0.46°。
- **目標的位置用洞真正的水平位置**（`FieldConstants.holeTarget`）：板子往後仰（★ `boardTiltDeg` 85°，跟 TEL-PI 的 `led_detector.yaml` 的 `board_tilt_deg` 是同一個值），越高的洞越後面，TEL 洞比底邊後退約 0.25 m。車頭角（`ShotCalculator`）也瞄這裡；仰角表的距離還是量到板子底邊。2026/10/31 跟視覺 Pi 對接時發現原本只瞄底邊：上半場打側欄時相機修正一直有 ±0.55°（下排）～±1.28°（TEL），沒有相機時側欄 TEL 會偏約 7.6 cm（容許 ±6.1 cm），下半場打對面那欄 TEL 差約 2°。
- ★ 要校正：`cameraMountYawRad`（相機光軸和車頭的偏差，用實際射擊校正）、`cameraPositionOnRobot`（相機在車上的位置，先填 TEL-PI 的 `led_detector.yaml` 的估計：往前 0.20 m；量好兩邊一起改。10/31 前是 0，相機多轉 2° 時只修 1.88°）。修正量常頂到 ±2.5°，代表位姿或相機外參有偏差。

## 對手（下半場，`util/OpponentGuard.java`）

- **安全距離**：對手半對角線 35 cm ＋ 邊界 20 cm ＋ 我方半對角線 35 cm，兩車中心至少保持約 0.9 m。
- **依距離限速**：往對手方向的速度要滿足 v × 0.2 s ＋ v² ／（2 × 6 m/s²）≤ 剩下的距離（3 m/s 約要 1.35 m）。只限制「靠近」的分量，橫移、後退不受影響。現在的位置和 0.4 s 後的預測位置都看。
- **延遲補償**（2026/11/11）：Pi 送的位置是 LiDAR 擷取那一刻的，roboRIO 收到時已經約 0.1 s 前（定位避障 Pi 實測，95% 0.12 s）。`OpponentGuard.Opponent` 帶著擷取時間（`/pi/opponents` 的第一個數），`position(現在)`、`predicted(現在, dt)` 用 x ＋ vx ×（現在 − 擷取時間 ＋ dt）；「現在」用 `Timer.getTimestamp()`（AdvantageKit 下是這個迴圈開始的 FPGA 時間，跟 NT server 時間同一個時鐘）。對手 2 m/s 時不補會差約 20 cm。延遲最多補 0.5 s，擷取時間在未來就不補。`limit`、`isOccupied`、`minClearance` 都要傳「現在」。
- **資料停了**：`Perception.isOpponentDataFresh()`＝定位避障 Pi 在線、而且 `/pi/opponents` 0.5 s 內有變（下半場 Pi 每圈都送，沒有對手時只有擷取時間）。不是 true 時 `getOpponents()` 是空的、但不代表沒有對手：下半場自動就當成看不到對手、降到 1 m/s（見「失效時的備援」）。
- **哪些時候生效**：自動期間開車時；手動期間只在 `Teleop/OpponentGuard` 打開（預設開）、而且是下半場時。
- **備用點**：我方射擊點後退 0.8 m、往外側 0.6 m（★ `FieldConstants.backupSetbackMeters`、`backupOutwardMeters`，到現場確認不會撞牆）。離板子 3.8–4.6 m，仰角表在這段先填了模型算的起始值，**一樣要實射校正**。這個距離的 TEL 洞對出球速度很敏感：轉速差 1% 落點就差約 7 cm（洞只容許 ±6.5 cm）。

## Xbox 搖桿（接 Driver Station USB 0 號）

| 按鍵 | 功能 |
|---|---|
| 左搖桿 | 平移（場地座標：往上推＝朝九宮格板） |
| 右搖桿左右 | 旋轉 |
| LT 按住 | 慢速模式（35%） |
| RB 按住 | 改用車身座標（推前＝車頭方向） |
| 十字鍵 左／右 | 選欄：左欄、中欄、右欄 |
| 十字鍵 上／下 | 選排：下排、中排、上排（disable 時也能先選） |
| **RT 按住** | 自動瞄準＋連發：轉車 → X 鎖死 → 一顆一顆射；這一格射滿自動停並短震 |
| **A** | 自動瞄準＋單發（不管這格滿了沒，補射用）。開始時藍輪、星形輪先反轉 0.3 s，把擠在星形輪前的球拉回去 |
| Y | 預轉開關：飛輪、星形輪先轉，仰角先調到選的格子（開往射擊點路上用） |
| B | 全部停：飛輪、星形輪停、仰角收回、中斷射擊 |
| X 按住 | X 鎖死 |
| LB 按住 | 手動退球（藍輪、星形輪反轉） |
| Start | 車頭歸零（車頭朝九宮格板時按） |
| Back | 位姿對位：車子停在射擊點時按，位置設成射擊點（車頭角保留陀螺儀的值） |
| 按右搖桿 R3 | 仰角重新歸零（低電壓往收起止點靠） |

- **搖桿震動**：短震＝這一格射滿；長震＝沒球、連續卡球、仰角沒歸零。
- **手動期間的射擊**：一樣會用 LiDAR 融合的位姿和相機修正。
- **TEL 洞**：手動期間燈已經熄了（只亮 60 秒），所以十字鍵選不到。要開放請改 `Constants.teleopAllowTel`。

## test1 搖桿（測試用第二支，接 Driver Station USB 1 號）

規則只能用 1 個遙控器，**上場前拔掉**。沒接的時候，程式當成它沒動，也不會一直跳「搖桿沒接」的警告。

在 Driver Station 的 USB 分頁確認它排在 1 號。如果只插 test1 一支，它會排到 0 號，用的就變成上面那套按鍵。

| 按鍵 | 功能 |
|---|---|
| 左搖桿 | 平移（場地座標；主搖桿有推的時候以主搖桿為準） |
| 右搖桿左右 | 旋轉 |
| **A** | shooting_state：飛輪、星形輪轉定值（仰角不動）。飛輪用 LT 選的那一段 |
| LT | 飛輪轉速換下一段：**level1 → level2 → level3 → TEL → level1**（開機預設 level1；shooting_state 中按下立刻換轉速，disable 時也能先選）。四段轉速寫在程式裡：`ShooterConstants` 的 `test1FlywheelRpmLevel1`、`Level2`、`Level3`、`Tel`（都先是 3000 ★），改了要重新 deploy。現在選哪段看 `Test1/FlywheelLevel` |
| **B** | 藍輪定速連續送球，一直轉到按 RT。飛輪、星形輪都要到目標的 90% 才會轉，所以先按 A；先按 B 的話會等 A 轉起來 |
| RB／LB | 仰角上升／下降：按住就連續動（預設 30°/s），按一下至少走一格（預設 1°）（被 16°–56° 的軟體限位擋住；往下調時一樣先降過頭再往上，消背隙） |
| Y（按住） | 手動退球：星形輪、藍輪（蛛網輪）反轉，放開就停（跟主搖桿的 LB 一樣；會中斷 B 的送球，放開後要再按 B） |
| 十字鍵下（按住） | 只有藍輪反轉（卡球時把球退回儲球道），星形輪照常；放開就停（會中斷 B 的送球，放開後要再按 B） |
| **RT** | stop_state：飛輪、星形輪、藍輪停，主搖桿的預轉也一起關；仰角留在原位 |
| Start | field-centric 車頭歸零：車頭現在朝的方向變成「前」 |
| X（按住） | 輪子擺成 X 字鎖死，跟主搖桿的 X 一樣 |

- **定值**：在 SmartDashboard 的 `Test1/StarRpm`（2500）、`Test1/BlueRpm`（90）、`Test1/PivotStepDeg`（1）、`Test1/PivotRateDegPerSec`（10）。重開機會回到預設值。
- **disable 之後**回到 stop_state。主搖桿的 B 也會把 test1 停掉。
- **跟主搖桿一起用**：
  - 主搖桿的射擊會中斷 test1 的送球。
  - 主搖桿的 Y 預轉開著、test1 又不在 shooting_state 時，RB／LB 調的仰角會被蓋掉。

## testPID 搖桿（調 PID 用的第三支，接 Driver Station USB 2 號）

跑 SysId 用，比賽前拔掉。Driver Station 用 TeleOperated。完整調參流程見 [TUNING.md](TUNING.md)。

| 按鍵 | 功能 |
|---|---|
| LB／RB | 選機構：Drive → Flywheel → Pivot → Star → Blue（看 `TestPID/Mechanism`，開機預設 Drive） |
| A（按住） | SysId Quasistatic Forward |
| B（按住） | SysId Quasistatic Reverse |
| X（按住） | SysId Dynamic Forward |
| Y（按住） | SysId Dynamic Reverse |

放開就停，換機構也會停。飛輪、星形輪、藍輪測試前先把球拿掉；仰角要先歸零，Forward 從低角度、Reverse 從高角度開始。

## 檔案

```
frc/robot/
  Robot.java             AdvantageKit LoggedRobot（實車寫 USB 隨身碟 /U/logs）
  RobotContainer.java    子系統、Pi 資料接到融合／瞄準、送資料給 Pi、自動選單、Xbox 對應
  Constants.java         執行模式、搖桿埠（主搖桿 0、test1 搖桿 1）
  FieldConstants.java    場地尺寸、射擊點、備用點、起始框（★ 到現場實量）
  MatchSettings.java     儀表板選上／下半場、左右側
  auto/
    MatchAuto.java           比賽狀態機（開到點 → 到點 → 射擊 → 完成），接續
    ShotPlanner.java         射擊順序與配球
    AutoConstants.java       自動期間的參數（★）
    PhaseReporter.java       目前階段 → /rio/phase
    StartPoseBroadcaster.java  disable 時每 1 s 把起點送給定位避障 Pi（/rio/initial_pose）
    MatchProgress.java、ProgressIO*.java   進度存檔
  commands/
    DriveToShootingPointCommand.java   Nav2／直線路徑／最後一段定位
    ShotPlanCommand.java     照計畫一格一格射
    AimAndShootCommand.java  射擊狀態機（手動、自動共用）
    DriveCommands.java       手動駕駛（慢速、車身座標、紅線防護、對手限速）、底盤特性量測
  shooting/                  位姿 → 車頭角、仰角、轉速；選格；射擊紀錄
  util/
    LidarPoseGate.java       LiDAR 位姿檢查、信任度、靜止累積平均
    AimHeadingTracker.java   相機修正車頭角
    OpponentGuard.java       對手限速、射擊點有沒有被佔住
  subsystems/drive/          swerve（Vortex＋SPARK Flex＋CANcoder）、PoseEstimator、LiDAR 融合、純里程計、傾斜／碰撞
  subsystems/shooter/        飛輪（Kraken X60）＋仰角（NEO，止點歸零、消背隙、重力前饋、仰角表）
  subsystems/feeder/         藍輪放球、星形輪預加速、CANrange 計數、90% 互鎖、卡球處理
  subsystems/perception/     兩片 Orange Pi 的所有資料（NT 實作、模擬用的兩片假 Pi）
```

## 第一次上車前一定要改的（常數檔裡標 ★ 的）

1. **CAN ID**：`DriveConstants`（SPARK 1–8、Pigeon 9、CANcoder 21–24）、`ShooterConstants`（飛輪 10、仰角 11）、`FeederConstants`（藍輪 12、星形輪 13、CANrange 14）。
2. **方向**：每顆馬達的 `Inverted`。先用低速確認：飛輪正轉把球往外射、仰角正電壓角度變大、藍輪／星形輪正轉把球往飛輪送。
3. **減速比與輪徑**：飛輪、仰角、藍輪、星形輪，以及 swerve 的 `driveMotorReduction`、`turnMotorReduction`、`wheelRadiusMeters`（現在填的是範例值）。
   - 轉速目標不能超過「馬達空載 ÷ 減速比」的 85%，不然到不了速、一顆球都放不出去。星形輪 3:1 時上限約 1600 RPM（`starShootRpm` 現在 1500），換減速比要一起改；超過時儀表板會跳紅色警示。
4. **仰角**：`pivotStowAngleRad`（收起止點的真實仰角）、軟體限位、`pivotHomingVolts` 的正負號（往止點的方向）。
5. **底盤**：`trackWidth`／`wheelBase`、車框半長／半寬（紅線防護、對手限速用）、四個模組的方向與零點（見下一節）、陀螺儀（Pigeon 2；若是 navX 要先裝 Studica vendordep 再加 GyroIONavX）。
6. **送球**：`blueRotationsPerBall`、`canrangeProximityThresholdMeters`（設在有球和背景距離中間）。
7. **場地**（`FieldConstants`）：射擊點、起始框、備用點、板子傾斜（`boardTiltDeg`，TEL-PI 的 `board_tilt_deg` 一起改），到駁二現場實量。
8. **相機**：`AimHeadingTracker.cameraMountYawRad`、`cameraPositionOnRobot`。

## Swerve 模組設定（CTRE CANcoder）

程式開機時會用 CANcoder 的角度設定轉向馬達的內建編碼器，PID 用內建編碼器在 SPARK Flex 上跑；之後模組靜止時兩者差超過 2°、或轉向 SPARK 中途重開，會自動重新對齊。

1. **不要在 Phoenix Tuner X 設 CANcoder 的 Magnet Offset**：程式啟動時會把它設成 0，零點改在 `DriveConstants` 的 `xxxZeroRotation`。
2. **方向檢查（一定要在第一次 enable 前做，方向錯的話轉向會一直打轉）**（disable 狀態，AdvantageScope 看 `Drive/ModuleN/TurnAbsolutePosition` 和 `TurnPosition`）：從上往下看，用手把模組逆時針轉，兩個值都要變大。`TurnAbsolutePosition` 變小 → 那個模組的 `turnCancoderClockwisePositive[i]` 改 true；`TurnPosition` 變小 → 那個模組的 `turnInverted[i]` 改 true（兩個都是陣列，順序 FL, FR, BL, BR，四個模組分開檢查）。
3. **零點**：四個 `xxxZeroRotation` 先保持 0，deploy 後把四個輪子轉到朝正前方（每個模組的齒輪朝同一側），讀 `TurnAbsolutePosition`（弧度），填成 `new Rotation2d(讀到的值)`；如果是在 Phoenix Tuner X 讀 Absolute Position（單位是圈），要填成 `Rotation2d.fromRotations(讀到的值)`。再 deploy 一次。往前推搖桿時如果某個輪子往後轉，把那個模組的零點加 π。
4. **減速比**：`turnMotorReduction` 填錯時，`TurnPosition` 轉一圈會跟 `TurnAbsolutePosition` 對不上，`TurnEncoderResyncCount` 會一直增加，儀表板也會跳「一直要重新對齊」的警示。開機後這個數字是 1 才正常。程式也會自己比「CANcoder 轉的量 ÷ 馬達編碼器轉的量」，記在 `TurnEncoderRatio`（正常 ≈ 1，0 代表還沒量到）：比值是負的（方向相反）或大於 1.8 時，靜止重新對齊會越對越歪、讓模組自己一直轉，程式會停用靜止對齊（`TurnResyncDisabled` = true）並跳紅色警示，修好設定重新開機才會恢復。

## 建議的調整順序

> PID／前饋的完整調參流程（USB 紀錄 → SysId → AdvantageScope 即時微調 → 抄回常數）寫在 [TUNING.md](TUNING.md)。

1. **底盤**：模組方向與零點（上一節）→ auto 選單跑「Drive Simple FF Characterization」量 kS、kV →「Wheel Radius Characterization」校輪徑。
2. **飛輪**：調 `flywheelKv` 讓空轉誤差接近 0，再加 kP。看 `Shooter/FlywheelReady` 能不能穩定變 true。
3. **仰角**：
   - 確認歸零（enable 時會把編碼器設成止點角度）。
   - 調 `pivotKg` 讓停在 45° 不會掉，再調 kP。
4. **送球**：
   - 用單發（A）看 CANrange 觸發時，第一顆已經碰到星形輪、第二顆還被藍輪擋住。
   - 裝滿 27 顆連放 50 次，不能有「兩顆一起出去」。
5. **車頭 PID**：調 `AimAndShootCommand` 的 `ANGLE_KP/KI/KD`，看 `Shoot/HeadingErrorDeg` 多快收到門檻內（九宮格 1.5°、TEL 0.6°，`ShotCalculator`）。
6. **仰角表**：
   - NT 上把 `/Tuning/Calibration/Enabled` 打開，手動輸入 `PivotDeg`、`FlywheelRpm` 實射。
   - 在 2.95／3.08／3.46 m 找出每一排的仰角，填回 `ShooterConstants` 的表。
   - 下半場備用點會用到 3.8–4.6 m，這段也要補。
7. **保底自動**（第 1 層）：
   - auto 選「保底自動（不用 Nav2…）」跑上半場。
   - 先把 `AutoConstants.fallbackMaxSpeed` 調低（例如 1.0）跑幾次，再往上加。
   - 看 `Auto/Drive/DistanceMeters`，還有車子有沒有停準射擊點。
8. **LiDAR**（第 2 層）：
   - 接上定位避障 Pi，看 `LidarGate/LastResult` 和各拒收原因的次數，找出最常擋掉資料的條件。
   - 靜止時 `Odometry/Robot` 的抖動要在 1 cm 內。
   - 推一下車，看會不會修正回來。
9. **Nav2**：照計畫書分段把速度往上調（1.5 → 2.0 → 2.5 → 3.0 m/s），roboRIO 端的上限是 `AutoConstants.navMaxLinearSpeed`。看交棒時離射擊點多遠、有沒有衝過頭。
10. **相機**（第 3 層）：校 `cameraMountYawRad`。看 `Aim/CameraCorrectionDeg` 大多要在 ±1° 內。

每格的微調在 NT 的 `/Tuning/Targets/<格子>/HeadingTrimDeg、PivotTrimDeg、FlywheelRpm`，現場可即時改；**重開機就會不見，調好要抄回程式**。

## 儀表板（SmartDashboard）與紀錄

**比賽設定**

- `Match/Half`、`Match/Side`：上／下半場、左右側。決定裝填數、每格上限、射擊點、起始框。
- `Auto Choices`：「比賽自動」（預設）、「比賽自動（接續…）」、「保底自動（不用 Nav2…）」、「不動」、底盤特性量測。

**自動期間的開關**

- `Auto/TelBallsFirstHalf`（3）、`Auto/TelBallsSecondHalf`（2）：TEL 射幾顆。
- `Auto/UseNav2`（true）：關掉的話，比賽自動也走直線路徑。

**手動期間的開關**

- `Teleop/RedLineGuard`：紅線防護。
- `Teleop/StopWhenCellFull`：連發射滿自動停。
- `Teleop/OpponentGuard`：下半場對手限速。

**射擊紀錄**

- `ShotBook/ResetAll`：射擊紀錄歸零。
- `ShotBook/Reload`：補球後剩餘球數回滿。

**AdvantageKit 輸出**

| 類別 | 輸出 |
|---|---|
| 自動 | `Auto/Phase`、`Auto/Plan`、`Auto/Step`、`Auto/Designated`、`Auto/Drive/Stage`、`Auto/Drive/FallbackReason`、`Auto/Drive/SlowNoOpponentData`、`Auto/UsingBackupPoint`、`Auto/PlanStopReason`、`Auto/Warning` |
| Pi | `Perception/NavPiOnline`、`Perception/VisionPiOnline`、`Perception/NavHeartbeatAgeSec`、`Perception/VisionHeartbeatAgeSec`、`Perception/DesignatedCell`、`Perception/NavStatus`、`Perception/NavCmdAgeSec`、`Perception/OpponentCount`、`Perception/OpponentDataFresh`、`Perception/OpponentsAgeSec`（多久沒變）、`Perception/OpponentsLatencySec`（擷取到現在多久，平常約 0.1 s） |
| 融合 | `LidarGate/LastResult`、`LidarGate/<原因>`（各原因次數）、`LidarGate/AveragingCount`、`LidarGate/MovedResets`、`Odometry/OdometryOnly`、`Drive/TiltDeg`、`Drive/CollisionCount` |
| 瞄準 | `Aim/CameraCorrectionDeg`、`Aim/CameraSampleCount`、`Shoot/State`、`Shoot/HeadingErrorDeg`、`Shoot/CameraCorrectionDeg` |
| 進度 | `Progress/Summary`、`ShotBook/Grid`、`ShotBook/RemainingBalls` |

Pi 傳來的資料都記成 AdvantageKit 的 input，賽後可以在電腦上重播整場自動、改參數重跑。

## 在電腦上模擬

VS Code 執行「WPILib: Simulate Robot Code」，Sim GUI 裡把 Xbox 搖桿拖到 Joystick 0（test1 搖桿拖到 Joystick 1）。

- **假的 Orange Pi（兩片）**（`PerceptionIOSim`）：會送兩個 heartbeat、加了雜訊的 AMCL 位姿、亮燈的 TEL 洞（隨機）、相機偏角和簡化的 Nav2 指令。Sim GUI 切到 Autonomous 再 enable，就能把整場自動跑一遍。
- **模擬其中一片 Pi 離線**：SmartDashboard 的 `Sim/NavPiOnline`（定位避障 Pi）、`Sim/VisionPiOnline`（視覺 Pi）取消勾選，看備援有沒有照「失效時的備援」切換（例如只關視覺 Pi，車子照樣走 Nav2，但不射 TEL）。
- **球路模型**：藍輪 → CANrange → 星形輪 → 飛輪掉速，可以把射擊流程跑一遍。
- **模擬仰角 SPARK 重開**：SmartDashboard 的 `Sim/PivotSparkReset` 打勾，可以看重新歸零的流程。
- **模擬存檔**：寫在專案的 `build/tel_progress_sim.txt`。

**單元測試**（2026/11/11 起有）

```
./gradlew test
```

- `src/test/java/frc/robot/util/OpponentGuardTest.java`：延遲補償（延遲 100 ms、對手 2 m/s 時現在的位置、0.4 s 後的預測都往前 20 cm；限速、射擊點有沒有被佔住、離對手多遠都用補過的位置；延遲的上下限）。
- `src/test/java/frc/robot/subsystems/perception/PerceptionOpponentsTest.java`：Perception 收 `/pi/opponents`（帶著擷取時間；沒有對手時只送擷取時間算新的；Pi 在線但資料停了 0.5 s 就不是新的、恢復後馬上又是；Pi 離線）。用 HAL 的模擬時鐘一次走 20 ms。
- `src/test/java/frc/robot/auto/StartPoseBroadcasterTest.java`（11/12）：disable 時送起點（第一圈馬上送、之後每 1 s，50 Hz 累加時間也不會拖到 1.02 s；換左右側馬上送新的；不能送時一筆都不送、改回來馬上送；什麼時候可以送：disable、開機後還沒 enable 過、不是「接續」）。

**無頭比賽模擬（不開 Sim GUI，一次跑 11 個情境）**

```
./gradlew simulateMatch                 全部 11 個情境（每段開一個新的 JVM）
./gradlew simulateMatch -Pscenario=3    只跑第 3 個（也可以 1,5,8）
```

- Git Bash 裡系統的 java 是 8 的話（這台筆電就是），Gradle 會說要 Java 17：先 `export JAVA_HOME=/c/Users/Public/wpilib/2026/jdk`（`scripts/pi_link_test.sh` 會自己設）。
- 情境在 `src/test/java/frc/robot/sim/SimScenarios.java`：兩場正常的上半場，加上 LiDAR 地圖偏、兩片 Pi 都離線、Pi 開車途中離線、Nav2 當掉＋卡球、放球瞬間仰角 SPARK 重開、下半場對手佔點、下半場看不到對手、斷電重開接續，和情境 12「下半場開車途中（1.0 s）對手追蹤當掉、定位避障 Pi 在線」（編號 11 是對接測試）。
- 情境可以設**檢查**（`SimScenarios` 的 `.check(說明, 條件)`，條件看 `phaseN.properties` 的指標）：結果寫在 `phaseN.md` 的「檢查」和 `summary.md` 最後一行，沒過的話那一段算失敗、`simulateMatch` 結束碼不是 0。目前只有情境 12 有：當掉之前照常開（≥ 1.5 m/s）、資料停了 0.5 s 之後最快 ≤ 1.05 m/s、Nav2 照用、儀表板跳警示、照樣射。2026/11/11 跑的結果：1.0 s 當掉、1.44 s 判斷資料停了、之後最快 1.00 m/s，6／6 過。
- 假的定位避障 Pi 的對手（`PerceptionIOSim`）跟真的一樣：只在下半場送、每 0.1 s 一次、擷取時間是 0.1 s 前（`opponentLatencySec`）、位置是擷取那一刻的；`opponentTrackerRunning = false` 模擬 opponent_tracker 當掉（heartbeat 照跳）。
- 每場跑 disable 1 s → 自動 60 s → 手動 10 s（按住 RT 連發）。每顆球用真值估算有沒有進（左右看車頭方向、上下用仰角表的彈道模型），算出估計分數。
- 結果在 `build/sim-results/`：`summary.md` 總表；`run-XX/phaseN.md` 事件和每顆球；`phaseN.wpilog` 可以用 AdvantageScope 開；`phaseN.csv` 是每 20 ms 的時間軸。
- 同一個情境每次跑的結果逐位元相同（模擬時鐘固定從 1 s 開始），所以改了自動、射擊、送球的程式之後跑一次，跟上一次的 `summary.md`、`phaseN.csv` 比，有差就是程式造成的（`.wpilog` 有真實時間的欄位、`.properties` 第一行是存檔日期，這兩個每次都不一樣）。2026/10/29 的結果和修正在 [SIMULATION_REPORT.md](SIMULATION_REPORT.md)；10/31 的基準是 `build/sim-final-1031/`（10/31 改成照板子傾斜瞄準之後，分數跟 `sim-final` 一樣）。
- **現在的基準是 `build/sim-results/`（2026/11/12，`blueReleaseRpm` 改回 90 之後）**：情境 1–10 的 `summary.md` 跟 11/06 的 `build/sim-results-1106/` 逐位元相同（`phaseN.csv` 只有情境 4、5 幾列車頭角的 `-0.000`／`0.000` 不一樣，數值相同），情境 12 6／6 過、18 顆射完。
- 2026/11/11 的紀錄：`build/sim-before-1111/`（改對手延遲補償之前）和 `build/sim-results-1111-blue250/`（改之後）都是 `blueReleaseRpm` 250 時跑的，兩個的情境 1–10 逐位元相同，證明對手的改動沒有影響。那時每個情境都「連續卡球，停止放球」（上半場只射出 11 顆、28 分）。**11/12 查到原因：`FeederConstants.blueReleaseRpm` 是 250，已經改回 90**。11/06 18:34 照模擬結果改成 90（那行註解寫的「150 RPM 以上一次放球會多送 1～2 顆（250 每場只射 9 顆），90 正常」就是那時寫的），18:42 跑出 27 顆；18:57 在 VS Code 又存成 250（註解沒改）。在專案複本裡逐一換回來跑全部 10 個情境：只把藍輪改回 90，結果就跟 11/06 逐位元相同；只把 `ShooterConstants.interlockFraction` 改回 0.90（11/06 19:00 被改成 0.10）沒有任何差別；`AimAndShootCommand` 11/07 的存檔內容沒變；飛輪減速比 1.25、`DriveConstants` 不影響這幾個數字。卡球的樣子：直驅藍輪停下會滑，一次放球帶出 2～3 顆，多的那幾顆沒瞄準就射出去、也沒算到，結束時儲球道已經空了，程式卻以為還剩 16 顆，一直放不出球 → 連續卡球。實車如果發現 90 推不動球、要調高，先看一次放球會不會送出兩顆以上。

**跟真的視覺 Pi 對接測試**（2026/10/31）

筆電上的 roboRIO 模擬當 NT server，視覺 Pi 上跑真的程式（vision_bridge、led_detector、yolo_aim），經 SSH 反向通道連過來。相機用 Pi 上的 fake_camera（照 roboRIO 送的 `/rio/pose` 畫整片九宮格板、亮一格），YOLO 先用 FRC 的 fuel 模型（還沒有 TEL 模型）。定位避障 Pi 不用開，roboRIO 照它離線的備援走（直線路徑、只用里程計）。

筆電要接上 Pi（USB 網卡有 `10.69.98.x/24`，這台是「乙太網路 6」的 `10.69.98.5`），在 Git Bash：

```
bash scripts/pi_link_test.sh -c 2            亮右欄
bash scripts/pi_link_test.sh -c 0 -y 2.0     亮左欄，相機比 config 多往左轉 2°（roboRIO 的修正應該約 −2°）
bash scripts/pi_link_test.sh -c -1           都不亮：不射 TEL
bash scripts/pi_link_test.sh -c 1 -s 12      開賽 12 秒停掉 Pi 的視覺程式：已經鎖定的 TEL 照射，只用幾何目標角
bash scripts/pi_link_test.sh --all           上面幾種加亮中欄、開車途中（2 s）停掉 Pi，一共 7 種，約 20 分鐘
```

TEL-PI 的 VS Code 也有「電腦＋Pi：對接測試」。2026/10/31 的結果（7 種都兩邊 PASS，找到、改掉的問題）在 [SIMULATION_REPORT.md](SIMULATION_REPORT.md) 最後一節。一次約 2.5 分鐘，腳本做的事：

1. `ssh -R 5810:127.0.0.1:5810 ros2@10.69.98.12`：Pi 的 `127.0.0.1:5810` 接到筆電的 5810（模擬的 NT server），不用改 Windows 防火牆。
2. 在那個連線裡跑 Pi 的 `e2e_test.sh rio`：停 `tel-vision.service`，開 `vision.launch.py nt_server:=127.0.0.1 camera:=false yolo_config:=yolo_aim_frc_fuel.yaml`、fake_camera、紀錄的節點，印 `ready`。
3. 筆電跑 `./gradlew simulateMatch -PrealPi -Pcell=…`：disable 等 Pi 連上，自動 60 s，手動 10 s（按住 RT）。
4. 跑完叫 Pi 收尾、開回服務（Ctrl+C 中途停也會），兩邊的總結都印出來，兩邊都 PASS 才 PASS。

結果在 `build/pi-link/日期時間_條件/`：

- `run-11/phase0.md` 的「視覺 Pi 對接」：roboRIO 這邊的 OK／NG。包括 `Perception/VisionPiOnline`、指定格、TEL 射哪一欄、`/pi/vision/aim` 收到時是拍照後多久、偏角跟「照 TEL-PI 的幾何和真值算的」差多少、時間戳差幾 ms（車子在轉時的殘差對角速度擬合）、用上的相機修正跟預測的一不一樣、停掉 Pi 之後的備援。
- `run-11/phase0_aim.csv`：每一筆 `/pi/vision/aim`；`run-11/phase0.wpilog`：AdvantageScope 開，看 `Perception/*`、`Aim/*`。
- `pi/`：Pi 那邊的紀錄（`report.txt`、`launch.log`、`data.json`）；`pi.log`、`gradle.log`：兩邊的輸出。

說明：

- 開關是 `Constants.simUseRealPi`（`-Dtel.realPi=true` 或環境變數 `TEL_REAL_PI=1`）：模擬改用 `PerceptionIONetworkTables`，底盤、發射、送球照舊模擬。不開時跟以前一模一樣（10/31 確認 10 個情境逐位元相同）。
- **為什麼要照真實時間跑**：模擬裡 NT server 時間就是 HAL 的模擬時鐘（暫停時也停）。Pi（pyntcore）一連上就算一次時差，之後不會重算（10/31 實測 75 秒都沒有）。所以 NT server 一開（`new Robot()`），模擬時鐘就要照真實時間走，之後跟著牆上的時鐘一次走約 1 ms。原本時鐘停著的時候 Pi 就連上了，算出來的 NT server 時間一直比真的快（快了時鐘停著的那一段）：偏角一筆都送不出去，位姿也被當成很舊的資料。
- Pi 那邊也可以分開跑（兩個終端機）：Pi 上 `bash ~/ros2_ws/src/tel_vision_bringup/scripts/e2e_test.sh rio -c 2`（要在 `ssh -R 5810:127.0.0.1:5810 ros2@10.69.98.12` 的連線裡），印 `ready` 之後筆電跑 `./gradlew simulateMatch -PrealPi -Pcell=2`。

**跟真的定位避障 Pi 對接測試**（2026/11/12，TEL-NAV 第 6 部分）

做法跟上面一樣，換成定位避障 Pi（`ros2@10.69.98.11`）：Pi 上跑真的 nav_bridge、AMCL、Nav2、對手追蹤，LiDAR 掃描用 Pi 上的 fake_scan 照 Pi 收到的 `/rio/odom` 合成（模擬裡 `/rio/odom` 從開機的 (0, 0, 0) 算起、里程計就是真值，所以真值 = 起始框 ∘ `/rio/odom`）。車子照 Nav2 的速度指令開（Nav2 失敗、Pi 離線就改走直線），`/pi/lidar/pose` 經 LidarPoseGate 融合。視覺 Pi 不用開（roboRIO 照它離線的備援：不射 TEL、只用幾何目標角）。

```
bash scripts/nav_link_test.sh                 左側、上半場
bash scripts/nav_link_test.sh --side right    右側
bash scripts/nav_link_test.sh --half second   下半場（Pi 的 fake_scan 放一台停著的對手和球，對手追蹤送 /pi/opponents）
bash scripts/nav_link_test.sh -s 3            開賽 3 秒停掉 Pi 的程式：之後要改走直線
bash scripts/nav_link_test.sh --all           上面 4 種，約 10 分鐘
```

TEL-NAV 的 VS Code 也有「電腦＋Pi：對接測試（roboRIO 模擬）」。跟視覺 Pi 的差別：

- `./gradlew simulateMatch -PrealPi -Pwhich=nav [-Pside=right] [-Phalf=second] [-PstopAt=3] [-PsettleSec=20]`（`SimScenarios.realNavPi()`）：等的是 `Perception/NavPiOnline`，連上之後再 disable 著送 `settleSec`（預設 20 s）的里程計：Pi 的 Nav2 要有 TF odom → base_link（nav_bridge 收到 `/rio/odom` 才有）才開得完，不然開賽第一段改走直線。
- roboRIO 這邊的判斷在 `NavLinkRecorder.java`（`LinkRecorder` 介面，視覺 Pi 的是 `PiLinkRecorder`），寫在 `run-11/phase0.md` 的「定位避障 Pi 對接」：連上、`NavPiOnline` 一直 true；`/pi/lidar/pose` 幾筆、收到時是擷取時間之後多久（超過 0.25 s 的比例）、跟擷取時間那一刻的真值差多少（停著、在動）、時間戳偏差（沿著移動方向的誤差 ÷ 速度）、LidarPoseGate 收了幾成、融合後的位姿最多差多少；每一次開往射擊點有沒有用 Nav2、有沒有改走直線（原因）、有沒有逾時（`AutoConstants.driveTimeoutSec`，11/12 起算「注意」：照樣 PASS，但會印出來）；下半場對手資料新不新；射了幾顆。每一筆 LiDAR 位姿在 `run-11/phase0_lidar.csv`。
- Pi 那邊是 TEL-NAV 的 `scripts/rio_link_test.sh`（總結：nav_bridge 連上、Nav2 開好、沒有節點掛掉、fake_scan 的 AMCL 誤差）。

## 還沒做／要注意

- **做好了（11/12）：disable 時就送 `/rio/initial_pose`**（11/12 跟真的定位避障 Pi 模擬對接時發現，使用者決定由 roboRIO 這邊改）。原本只在自動開始時送，約 40 ms 後就送第一個目標點；車子擺在左邊起始框時，Pi 的 AMCL 開賽前一直以為在右邊（`amcl.yaml` 的起點；停著不會更新），AMCL 的 TF 又晚 0.5 s 才讓 Nav2 看到新起點，第一段 Nav2 規劃失敗、改走直線。改成（`auto/StartPoseBroadcaster.java`，`RobotContainer.periodic` 每圈呼叫）：disable 時照 `MatchSettings.getStartPose()`（儀表板的左右側）送，第一圈、換了左右就馬上送，之後每 1 s 一次（nav_bridge 只收 1 s 內的）；開賽時 `MatchAuto` 照樣再送一次。不送的時候：選了「接續」（車子還不在起始框），還有**開機後 enable 過之後**（跟「第一次 enable 之前，位姿跟著起始框」同一個條件）：比賽中被 disable（Driver Station 斷線、Practice 模式自動和手動之間的 Delay）時車子不在起始框，送了會把 AMCL 拉回起點、手動期間的 LiDAR 位姿全錯。所以開機後先 enable 測試過的話，比賽前要 Restart Robot Code（見「賽前」）。AdvantageScope：`Auto/SendingStartPose`（現在送不送）、`Perception/InitialPoseTime`（每送一次一筆）。驗證：`./gradlew test`（`StartPoseBroadcasterTest` 6 個）；`simulateMatch` 不接 Pi 的 12 段跟改之前逐位元相同（只多送 `/rio/initial_pose`，假的 Pi 不理它）；跟真的定位避障 Pi 對接 `nav_link_test.sh --all` 4 種都 PASS，第一段都用 Nav2、沒有規劃失敗（之前 FAIL 的下半場也是）。細節在 [SIMULATION_REPORT.md](SIMULATION_REPORT.md) 最後一節、TEL-NAV 的 HANDOFF「待確認」開賽第一段那一項。
- **做好了（11/12，Pi 那邊改的）：從左邊起始框出發 Nav2 開得慢**（11/12 對接時發現）：Nav2 自己送的速度指令在場中間只有 0.2–0.4 m/s（右邊 0.7–0.9），左側上半場 9.4 s 才進最後一段、10 s 開車逾時（`AutoConstants.driveTimeoutSec`）；下半場 10 s 逾時時離射擊點還有約 0.85 m，就從那裡開始射。原因在定位避障 Pi：MPPI 的 `regenerate_noises: false`，整趟用同一組隨機抖動（種子固定，開機後第一趟每次都一樣），這組剛好讓左邊出發時車頭一直往左轉、放慢；TEL-NAV `nav2.yaml` 改成 true 之後重跑 `nav_link_test.sh --all` 4 種都 PASS、開車都是 OK：左側 6.1 s、下半場 8.6 s 進最後一段（下半場 9.5 s 到，離 10 s 逾時只剩約 0.5 s，是繞對手的窄通道慢）。這邊的程式沒改。對接測試（`NavLinkRecorder`）11/12 起把「開到射擊點逾時」算「注意」（照樣 PASS，`phase0.md` 和最後印的結果會寫「開到射擊點逾時」）。見 SIMULATION_REPORT.md 最後一小節、TEL-NAV 的 HANDOFF「待確認」。
- **Orange Pi 端**：兩片 Pi 的 ROS 2 節點、bridge、`pi_filters.py` 不在這個專案（在 `../TEL-NAV`、`../TEL-PI`），格式照 [ORANGE_PI_NT.md](ORANGE_PI_NT.md)。
- **對手（2026/11/11 改）**：`/pi/opponents` 的延遲補償和「Pi 在線但對手資料停了 → 1 m/s」只在電腦上用假的 Pi 測過（單元測試、模擬情境 12），還沒跟真的定位避障 Pi 對接。對接時看 `Perception/OpponentsLatencySec`（應該約 0.1 s，Pi 那邊量到 95% 0.12 s；差很多就是時間換算有問題）和 `Perception/OpponentDataFresh`（下半場、Pi 在線時應該一直是 true）。
- **實車驗證**：這裡的流程都只在電腦上用簡化模型跑過。所有 ★ 參數都要實測，尤其是：
  - 車頭 PID
  - 最後一段定位的 PID
  - 保底路徑速度
  - 碰撞門檻
  - 備用點
- **enable 方式**：Driver Station 的 Practice 模式可以把 Autonomous 設 60 秒、Teleop 120 秒，自動切到手動。enable 方式請賽前跟裁判確認。
- **計畫書的兩個 Java 檔**：計畫書附錄說 `LidarPoseGate.java`、`AimHeadingTracker.java` 已經寫過並有測試。這裡的版本是照計畫書規格重寫的；手上有原本的檔案的話，可以拿來對照。
