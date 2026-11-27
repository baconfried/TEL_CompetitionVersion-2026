# Orange Pi ↔ roboRIO NetworkTables 介面

給寫 Orange Pi 端 bridge（pyntcore）的人對照。Orange Pi 有兩片，各自直接連 roboRIO，彼此不經過對方：

| | 定位避障 Pi | 視覺 Pi |
|---|---|---|
| 做什麼 | LiDAR、AMCL、Nav2、對手追蹤 | LED 指定格、YOLO 瞄準 |
| 程式 | `../TEL-NAV/`（`nav_bridge`） | `../TEL-PI/`（`vision_bridge`） |
| IP（★ 待定） | `10.69.98.11` | `10.69.98.12` |
| NT client 名稱 | `tel-nav` | `tel-vision` |
| heartbeat | `/pi/heartbeat` | `/pi/vision/heartbeat` |

roboRIO 端已經照這份格式寫好，程式裡的定義在 `subsystems/perception/PerceptionConstants.java`。格式依計畫書「NetworkTables 傳輸規範」，細節（陣列順序、單位、目標點編號）是這份才定下來的，Pi 端照這裡送就對得上。

## 共通規則

- **連線**：有線、固定 IP，roboRIO 是 NT server（隊號 6998 的預設 IP 是 `10.69.98.2`）。兩片 Pi 都用 `startClient4` 連過去，client 名稱要不同（上表）。
- **只送自己的 topic**：一個 topic 只能有一片在送，兩片送同一個 topic 會互相蓋掉。
- **時間**：陣列裡的「時間」一律是 **NT server 時間，單位秒**。每片 Pi 各自用 `getServerTimeOffset()` 換算：`server_us = local_us + offset`（local 是 `ntcore._now()` 的時間基準），送 `server_us / 1e6`。ROS 的時間戳是系統時鐘，跟 `ntcore._now()` 不是同一個時鐘，不能直接加 offset：先在 ROS 時鐘裡算出資料多舊，再換算（見下面的範例）。還沒同步時 offset 是 None，這時不要送。pyntcore 只在連上時算一次 offset、之後不重算（2026/10/31 實測筆電和視覺 Pi 的時鐘差約 42 ppm，8 分鐘就差 20 ms），所以 Pi 要定期另開一個短暫的 NT client 重新量 offset、改用新的（TEL-PI `nt_time.py` 的 `ServerTimeResync`：每 30 s，client 名稱 `tel-vision-sync`；定位避障 Pi 照抄，名稱用 `tel-nav-sync`）。roboRIO 端不用改，NT 連線列表會看到這些短暫的 client。roboRIO 上 NT server 時間就是 FPGA 時間，拿到就能直接給 `addVisionMeasurement`。
- **送出**：每次 `set()` 之後呼叫 `inst.flush()`（NT4 預設每 100 ms 才送一次）。會連續送的量測（`/pi/lidar/pose`、`/pi/vision/aim`）要用 `sendAll=True`，roboRIO 用 `readQueue()` 收，每一筆都收得到。Pi 的 publisher 都要設 `periodic=0.005`（`flush()` 有 5 ms 的限速，上一個 flush 不到 5 ms 又 flush 時這次不送，要等 publisher 的 periodic，預設 0.1 s），會重複的值（`/pi/vision/designated`、`/pi/nav/status`）要設 `keepDuplicates=True`（ntcore 不送跟上次送出去一樣的值，而且重連後還是拿斷線前送出去的比）；2026/11/01 實測，roboRIO 端不用改，下面的範例沒寫出來，以兩片的 `nt_link.py` 為準。
- **訂閱**：NT4 的 server 預設也是每 100 ms 才把變更送給 client。Pi 訂閱 roboRIO 的高頻資料時要把 `periodic` 調小（`/rio/odom` 0.01、`/rio/pose` 0.02）；目標點、階段、瞄準目標也建議 0.02，不然最多晚 100 ms 才收到。
- **座標系**：Pi 的 map 座標要跟 roboRIO 一樣。原點在作業區「靠操作區、右手邊」的角落，+x 朝九宮格板，+y 朝左（操作手面向九宮格板時的左邊）。角度單位是 rad，0 = 車頭朝九宮格板，逆時針為正。車身座標跟 ROS 的 base_link 一樣（x 往前、y 往左）。
- **heartbeat**：兩片各送自己的（上表）。0.5 秒沒變，roboRIO 就當那一片離線，只退回那一片負責的功能：

| 離線 | roboRIO 改成 |
|---|---|
| 定位避障 Pi | 自動改走 roboRIO 自己的直線路徑、只用里程計；下半場看不到對手，速度上限降到 1 m/s（★ `AutoConstants.noOpponentDataMaxSpeed`；Pi 在線但 `/pi/opponents` 0.5 s 沒變時也一樣，見下面） |
| 視覺 Pi | 指定格還沒鎖定就不射 TEL（已經鎖定就照射），NT 上留著的舊值不採用；瞄準只用幾何目標角 |
| 兩片都離線 | 保底自動：直線路徑、只用里程計、不射 TEL |

## 定位避障 Pi → roboRIO

| Topic | 型別 | 內容（陣列順序） | 頻率 | 選項 |
|---|---|---|---|---|
| `/pi/heartbeat` | int | 每次加一的計數 | 10 Hz | |
| `/pi/lidar/pose` | double[7] | x, y, θ, σx, σy, σθ, 擷取時間 | 10 Hz | sendAll |
| `/pi/nav/cmd_vel` | double[5] | vx, vy, ω（車身座標，m/s、rad/s）, 時間, 目標點編號 | 20 Hz | |
| `/pi/nav/status` | double[2] | 目標點編號, 狀態（0 待命、1 導航中、2 到達、3 失敗） | 有變化時 | |
| `/pi/opponents` | double[1+6n] | 擷取時間, 然後每台對手：id, x, y, vx, vy, moving(0/1) | 10 Hz | |

說明：

- **`/pi/heartbeat`**：名字沿用只有一片 Pi 的時候，現在是定位避障 Pi 專用。
- **`/pi/lidar/pose`**：AMCL 的位姿，σ 從 AMCL 共變異數開根號，時間用這一圈掃描的時間戳（不是送出的時間）。roboRIO 的 LidarPoseGate 會檢查資料新舊、σ、場地範圍、傾斜、速度、碰撞、大跳動，通過的才用。
- **`/pi/nav/cmd_vel`**：「時間」每一筆都會變，roboRIO 靠「值有沒有變」判斷是不是新指令；超過 0.2 s 沒有新指令，roboRIO 就改走直線路徑。目標點編號要填目前在執行的那個 `/rio/nav/goal` 的編號；編號不同的指令，roboRIO 不會執行。速度指令晚到沒辦法補償，算完立刻 `flush()`。
- **`/pi/nav/status`**：收到新目標後先回報「導航中」（1），到了再回報「到達」（2）。roboRIO 要看過一次「導航中」，「到達」才算數；它也會自己在離射擊點 0.3 m 內接手。回報「失敗」（3）時，roboRIO 會改走直線路徑。
- **`/pi/opponents`**：只在半場是 SECOND 時送（disable 時也送），**每一圈掃描都送**，沒有對手時只送擷取時間（`[擷取時間]`）。roboRIO 靠「陣列有沒有變」判斷資料是新的，所以沒有對手也要送，不然會被當成資料停了。位置、速度是 map 座標（m、m/s，α-β 濾波），擷取時間用這一圈掃描的時間戳換成 NT server 時間（跟 `/pi/lidar/pose` 一樣；位置是**擷取那一刻**的，不要自己往前推）。roboRIO 怎麼用（2026/11/11 改）：
  - **延遲補償**：roboRIO 收到時已經是擷取後約 0.1 s（定位避障 Pi 11/11 實測，95% 0.12 s）。OpponentGuard 用 `x + vx ×（現在 − 擷取時間 + dt）` 算「現在」（dt = 0）和「0.4 s 後」（dt = 0.4）的位置（對手 2 m/s 時不補會差約 20 cm）；「現在」是 roboRIO 的 `Timer.getTimestamp()`，跟 NT server 時間同一個時鐘。延遲最多補 0.5 s（擷取時間在未來就不補）。
  - **資料停了**：0.5 s 沒變（`PerceptionConstants.opponentsMaxAgeSec`）就不用，跟 Pi 離線一樣當成看不到對手：下半場自動開往射擊點的速度上限降到 1 m/s（★ `AutoConstants.noOpponentDataMaxSpeed`），儀表板跳「對手資料（/pi/opponents）超過 0.5 s 沒更新」的警示（下半場、Pi 在線時，disable 也會跳，開賽前就看得出 opponent_tracker 有沒有在跑）。
  - `moving` 旗標 roboRIO 只記 log、不用來決定（避障看預測位置，照計畫書）。

## 視覺 Pi → roboRIO

| Topic | 型別 | 內容（陣列順序） | 頻率 | 選項 |
|---|---|---|---|---|
| `/pi/vision/heartbeat` | int | 每次加一的計數 | 10 Hz | |
| `/pi/vision/designated` | int | 亮燈的 TEL 洞：0 = 左欄、1 = 中欄、2 = 右欄，−1 = 不確定 | 有變化時 | |
| `/pi/vision/aim` | double[3] | 目標編號, 偏角（rad，往左為正）, 擷取時間 | 30 Hz | sendAll |

說明：

- **`/pi/vision/aim`**：偏角是目標相對相機朝向的**水平方位角**，往左為正，時間用影像的擷取時間。Pi 把目標的像素 (u, v) 的視線用相機的仰角、roll 轉回水平再算方位角；相機沒仰、沒 roll 時就是 `atan((cx − u) / fx)`。相機仰 25° 時兩者差很多（目標偏離畫面中間 17° 時，TEL 那排的 `atan((cx − u) / fx)` 少約 3°），而 AimHeadingTracker 是拿它跟「照位姿，目標在哪個水平方向」比，所以要用水平方位角（2026/10/30 改，原本寫 `atan((cx − u) / fx)`；roboRIO 的程式不用改）。相機在車上的水平偏角不算進去，由 roboRIO 加 `cameraMountYawRad`。roboRIO 拿來比的「目標應該在的方向」用洞真正的水平位置：板子往後仰 85°（越高的洞越後面），跟 Pi 的 `aim_select.py` 一樣（`FieldConstants.holeTarget`；傾斜角兩邊是同一個值：TEL-RIO 的 `boardTiltDeg`、TEL-PI 的 `board_tilt_deg`。2026/10/31 改，原本 roboRIO 只算到板子底邊）。目標編號跟 `/rio/aim/target` 一樣：**欄 × 4 ＋ 排**，欄是 0 左、1 中、2 右，排是 0 下、1 中、2 上、3 TEL（例如中欄上排 = 6，右欄 TEL = 11）。YOLO 只要量 `/rio/aim/target` 指定的那一格。
- **`/pi/vision/designated`**：DesignatedCellVoter 要 6 幀中至少 4 幀同一格才送；判斷不出來就送 −1，不要用猜的（判斷錯的話，射 TEL 的球全部白費）。開機和每場開始（`/rio/phase` 第一次變成 DRIVE）先送 −1、投票重來；每場結束（DISABLED、DONE）也送 −1（2026/10/31 加：roboRIO 重開、Pi 重新連上時，ntcore 會把 Pi 最後送的值再送一次，不送 −1 的話下一場開始前 roboRIO 讀到的是上一場的結果，會被當成猜測存進進度存檔）。roboRIO 到射擊點時讀一次就固定下來，而且只在視覺 Pi 在線時採用。Pi 斷線時這個 topic 會跟著被移除，roboRIO 讀到預設的 −1。

## roboRIO → Pi

| Topic | 誰收 | 型別 | 內容（陣列順序） | 頻率 |
|---|---|---|---|---|
| `/rio/odom` | 定位避障 Pi | double[7] | x, y, θ, vx, vy, ω, 時間 | 100 Hz（sendAll） |
| `/rio/imu` | 定位避障 Pi（目前沒有節點用） | double[3] | pitch, roll（rad）, 時間 | 50 Hz |
| `/rio/nav/goal` | 定位避障 Pi | double[4] 或 double[1] | 目標點編號, x, y, θ；只有一個元素（編號）時代表取消 | 有變化時（sendAll） |
| `/rio/initial_pose` | 定位避障 Pi | double[4] | x, y, θ, 時間 | disable 時（開機後還沒 enable 過、不是「接續」）每 1 s＋換左右側時；開賽時再一次（sendAll） |
| `/rio/aim/target` | 視覺 Pi | int | 目前瞄準的目標編號（−1 = 沒有） | 有變化時 |
| `/rio/pose` | 視覺 Pi | double[4] | x, y, θ（融合後）, 時間 | 50 Hz（sendAll） |
| `/rio/phase` | 兩片 | string[3] | 半場（FIRST／SECOND）, 階段, 目前目標名稱 | 有變化時 |

說明：

- **`/rio/odom`** 是純里程計加陀螺儀，開機後就**不會重設**（odom 座標系），而且不含 LiDAR 修正。定位避障 Pi 拿它發 `/odom` 和 odom → base_link 的 TF，AMCL 負責 map → odom。vx、vy、ω 是車身座標。計畫書提醒：Pi 上不要再用 EKF 融合同一顆陀螺儀。
- **`/rio/phase` 的階段**：`DISABLED`、`IDLE`、`DRIVE`（開往射擊點，Nav2 只在這時送指令）、`AIM`（轉車瞄準）、`SHOOT`（鎖死放球）、`DONE`（射完）。**YOLO 在 AIM 和 SHOOT 都要跑**：連射同一格時是 SHOOT，roboRIO 還是會用相機修正確認車頭沒跑掉。LED 從開賽（第一次出現 DRIVE）開始判斷。對手追蹤在半場是 SECOND 時才需要。
- **`/rio/nav/goal`**：目標點是射擊點後方 0.2 m，θ 是第一格的瞄準方向。每個新目標的編號都不一樣（遞增）。roboRIO 重開機後編號會從 1 重新開始，所以 Pi 收到「編號跟現在不一樣」就當成新目標。
- **`/rio/initial_pose`**：儀表板選的起始框的起點（`Match/Side`）。Pi 收到後用它重設 AMCL 的初始位姿（等同 `/initialpose`，共變異數給小一點）。什麼時候送（2026/11/12 起）：
  - **disable 時**：開機後第一圈、換了左右側就馬上送，之後每 1 s 一次，讓 AMCL 開賽前就在對的起始框（AMCL 開機時在 `amcl.yaml` 的起點，車子停著不會更新；只在開賽時送的話，AMCL 的 TF 晚 0.5 s，開賽第一段 Nav2 會用錯的起點規劃）。每 1 s 一次是因為 nav_bridge 只用 1 s 內的（重連時 NT 會重送最後一筆，舊的不能用），Pi 晚開、重開也會在 1 s 內收到新的。
  - **不送**：開機後 enable 過之後（比賽中被 disable 時車子不在起始框）、自動選單是「接續」時（車子還不在起始框）。
  - **自動期間一開始**：roboRIO 把位姿設成起點時再送一次（「接續」也送：那時車子已經放回起始框）。
  - Pi 那邊每收到一次都當成新的起點（重設 AMCL；nav_bridge 的 reset_gate 等 AMCL 套用、清 costmap 才送目標點，disable 時沒有目標點，不影響）。
- **`/rio/pose`**：融合後的位姿（含 LiDAR 修正），時間已經是 NT server 時間。視覺 Pi 沒有 AMCL，保留最近約 1 s，用影像的擷取時間內插，投影 LED 的 ROI；車子轉得快時那一幀不投票。

## pyntcore 範例

兩片共用的部分：

```python
import ntcore

inst = ntcore.NetworkTableInstance.getDefault()
inst.startClient4("tel-nav")              # 視覺 Pi 用 "tel-vision"
inst.setServer("10.69.98.2")

def server_time(age_sec):
    """資料的擷取時間（NT server 時間，秒）。age_sec = 現在的 ROS 時間 − 訊息的 header.stamp。
    還沒跟 roboRIO 同步時回傳 None。"""
    off = inst.getServerTimeOffset()      # µs；還沒同步時是 None
    return None if off is None else (ntcore._now() + off) / 1e6 - age_sec

def age_of(t_server):
    """roboRIO 送來的時間（NT server 時間）現在多舊，秒。ROS 時間戳 = 現在的 ROS 時間 − 這個值。"""
    off = inst.getServerTimeOffset()
    return None if off is None else (ntcore._now() + off) / 1e6 - t_server

queue = ntcore.PubSubOptions(sendAll=True)
fast = ntcore.PubSubOptions(periodic=0.02)
```

**定位避障 Pi**

```python
hb_pub    = inst.getIntegerTopic("/pi/heartbeat").publish()
lidar_pub = inst.getDoubleArrayTopic("/pi/lidar/pose").publish(queue)
cmd_pub   = inst.getDoubleArrayTopic("/pi/nav/cmd_vel").publish()
stat_pub  = inst.getDoubleArrayTopic("/pi/nav/status").publish()
opp_pub   = inst.getDoubleArrayTopic("/pi/opponents").publish()

odom_sub  = inst.getDoubleArrayTopic("/rio/odom").subscribe(
    [], ntcore.PubSubOptions(sendAll=True, pollStorage=20, periodic=0.01))
goal_sub  = inst.getDoubleArrayTopic("/rio/nav/goal").subscribe(
    [], ntcore.PubSubOptions(sendAll=True, periodic=0.02))
init_sub  = inst.getDoubleArrayTopic("/rio/initial_pose").subscribe([], fast)
phase_sub = inst.getStringArrayTopic("/rio/phase").subscribe(["FIRST", "DISABLED", ""], fast)

# AMCL 位姿（age = 現在的 ROS 時間 − 這一圈掃描的時間戳）
t = server_time(age)
if t is not None:
    lidar_pub.set([x, y, theta, sx, sy, stheta, t])
    inst.flush()

# 收 roboRIO 的里程計（ROS 時間戳 = 現在的 ROS 時間 − age_of(t)）
for v in odom_sub.readQueue():
    x, y, th, vx, vy, w, t = v.value

# 收目標點
g = goal_sub.get()
if len(g) == 4:
    goal_id, gx, gy, gth = g        # 新目標（編號變了才重新規劃）
elif len(g) == 1:
    goal_id = g[0]                  # 取消
```

**視覺 Pi**

```python
hb_pub    = inst.getIntegerTopic("/pi/vision/heartbeat").publish()
led_pub   = inst.getIntegerTopic("/pi/vision/designated").publish()
aim_pub   = inst.getDoubleArrayTopic("/pi/vision/aim").publish(queue)

phase_sub = inst.getStringArrayTopic("/rio/phase").subscribe(["FIRST", "DISABLED", ""], fast)
aimt_sub  = inst.getIntegerTopic("/rio/aim/target").subscribe(-1, fast)
pose_sub  = inst.getDoubleArrayTopic("/rio/pose").subscribe(
    [], ntcore.PubSubOptions(sendAll=True, pollStorage=50, periodic=0.02))

led_pub.set(-1)                       # 開機和每場開始先送 −1
inst.flush()

# 收融合位姿（時間已經是 NT server 時間，存起來給 LED 內插）
for v in pose_sub.readQueue():
    x, y, th, t = v.value

# 相機偏角（age = 現在的 ROS 時間 − 影像的時間戳）
t = server_time(age)
if t is not None:
    aim_pub.set([target_id, yaw, t])
    inst.flush()
```

## 在電腦上不用 Pi 也能測

roboRIO 程式的模擬模式有兩片假的 Pi（`PerceptionIOSim`），照這份格式產生兩個 heartbeat、AMCL 位姿（加雜訊）、LED、相機偏角、簡化的 Nav2 指令。SmartDashboard 的 `Sim/NavPiOnline`、`Sim/VisionPiOnline` 取消勾選，可以模擬那一片離線，看備援有沒有照上表切換。

Pi 端做好之後，把 Pi 接上跑實車模式，AdvantageScope 的 `Perception/*`（`NavPiOnline`、`VisionPiOnline`）、`LidarGate/*`、`Aim/*` 可以看 roboRIO 收到什麼、用了哪些。

還沒有 roboRIO 時，筆電上的模擬也能當 NT server 接真的視覺 Pi（`./gradlew simulateMatch -PrealPi`，經 SSH 反向通道；README「跟真的視覺 Pi 對接測試」）。2026/10/31 用它把這份介面實際跑過一次（時間戳、sendAll、每場開始和結束的 −1、離線的備援），結果在 SIMULATION_REPORT.md 最後一節。
