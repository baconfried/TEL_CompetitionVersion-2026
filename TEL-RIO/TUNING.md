# PID／前饋調參流程（USB 紀錄 → SysId → AdvantageScope 微調）

> 11/12 建立。流程：用 SysId 量出初步的前饋（kS、kV、kA、kG）和 PID，再用 AdvantageScope 看曲線、在 `/Tuning/` 底下即時微調，最後把數字抄回常數檔。

## 程式裡已經準備好的東西

| 項目 | 在哪裡 |
|---|---|
| 紀錄檔寫進 USB 隨身碟 | `Robot.java`：實車時 `WPILOGWriter` 寫到 roboRIO 的 `/U/logs/akit_*.wpilog` |
| 調參模式開關 | `Constants.tuningMode`（現在是 `true`，★ 比賽前改 `false`） |
| 可即時修改的增益 | NetworkTables 的 `/Tuning/...`（見下面的表），改了立刻套用到馬達，**不會**寫進控制器的快閃記憶體 |
| SysId 測試 | **testPID 搖桿**（USB 2 號，見步驟 2）：Flywheel、Pivot、Star、Blue。底盤（Drive）11/13 先從 testPID 拿掉，要測時用 auto 選單原本的 `Drive SysId (...)`，或把 `RobotContainer` 裡註解掉的 `DRIVE` 打開 |

### `/Tuning/` 底下的數值，以及調好要抄回哪裡

| `/Tuning/` 名稱 | 抄回的常數 | 單位 |
|---|---|---|
| `Flywheel/kP`、`kS`、`kV` | `ShooterConstants.flywheelKp`、`flywheelKs`、`flywheelKv` | V、飛輪 轉/秒（TalonFX Slot0） |
| `Pivot/kP`、`kD` | `ShooterConstants.pivotKp`、`pivotKd` | duty cycle／弧度（SPARK 板上） |
| `Pivot/kS`、`kG`、`kV`、`kA` | `ShooterConstants.pivotKs`、`pivotKg`、`pivotKv`、`pivotKa` | V、V／(rad/s)、V／(rad/s²) |
| `Star/VelocityKp`、`kS`、`kV` | `FeederConstants.starVelocityKp`、`starKs`、`starKv` | duty／輪子 RPM、V、V／輪子 RPM |
| `Blue/VelocityKp`、`kS`、`kV`、`PositionKp` | `FeederConstants.blueVelocityKp`、`blueKs`、`blueKv`、`bluePositionKp` | 同上；PositionKp 是 duty／圈 |
| `Drive/kP`、`kD`、`kS`、`kV` | `DriveConstants.driveKp`、`driveKd`、`driveKs`、`driveKv` | duty／(輪子 rad/s)、V、V／(輪子 rad/s)（四個模組一起） |
| `Turn/kP`、`kD` | `DriveConstants.turnKp`、`turnKd` | duty／弧度（四個模組一起） |

注意：`FeederConstants.blueKv`、`starKv` 現在是用公式算的（`12.0 / (neoFreeSpeedRpm / ...)`），抄回時直接改成數字就好。

## 步驟 0：準備 USB 隨身碟（只要做一次）

1. 隨身碟格式化成 **FAT32**。
2. 插在 roboRIO 的 USB-A 孔。
3. 開機後，Driver Station 的訊息**不能**出現 `[AdvantageKit] Failed to open output log file`（出現就是沒插好或格式不對）。
4. 程式每次啟動會開一個新檔 `/U/logs/akit_xxxxx.wpilog`。**同一個機構的 4 個 SysId 測試要在同一次開機內跑完**（中間不要重開機、不要重新 deploy），才會在同一個檔案裡。

## 步驟 1：deploy、確認調參模式

1. `Constants.tuningMode` 是 `true`，deploy。
2. 用 Elastic 或 Shuffleboard 打開 NetworkTables，`/Tuning/` 底下要看得到上面那張表的數值。

## 步驟 2：跑 SysId（每個機構 4 個測試）

### testPID 搖桿

第三支 Xbox 搖桿接上 Driver Station，在 USB 分頁確認排在 **2 號**（比賽前拔掉）。Driver Station 用 **TeleOperated**，enable：

| 按鍵 | 功能 |
|---|---|
| LB／RB | 選機構：Flywheel → Pivot → Star → Blue（開機預設 Flywheel；AdvantageScope 看 `RealOutputs/TestPID/Mechanism`；disable 時也能先選） |
| **A（按住）** | Quasistatic Forward |
| **B（按住）** | Quasistatic Reverse |
| **X（按住）** | Dynamic Forward |
| **Y（按住）** | Dynamic Reverse |

1. LB／RB 選好機構。
2. **按住 A**，馬達會慢慢加速；測試到時間或碰到限位會自己停，看到停了再放開。**放開就停**，可以當緊急停止。
3. 依序按住 B、X、Y（Dynamic 只要 1～2 秒、看到明顯加速就可以放開）。
4. 換下一個機構，重複。

隨時可以中止（放開按鍵或 disable）；中止的那一段在 SysId 裡會被丟掉，再跑一次就好。

各機構要注意的地方：

| 機構 | 跑之前 | 測試內容 |
|---|---|---|
| **Flywheel** | **儲球道的球全部拿掉** | 準靜態每秒加 1 V（最多 10 s）；動態 6 V |
| **Star**（星形輪） | 球全部拿掉 | 準靜態每秒 1 V（最多 10 s）；動態 6 V |
| **Blue**（藍輪） | 球全部拿掉（藍輪會一直轉） | 準靜態每秒 0.5 V（最多 8 s）；動態 3 V |
| **Pivot**（仰角） | 先 enable 一次讓它歸零（`Shooter/PivotState` = POSITION）。**Forward 從低角度開始**、**Reverse 從高角度開始**（用 test1 的 RB／LB 先調好位置） | 準靜態每秒 0.5 V；動態 2 V；離 16°／56° 限位 3° 就自己停，所以一次只有幾秒。沒歸零時測試會直接跳過 |
| **Drive**（目前不在 testPID） | 車子放地上，**前後各留 3 m 以上**空地，輪子會先轉到朝前；用 auto 選單的 `Drive SysId (...)`，Driver Station 切 Autonomous | 車子會直線前進／後退；隨時準備 disable |

轉向（Turn）不用 SysId，直接在步驟 4 用 AdvantageScope 調。

## 步驟 3：把紀錄檔拿到電腦上

二選一：
- 拔隨身碟插電腦，檔案在 `logs/` 資料夾。
- AdvantageScope：**File → Download Logs...**，連 roboRIO（USB 是 `172.22.11.2`），選要的 `.wpilog` 下載。

## 步驟 4：用 SysId 工具分析

1. 打開 `C:\Users\Public\wpilib\2026\tools\sysid.exe`。
2. 左上 **Log Loader** → Open，選剛才的 `.wpilog`。
3. 在 **Data Selector** 選下面的欄位（AdvantageKit 的輸出在 `/RealOutputs/` 底下，感測值不在）：

| 機構 | Test State | Velocity | Position | Voltage | Units | Analysis Type |
|---|---|---|---|---|---|---|
| Flywheel | `/RealOutputs/Shooter/Flywheel/SysIdState` | `/RealOutputs/Shooter/Flywheel/SysIdVelocityRps` | `/Shooter/Flywheel/PositionRot` | `/RealOutputs/Shooter/Flywheel/SysIdVoltage` | Rotations | Simple |
| Pivot | `/RealOutputs/Shooter/Pivot/SysIdState` | `/Shooter/Pivot/VelocityRadPerSec` | `/Shooter/Pivot/PositionRad` | `/RealOutputs/Shooter/Pivot/SysIdVoltage` | Radians | **Arm** |
| Star | `/RealOutputs/Feeder/Star/SysIdState` | `/RealOutputs/Feeder/Star/SysIdVelocityRps` | `/Feeder/StarPositionRot` | `/RealOutputs/Feeder/Star/SysIdVoltage` | Rotations | Simple |
| Blue | `/RealOutputs/Feeder/Blue/SysIdState` | `/RealOutputs/Feeder/Blue/SysIdVelocityRps` | `/Feeder/BluePositionRot` | `/RealOutputs/Feeder/Blue/SysIdVoltage` | Rotations | Simple |
| Drive | `/RealOutputs/Drive/SysIdState` | `/Drive/Module0/DriveVelocityRadPerSec` | `/Drive/Module0/DrivePositionRad` | `/Drive/Module0/DriveAppliedVolts` | Radians | Simple |

   Drive 四個模組可以各分析一次（Module0～3），值差不多就取平均。

   **Voltage 要用 `SysIdVoltage`，不要用 `AppliedVolts`**：AdvantageKit 只在數值改變時才寫紀錄，動態測試時電壓固定，`AppliedVolts` 整段只剩幾筆（Data Selector 會看到 `samples: 5 Volt`），kA、kP 就算不準。`SysIdVoltage` 每個迴圈都有一筆（加了 ±1 µV 的微小抖動，不影響結果）。

4. 按 **Load**，右邊會出現 kS、kV、kA（Arm 還有 kG）。看一下圖：Quasistatic 的點要大致在一條直線上；`r²` 越接近 1 越好。
5. Feedback Analysis：
   - **Gain Preset** 選 **Default**（輸出 V），**Loop Type**：Flywheel／Star／Blue／Drive 選 **Velocity**，Pivot 選 **Position**。
   - 讀出 kP（和 kD）。

### 換算成程式的單位

| 機構 | kS | kV | kA／kG | kP（SysId 給的是 V／單位） |
|---|---|---|---|---|
| Flywheel | 直接填 | 直接填（V／(轉/秒)） | — | 直接填（TalonFX 也是 V／(轉/秒)） |
| Pivot | 直接填 | 直接填 | kA、kG 直接填 | **÷ 12**（SPARK 輸出是 duty cycle，電壓補償 12 V）；kD 一樣 ÷ 12 |
| Star、Blue | 直接填 | **÷ 60**（程式用 V／RPM） | — | **÷ 12 ÷ 60**（duty／RPM） |
| Drive | 直接填 | 直接填（V／(rad/s)） | — | **÷ 12** |

SysId 的 kP 只是起點，通常要在下一步再調。

## 步驟 5：在 AdvantageScope 微調

1. AdvantageScope 連 roboRIO（`172.22.11.2`），開一個 **Line Graph**，把「目標」和「實際」拉到同一張圖：

| 機構 | 目標 | 實際 |
|---|---|---|
| Flywheel | `RealOutputs/Shooter/FlywheelGoalRpm` | `Shooter/Flywheel/VelocityRpm` |
| Pivot | `RealOutputs/Shooter/PivotSetpointDeg`（運動曲線）、`PivotGoalDeg` | `RealOutputs/Shooter/PivotAngleDeg` |
| Star | `RealOutputs/Feeder/StarGoalRpm` | `Feeder/StarVelocityRpm` |
| Blue | `RealOutputs/Feeder/BlueTestRpm`（test1 的 B） | `Feeder/BlueVelocityRpm` |
| Drive | `RealOutputs/SwerveStates/Setpoints` | `RealOutputs/SwerveStates/Measured`（用 Swerve 分頁看更清楚） |
| Turn | 同上（角度） | `Drive/ModuleN/TurnPosition` |

2. 改數值：AdvantageScope 左側欄打開 **Tuning 模式**（滑桿圖示），`/Tuning/` 底下的數字就可以直接改；或用 Elastic 改 `/Tuning/...`。**改了立刻生效**，不用重新 deploy。
3. 調的順序（每次只改一個）：
   1. **先調前饋**：kP 先設 0，讓 kS、kV（仰角還有 kG）把實際值帶到接近目標。仰角：放開後要停得住（kG 對了）。
   2. **再加 kP**：慢慢加大，直到跟得上、但開始出現來回抖動前就停，再退一點。
   3. 還是會過衝或抖，才加一點 kD（飛輪、星形輪、藍輪通常不用）。
4. 用 test1 搖桿測：A（飛輪、星形輪轉起來，LT 換飛輪轉速段）、B（藍輪送球）、RB／LB（仰角）；開車就用搖桿。

## 步驟 6：抄回常數檔、關掉調參模式

1. 把 `/Tuning/` 裡最後的數值抄回上面表格對應的常數（`ShooterConstants`、`FeederConstants`、`DriveConstants`）。**不抄回的話，重開機就回到舊值。**
2. 比賽前把 `Constants.tuningMode` 改成 `false`，再 deploy。
3. 改完跑一次 `./gradlew simulateMatch`，跟上一次的結果比，確認沒有變差（模擬用的是模擬專用的增益 `xxxSim...`，大部分不受影響）。
