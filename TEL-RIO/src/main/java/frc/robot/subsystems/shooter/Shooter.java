package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.shooter.ShooterConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/**
 * 發射機構：飛輪轉速＋仰角（計畫書的 Shooter 子系統，FlywheelIO＋PivotIO）。
 *
 * <p>指令只要設定「目標」（{@link #setFlywheelRpm}、{@link #setPivotGoal}），實際控制、安全邏輯都在 {@link #periodic()}
 * 裡每個迴圈執行：
 *
 * <ul>
 *   <li>飛輪：速度閉迴路、到速判定（±3% 維持 0.1 s）、掉速判定射出（射出數 +1）。
 *   <li>仰角歸零：第一次 enable 時把編碼器設成收起止點角度；之後看到 SPARK 重開（hasReset）或讀數比止點還低，就暫停射擊，
 *       用低電壓往止點靠，電流上升、速度歸零後重設位置，再 clearFaults()。
 *   <li>仰角控制：歸零之後才打開軟體限位；還沒歸零前輸出限制在低電壓。每次都由下往上接近目標（消背隙）， 重力前饋用 ArmFeedforward
 *       算好當 arbFF 帶給 SPARK MAX。
 * </ul>
 */
public class Shooter extends SubsystemBase {
  /** 仰角狀態。 */
  public enum PivotState {
    /** 還沒歸零（或零點遺失）：不接受位置指令，輸出 0（brake 撐住）。 */
    NOT_HOMED,
    /** 正在往止點靠、等堵轉。 */
    HOMING,
    /** 已歸零，正常位置控制。 */
    POSITION
  }

  private final FlywheelIO flywheelIO;
  private final FlywheelIOInputsAutoLogged flywheelInputs = new FlywheelIOInputsAutoLogged();
  private final PivotIO pivotIO;
  private final PivotIOInputsAutoLogged pivotInputs = new PivotIOInputsAutoLogged();

  // ---------------- 飛輪 ----------------
  private double flywheelGoalRpm = 0.0;
  private final Debouncer flywheelReadyDebouncer =
      new Debouncer(readyDebounceSec, Debouncer.DebounceType.kRising);
  private boolean flywheelReady = false;
  private boolean shotDetectionArmed = false;
  private int shotCount = 0;

  // ---------------- 仰角 ----------------
  private PivotState pivotState = PivotState.NOT_HOMED;
  private boolean everEnabled = false;
  private boolean needsHoming = false;
  private boolean firstCycle = true;
  private boolean lastHasReset = false;
  private double homingStartTime = 0.0;
  private double homedTimestamp = 0.0;
  private double stallStartTime = -1.0;
  private boolean homingFailed = false;
  private int rehomeCount = 0;
  /** 最近一次可信的仰角讀數（SPARK 中途重開時沿用，見 pivotStallHomingEnabled）。 */
  private double lastGoodPositionRad = pivotStowAngleRad;
  private double lastGoodTimestamp = -1.0;

  private double pivotGoalRad = pivotMinAngleRad;
  private boolean undershootPhase = false;
  private double undershootGoalRad = pivotMinAngleRad;
  /** 上次目標往下調的時間：連續往下調（test1 LB 按住）時，先降段不要提早結束，不然會降、升、降、升。 */
  private double lastGoalDecreaseTime = Double.NEGATIVE_INFINITY;

  /** 目標停止往下調後，等這麼久才允許先降段結束往上走。 */
  private static final double pivotGoalDecreaseHoldSec = 0.1;
  private final TrapezoidProfile pivotProfile =
      new TrapezoidProfile(
          new TrapezoidProfile.Constraints(pivotMaxVelocityRadPerSec, pivotMaxAccelRadPerSec2));
  private TrapezoidProfile.State pivotSetpoint = new TrapezoidProfile.State(pivotStowAngleRad, 0.0);
  private ArmFeedforward pivotFeedforward = new ArmFeedforward(pivotKs, pivotKg, pivotKv, pivotKa);

  // ---------------- 調參（Constants.tuningMode 時可在 /Tuning/ 底下即時改，調好抄回 ShooterConstants） ----------------
  private final LoggedTunableNumber flywheelKpTunable =
      new LoggedTunableNumber("Flywheel/kP", flywheelKp);
  private final LoggedTunableNumber flywheelKsTunable =
      new LoggedTunableNumber("Flywheel/kS", flywheelKs);
  private final LoggedTunableNumber flywheelKvTunable =
      new LoggedTunableNumber("Flywheel/kV", flywheelKv);
  private final LoggedTunableNumber pivotKpTunable = new LoggedTunableNumber("Pivot/kP", pivotKp);
  private final LoggedTunableNumber pivotKdTunable = new LoggedTunableNumber("Pivot/kD", pivotKd);
  private final LoggedTunableNumber pivotKsTunable = new LoggedTunableNumber("Pivot/kS", pivotKs);
  private final LoggedTunableNumber pivotKgTunable = new LoggedTunableNumber("Pivot/kG", pivotKg);
  private final LoggedTunableNumber pivotKvTunable = new LoggedTunableNumber("Pivot/kV", pivotKv);
  private final LoggedTunableNumber pivotKaTunable = new LoggedTunableNumber("Pivot/kA", pivotKa);

  // ---------------- SysId（auto 選單裡選，資料寫進 USB 隨身碟的紀錄檔） ----------------
  private final SysIdRoutine flywheelSysId;
  private final SysIdRoutine pivotSysId;
  private boolean flywheelCharacterizing = false;
  private boolean pivotCharacterizing = false;
  private boolean pivotSysIdLimitHit = false;
  private boolean sysIdJitter = false;

  /** 仰角 SysId：離軟體限位還有這麼多就停（範圍只有 16°–56°，量測一次只有幾秒）。 */
  private static final double pivotSysIdMarginRad = Units.degreesToRadians(3.0);
  private final Debouncer pivotSettledDebouncer =
      new Debouncer(pivotSettleDebounceSec, Debouncer.DebounceType.kRising);
  private boolean pivotSettled = false;

  /**
   * 到位判斷用的「平均速度」：最近 pivotSettleWindowSamples 個迴圈的位置差 ÷ 時間。
   * 11/20 實測：目標 46° 剛好落在兩格編碼器（45.82°／46.01°）中間，SPARK 的 PID 在兩格之間來回跳，
   * SPARK 回報的瞬間速度一直是 ±0.17 rad/s（約 10°/s），超過 3°/s 的門檻 → 永遠判定沒停穩，按 A 卡在 PREPARE、
   * 不會 X 鎖、藍輪也不會轉。用一段時間的位置差就不會被一格的跳動騙到（跳一格 ÷ 0.12 s ≈ 1.6°/s）。
   */
  private final double[] pivotPositionHistory = new double[pivotSettleWindowSamples];

  private int pivotPositionHistoryCount = 0;
  private int pivotPositionHistoryIndex = 0;

  // ---------------- 警示 ----------------
  private final Alert flywheelDisconnectedAlert =
      new Alert("飛輪 Kraken（TalonFX）斷線。", AlertType.kError);
  private final Alert pivotDisconnectedAlert =
      new Alert("仰角 SPARK MAX 斷線。", AlertType.kError);
  private final Alert notHomedAlert =
      new Alert(
          "仰角尚未歸零：射擊暫停（disable 後把仰角放回 30° 記號，再按右搖桿 R3）。", AlertType.kWarning);
  private final Alert homingFailedAlert =
      new Alert("仰角歸零失敗：時間內沒有碰到收起止點，請檢查機構後按 R3 重試。", AlertType.kError);
  private final Alert rehomedAlert =
      new Alert("仰角零點曾遺失或手動重設過（SPARK 重開、讀數異常或按 R3），已重新設定。", AlertType.kInfo);
  private final Alert flywheelUnreachableAlert = new Alert("", AlertType.kError);

  public Shooter(FlywheelIO flywheelIO, PivotIO pivotIO) {
    this.flywheelIO = flywheelIO;
    this.pivotIO = pivotIO;

    // 飛輪：準靜態每秒加 1 V（10 s 到 10 V），動態直接給 6 V
    flywheelSysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(1.0).per(Second),
                Volts.of(6.0),
                Seconds.of(10.0),
                (state) -> Logger.recordOutput("Shooter/Flywheel/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> flywheelIO.setVoltage(voltage.in(Volts)), null, this));

    // 仰角：範圍小，準靜態每秒只加 0.5 V、動態 2 V，碰到限位前就停（見 runPivotSysIdVoltage）
    pivotSysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(0.5).per(Second),
                Volts.of(2.0),
                Seconds.of(6.0),
                (state) -> Logger.recordOutput("Shooter/Pivot/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> runPivotSysIdVoltage(voltage.in(Volts)), null, this));
  }

  @Override
  public void periodic() {
    flywheelIO.updateInputs(flywheelInputs);
    Logger.processInputs("Shooter/Flywheel", flywheelInputs);
    pivotIO.updateInputs(pivotInputs);
    Logger.processInputs("Shooter/Pivot", pivotInputs);

    double now = Timer.getTimestamp();
    boolean enabled = DriverStation.isEnabled();

    updateTunableGains();
    // SysId 用的單位：飛輪 圈、圈/秒（SysId 的 position／velocity 要同一種單位）
    Logger.recordOutput("Shooter/Flywheel/SysIdVelocityRps", flywheelInputs.velocityRpm / 60.0);
    // SysId 的電壓：AdvantageKit 只在數值改變時才寫進紀錄檔，動態測試時電壓固定（例如 6 V），整段只剩幾筆，SysId 會丟掉大部分資料
    // （11/13 實測：動態測試 158 筆位置只配到 5 筆電壓）。加上每個迴圈交替的 ±1 µV，讓每個迴圈都有一筆；對分析沒有影響。
    sysIdJitter = !sysIdJitter;
    double jitter = sysIdJitter ? 1e-6 : -1e-6;
    Logger.recordOutput("Shooter/Flywheel/SysIdVoltage", flywheelInputs.appliedVolts + jitter);
    Logger.recordOutput("Shooter/Pivot/SysIdVoltage", pivotInputs.appliedVolts + jitter);

    // ---------- 零點遺失偵測 ----------
    if (firstCycle) {
      // 開機時 SPARK 本來就帶著 hasReset，不算「中途重開」
      lastHasReset = pivotInputs.hasReset;
      firstCycle = false;
    }
    boolean resetRisingEdge = pivotInputs.hasReset && !lastHasReset;
    lastHasReset = pivotInputs.hasReset;
    // 剛歸零的前 0.5 s 不檢查讀數（設定編碼器的指令送出後，狀態封包可能還是舊值）
    boolean impossibleReading =
        pivotState == PivotState.POSITION
            && now - homedTimestamp > 0.5
            && pivotInputs.positionRad < pivotLowestPhysicalAngleRad - pivotZeroLostMarginRad;
    if (everEnabled && pivotState != PivotState.HOMING && (resetRisingEdge || impossibleReading)) {
      onZeroLost(resetRisingEdge ? "SPARK hasReset" : "讀數低於導桿位置", now);
    }

    // ---------- 第一次 enable ----------
    if (enabled && !everEnabled) {
      everEnabled = true;
      if (pivotState == PivotState.NOT_HOMED && !needsHoming) {
        if (pivotAssumeStowedOnFirstEnable) {
          completeHoming("第一次 enable：假設仰角靠在收起止點", now);
        } else {
          needsHoming = true;
        }
      }
    }

    // ---------- 零點遺失後，enable 時自動重新歸零 ----------
    // （只有開啟「往下壓到底歸零」時才自動跑；11/20 起關掉，見 pivotStallHomingEnabled）
    if (pivotStallHomingEnabled && enabled && needsHoming && pivotState != PivotState.HOMING) {
      startHoming(now);
    }

    if (!enabled) {
      runDisabled();
    } else {
      if (flywheelCharacterizing) {
        flywheelReady = flywheelReadyDebouncer.calculate(false); // SysId 在直接給電壓，不算到速
      } else {
        runFlywheel(now);
      }
      if (pivotCharacterizing) {
        // SysId 在直接給電壓（runPivotSysIdVoltage）；讓運動曲線跟著目前位置，結束後不會跳
        pivotSetpoint = new TrapezoidProfile.State(pivotInputs.positionRad, 0.0);
        pivotGoalRad = MathUtil.clamp(pivotInputs.positionRad, pivotMinAngleRad, pivotMaxAngleRad);
        undershootPhase = false;
      } else {
        switch (pivotState) {
          case NOT_HOMED -> pivotIO.stop();
          case HOMING -> runHoming(now);
          case POSITION -> runPivotPositionControl();
        }
      }
    }

    // 記下可信的讀數（剛歸零 0.5 s 內的狀態封包可能還是舊值，不記）
    if (pivotState == PivotState.POSITION
        && pivotInputs.connected
        && now - homedTimestamp > 0.5
        && pivotInputs.positionRad >= pivotLowestPhysicalAngleRad - pivotZeroLostMarginRad) {
      lastGoodPositionRad = pivotInputs.positionRad;
      lastGoodTimestamp = now;
    }

    // ---------- 警示與記錄 ----------
    flywheelDisconnectedAlert.set(!flywheelInputs.connected);
    pivotDisconnectedAlert.set(!pivotInputs.connected);
    notHomedAlert.set(enabled && pivotState != PivotState.POSITION && !homingFailed);
    homingFailedAlert.set(homingFailed);
    rehomedAlert.set(rehomeCount > 0);
    boolean flywheelUnreachable = flywheelGoalRpm > flywheelMaxUsableRpm;
    if (flywheelUnreachable) {
      flywheelUnreachableAlert.setText(
          String.format(
              "飛輪目標 %.0f RPM 超過可用上限 %.0f RPM：到不了速，不會放球。", flywheelGoalRpm, flywheelMaxUsableRpm));
    }
    flywheelUnreachableAlert.set(flywheelUnreachable);

    Logger.recordOutput("Shooter/PivotState", pivotState);
    Logger.recordOutput("Shooter/PivotAngleDeg", Units.radiansToDegrees(pivotInputs.positionRad));
    Logger.recordOutput("Shooter/PivotGoalDeg", Units.radiansToDegrees(pivotGoalRad));
    Logger.recordOutput(
        "Shooter/PivotSetpointDeg", Units.radiansToDegrees(pivotSetpoint.position));
    Logger.recordOutput("Shooter/PivotUndershootPhase", undershootPhase);
    Logger.recordOutput("Shooter/PivotRehomeCount", rehomeCount);
    Logger.recordOutput("Shooter/FlywheelGoalRpm", flywheelGoalRpm);
  }

  // ======================= 調參、SysId =======================

  /** 調參模式下，/Tuning/ 底下的數值改了就套用。 */
  private void updateTunableGains() {
    LoggedTunableNumber.ifChanged(
        hashCode(),
        (values) -> flywheelIO.setGains(values[0], values[1], values[2]),
        flywheelKpTunable,
        flywheelKsTunable,
        flywheelKvTunable);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        (values) -> pivotIO.setGains(values[0], values[1]),
        pivotKpTunable,
        pivotKdTunable);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        (values) -> pivotFeedforward = new ArmFeedforward(values[0], values[1], values[2], values[3]),
        pivotKsTunable,
        pivotKgTunable,
        pivotKvTunable,
        pivotKaTunable);
  }

  /** 飛輪 SysId 準靜態測試（auto 選單）。先把儲球道的球拿掉，飛輪會一路加速到約 10 V。 */
  public Command flywheelSysIdQuasistatic(SysIdRoutine.Direction direction) {
    return wrapFlywheelSysId(flywheelSysId.quasistatic(direction));
  }

  /** 飛輪 SysId 動態測試（auto 選單）。 */
  public Command flywheelSysIdDynamic(SysIdRoutine.Direction direction) {
    return wrapFlywheelSysId(flywheelSysId.dynamic(direction));
  }

  private Command wrapFlywheelSysId(Command test) {
    return test.beforeStarting(() -> flywheelCharacterizing = true)
        .finallyDo(
            () -> {
              flywheelCharacterizing = false;
              flywheelIO.stop();
            });
  }

  /**
   * 仰角 SysId 準靜態測試（auto 選單）。要先歸零（enable 過一次）；Forward 往上，從低角度開始；Reverse 往下，從高角度開始。
   * 碰到限位前 3° 會自己停。
   */
  public Command pivotSysIdQuasistatic(SysIdRoutine.Direction direction) {
    return wrapPivotSysId(pivotSysId.quasistatic(direction));
  }

  /** 仰角 SysId 動態測試（auto 選單）。 */
  public Command pivotSysIdDynamic(SysIdRoutine.Direction direction) {
    return wrapPivotSysId(pivotSysId.dynamic(direction));
  }

  private Command wrapPivotSysId(Command test) {
    return test.until(() -> pivotSysIdLimitHit)
        .beforeStarting(
            () -> {
              pivotSysIdLimitHit = false;
              pivotCharacterizing = true;
            })
        .finallyDo(
            () -> {
              pivotCharacterizing = false;
              pivotIO.stop();
            })
        .onlyIf(this::isPivotHomed);
  }

  /** 仰角 SysId 給電壓：快到軟體限位（或往止點那頭）就改給 0 V 並結束量測。 */
  private void runPivotSysIdVoltage(double volts) {
    double position = pivotInputs.positionRad;
    boolean nearTop = volts > 0.0 && position > pivotMaxAngleRad - pivotSysIdMarginRad;
    boolean nearBottom = volts < 0.0 && position < pivotMinAngleRad + pivotSysIdMarginRad;
    if (nearTop || nearBottom || pivotState != PivotState.POSITION) {
      pivotSysIdLimitHit = true;
      pivotIO.stop();
      return;
    }
    pivotIO.setVoltage(volts);
  }

  // ======================= 飛輪 =======================

  private void runFlywheel(double now) {
    if (flywheelGoalRpm > 0.0) {
      flywheelIO.setVelocity(flywheelGoalRpm);
    } else {
      flywheelIO.stop();
    }

    double velocity = flywheelInputs.velocityRpm;
    boolean withinTolerance =
        flywheelGoalRpm > 0.0
            && Math.abs(velocity - flywheelGoalRpm) <= flywheelReadyTolerance * flywheelGoalRpm;
    flywheelReady = flywheelReadyDebouncer.calculate(withinTolerance);

    // 射出判定：到速之後轉速掉到目標的 95% 以下 → 射出 +1，等轉速回到 ±3% 再重新準備下一次判定
    if (flywheelGoalRpm > 0.0) {
      if (shotDetectionArmed && velocity < flywheelGoalRpm * (1.0 - shotDropFraction)) {
        shotCount++;
        shotDetectionArmed = false;
        Logger.recordOutput("Shooter/LastShotTimestamp", now);
      } else if (!shotDetectionArmed && withinTolerance) {
        shotDetectionArmed = true;
      }
    } else {
      shotDetectionArmed = false;
    }
  }

  /** 設定飛輪目標轉速 (RPM)；0 或負值代表停止。 */
  public void setFlywheelRpm(double rpm) {
    // 上限保護：NT 打錯字（11/21 log 出現過 39781）也不會叫飛輪全速衝
    double newGoal = MathUtil.clamp(rpm, 0.0, ShooterConstants.flywheelMaxUsableRpm);
    // 目標變動超過 2% 才當成新目標，重新等到速後才開始判定射出
    if (Math.abs(newGoal - flywheelGoalRpm) > 0.02 * Math.max(newGoal, flywheelGoalRpm)) {
      shotDetectionArmed = false;
    }
    flywheelGoalRpm = newGoal;
  }

  public void stopFlywheel() {
    setFlywheelRpm(0.0);
  }

  /** 飛輪轉速在目標 ±3% 內並維持 0.1 s。 */
  @AutoLogOutput(key = "Shooter/FlywheelReady")
  public boolean isFlywheelReady() {
    return flywheelReady;
  }

  /** 飛輪轉速現在在目標 ±fraction 內（不去抖，TEL 洞放球前再確認一次用）。目標為 0 時回傳 false。 */
  public boolean isFlywheelWithin(double fraction) {
    return flywheelGoalRpm > 0.0
        && Math.abs(flywheelInputs.velocityRpm - flywheelGoalRpm) <= fraction * flywheelGoalRpm;
  }

  /** 飛輪實際轉速 ≥ 目標的某個比例（互鎖用：90%）。目標為 0 時回傳 false。 */
  public boolean isFlywheelAboveFraction(double fraction) {
    return flywheelGoalRpm > 0.0 && flywheelInputs.velocityRpm >= fraction * flywheelGoalRpm;
  }

  /** 互鎖條件：飛輪 ≥ 目標的 90%。 */
  public boolean isFlywheelInterlockOk() {
    return isFlywheelAboveFraction(interlockFraction);
  }

  public double getFlywheelRpm() {
    return flywheelInputs.velocityRpm;
  }

  public double getFlywheelGoalRpm() {
    return flywheelGoalRpm;
  }

  /** 飛輪掉速判定的累計射出數。 */
  @AutoLogOutput(key = "Shooter/ShotCount")
  public int getShotCount() {
    return shotCount;
  }

  // ======================= 仰角 =======================

  private void runDisabled() {
    flywheelIO.stop();
    pivotIO.stop();
    flywheelReady = flywheelReadyDebouncer.calculate(false);
    shotDetectionArmed = false;
    if (pivotState == PivotState.HOMING) {
      // disable 時中斷歸零，下次 enable 重來
      pivotState = PivotState.NOT_HOMED;
      needsHoming = true;
    }
    // 讓運動曲線從目前位置開始，enable 時不會跳
    pivotSetpoint = new TrapezoidProfile.State(pivotInputs.positionRad, 0.0);
    undershootPhase = false;
    pivotSettled = pivotSettledDebouncer.calculate(false);
  }

  private void startHoming(double now) {
    pivotState = PivotState.HOMING;
    homingStartTime = now;
    stallStartTime = -1.0;
    homingFailed = false;
    needsHoming = false;
    pivotSettled = pivotSettledDebouncer.calculate(false);
    Logger.recordOutput("Shooter/HomingEvent", "開始歸零");
  }

  private void runHoming(double now) {
    pivotIO.setVoltage(
        MathUtil.clamp(pivotHomingVolts, -pivotNotHomedMaxVolts, pivotNotHomedMaxVolts));

    double elapsed = now - homingStartTime;
    boolean stalled =
        elapsed > pivotHomingIgnoreSec
            && Math.abs(pivotInputs.currentAmps) > pivotHomingStallCurrentAmps
            && Math.abs(pivotInputs.velocityRadPerSec) < pivotHomingStallVelocityRadPerSec;
    if (stalled) {
      if (stallStartTime < 0.0) {
        stallStartTime = now;
      }
      if (now - stallStartTime >= pivotHomingStallTimeSec) {
        completeHoming("堵轉偵測：已靠在收起止點", now);
        return;
      }
    } else {
      stallStartTime = -1.0;
    }

    if (elapsed > pivotHomingTimeoutSec) {
      homingFailed = true;
      pivotState = PivotState.NOT_HOMED;
      pivotIO.stop();
      Logger.recordOutput("Shooter/HomingEvent", "歸零失敗（逾時）");
    }
  }

  private void completeHoming(String reason, double now) {
    completeHoming(reason, now, pivotStowAngleRad);
  }

  /** 把編碼器設成 angleRad，開始位置控制。 */
  private void completeHoming(String reason, double now, double angleRad) {
    pivotPositionHistoryCount = 0; // 編碼器重設，位置會跳，舊的歷史不能用
    pivotIO.resetEncoder(angleRad);
    pivotIO.clearStickyFaults();
    homedTimestamp = now;
    pivotState = PivotState.POSITION;
    homingFailed = false;
    needsHoming = false;
    lastHasReset = pivotInputs.hasReset; // 等 clearFaults 生效前不要誤判成新的重開
    pivotSetpoint = new TrapezoidProfile.State(angleRad, 0.0);
    undershootPhase = false;
    Logger.recordOutput("Shooter/HomingEvent", reason);
  }

  private void onZeroLost(String reason, double now) {
    if (!pivotStallHomingEnabled && lastGoodTimestamp >= 0.0 && now - lastGoodTimestamp < 0.2) {
      // 沒有實體擋塊可以壓：SPARK 中途重開時手臂幾乎沒動（11/13 量到重力很小、機構撐得住），
      // 直接沿用重開前最後的讀數
      rehomeCount++;
      completeHoming(
          String.format("零點遺失（%s）：沿用重開前的角度 %.1f°", reason, Units.radiansToDegrees(lastGoodPositionRad)),
          now,
          lastGoodPositionRad);
      return;
    }
    pivotState = PivotState.NOT_HOMED;
    needsHoming = true;
    rehomeCount++;
    pivotIO.stop();
    pivotSettled = pivotSettledDebouncer.calculate(false);
    Logger.recordOutput("Shooter/HomingEvent", "零點遺失：" + reason);
  }

  private void runPivotPositionControl() {
    double measured = pivotInputs.positionRad;

    // 消背隙第一段：已經降到目標下方，就改成往上走到真正的目標
    if (undershootPhase
        && Timer.getTimestamp() - lastGoalDecreaseTime > pivotGoalDecreaseHoldSec
        && pivotSetpoint.position <= undershootGoalRad + 1e-3
        && measured < pivotGoalRad - pivotBacklashApproachRad / 2.0) {
      undershootPhase = false;
    }

    double target = undershootPhase ? undershootGoalRad : pivotGoalRad;
    pivotSetpoint =
        pivotProfile.calculate(0.02, pivotSetpoint, new TrapezoidProfile.State(target, 0.0));
    double ffVolts =
        pivotFeedforward.calculate(
            pivotSetpoint.position + pivotCogOffsetRad, pivotSetpoint.velocity);
    pivotIO.setPosition(pivotSetpoint.position, ffVolts);

    // 平均速度（見 pivotPositionHistory）：歷史還沒滿就當作還在動
    double averageVelocity = Double.POSITIVE_INFINITY;
    if (pivotPositionHistoryCount >= pivotSettleWindowSamples) {
      double oldest = pivotPositionHistory[pivotPositionHistoryIndex];
      averageVelocity = Math.abs(measured - oldest) / (0.02 * pivotSettleWindowSamples);
    }
    pivotPositionHistory[pivotPositionHistoryIndex] = measured;
    pivotPositionHistoryIndex = (pivotPositionHistoryIndex + 1) % pivotSettleWindowSamples;
    pivotPositionHistoryCount = Math.min(pivotPositionHistoryCount + 1, pivotSettleWindowSamples);
    Logger.recordOutput("Shooter/PivotAverageVelocityDegPerSec", Units.radiansToDegrees(Math.min(averageVelocity, 100.0)));

    boolean atGoal =
        !undershootPhase
            && Math.abs(measured - pivotGoalRad) < pivotToleranceRad
            && averageVelocity < pivotSettledVelocityRadPerSec;
    pivotSettled = pivotSettledDebouncer.calculate(atGoal);
  }

  /**
   * 設定仰角目標（弧度）。會被限制在軟體限位內；比現在低的目標會先降到目標下方再往上走（每次都由下往上接近，消背隙）。
   */
  public void setPivotGoal(double angleRad) {
    double goal = MathUtil.clamp(angleRad, pivotMinAngleRad, pivotMaxAngleRad);
    if (Math.abs(goal - pivotGoalRad) < pivotGoalDeadbandRad) {
      return;
    }
    // 目標往下調（例如按住 LB 每 20 ms 降一點）：一律繼續「先降再升」。原本只看「目標比現在低」，
    // 手臂降到目標下方後就判斷成不用先降、改往上，下一次目標又變低再往下 → 來回晃
    boolean goalDecreased = goal < pivotGoalRad;
    if (goalDecreased) {
      lastGoalDecreaseTime = Timer.getTimestamp();
    }
    pivotGoalRad = goal;

    double reference = pivotState == PivotState.POSITION ? pivotInputs.positionRad : goal;
    double undershoot =
        Math.max(goal - pivotBacklashApproachRad, pivotUndershootFloorRad);
    if ((goal < reference - pivotBacklashReplanRad || (goalDecreased && undershootPhase))
        && undershoot < goal) {
      undershootPhase = true;
      undershootGoalRad = undershoot;
    } else {
      undershootPhase = false;
    }
    pivotSettled = pivotSettledDebouncer.calculate(false);
  }

  /** 仰角回到收起位置（軟體限位最低點，30° 記號）。 */
  public void stowPivot() {
    setPivotGoal(pivotMinAngleRad);
  }

  /**
   * 手動要求重新歸零（R3）。
   * 往下壓到底歸零關掉時（11/20 起）：要在 disable 時、先用手把仰角放回 30° 記號再按，按下就把目前位置設成收起角度；
   * enable 時按不會動作（手臂不在記號上）。
   * 往下壓到底歸零開啟時：enable 時馬上歸零，disable 時在下次 enable 執行。
   */
  public void requestHoming() {
    if (!pivotStallHomingEnabled) {
      if (DriverStation.isEnabled()) {
        Logger.recordOutput("Shooter/HomingEvent", "R3 沒動作：請先 disable，把仰角放回 30° 記號再按");
      } else {
        rehomeCount++;
        completeHoming("R3：仰角放在 30° 記號上，設成收起角度", Timer.getTimestamp());
      }
      return;
    }
    if (DriverStation.isEnabled()) {
      startHoming(Timer.getTimestamp());
    } else {
      pivotState = PivotState.NOT_HOMED;
      needsHoming = true;
    }
  }

  /** 已歸零、到達目標、停穩並維持 0.1 s。 */
  @AutoLogOutput(key = "Shooter/PivotSettled")
  public boolean isPivotSettled() {
    return pivotState == PivotState.POSITION && pivotSettled;
  }

  public boolean isPivotHomed() {
    return pivotState == PivotState.POSITION;
  }

  public PivotState getPivotState() {
    return pivotState;
  }

  public double getPivotAngleRad() {
    return pivotInputs.positionRad;
  }

  public double getPivotGoalRad() {
    return pivotGoalRad;
  }
}
