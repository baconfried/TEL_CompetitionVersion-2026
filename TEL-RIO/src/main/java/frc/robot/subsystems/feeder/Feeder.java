package frc.robot.subsystems.feeder;

import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.subsystems.feeder.FeederConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.util.LoggedTunableNumber;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/**
 * 儲球與送球（計畫書的 Feeder 子系統）：藍輪放球、星形輪預加速、CANrange 計數。
 *
 * <p>放球規則（計畫書「送球」一節）：
 *
 * <ul>
 *   <li>一次放一顆：藍輪慢速往前轉，CANrange 看到球就立刻停，不用固定時間。
 *   <li>互鎖：星形輪和飛輪的實際轉速都達到目標的 90%，藍輪才能往前轉；放球途中任何一個掉到 90% 以下，就立刻停藍輪。
 *   <li>藍輪轉超過一顆球的角度、或 1 s 還沒看到球也停（回報 NO_BALL：卡球或沒球，由射擊流程看計數決定）。
 *   <li>CANrange 斷線時，藍輪改成每次轉固定角度放球。
 *   <li>計數：CANrange 看到一顆是「放出 +1」；一次「有球」的時間超過正常的 1.5 倍，代表兩顆黏在一起。
 *   <li>卡球處理：停藍輪，星形輪反轉 0.2 s 再正轉，轉速恢復算成功。
 *   <li>測試搖桿（test1）的 B：藍輪定速一直轉、連續送球（{@link #setBlueTestRpm}），互鎖一樣要過。
 * </ul>
 */
public class Feeder extends SubsystemBase {
  /** 單顆放球的狀態。 */
  public enum ReleaseState {
    /** 沒有在放球，藍輪停著擋住儲球道。 */
    IDLE,
    /** 藍輪往前轉，等 CANrange 看到球。 */
    RUNNING,
    /** 想放球但互鎖沒過（星形輪或飛輪 < 90%），藍輪暫停。 */
    WAITING_INTERLOCK,
    /** CANrange 看到球，藍輪已停：這顆球已經碰到星形輪，會被帶進飛輪。 */
    RELEASED,
    /** 轉超過一顆球的角度或 1 s 還沒看到球：卡球或沒球。 */
    NO_BALL
  }

  /** 卡球處理的狀態。 */
  public enum JamClearState {
    IDLE,
    /** 星形輪反轉中（0.2 s）。 */
    REVERSING,
    /** 星形輪恢復正轉，等轉速回來。 */
    RECOVERING,
    DONE,
    FAILED
  }

  private final FeederIO io;
  private final FeederIOInputsAutoLogged inputs = new FeederIOInputsAutoLogged();
  private final BooleanSupplier flywheelInterlockOk;

  // ---------------- 調參（Constants.tuningMode 時可在 /Tuning/ 底下即時改，調好抄回 FeederConstants） ----------------
  private final LoggedTunableNumber blueVelocityKpTunable =
      new LoggedTunableNumber("Blue/VelocityKp", blueVelocityKp);
  private final LoggedTunableNumber blueKsTunable = new LoggedTunableNumber("Blue/kS", blueKs);
  private final LoggedTunableNumber blueKvTunable = new LoggedTunableNumber("Blue/kV", blueKv);
  private final LoggedTunableNumber bluePositionKpTunable =
      new LoggedTunableNumber("Blue/PositionKp", bluePositionKp);
  private final LoggedTunableNumber starVelocityKpTunable =
      new LoggedTunableNumber("Star/VelocityKp", starVelocityKp);
  private final LoggedTunableNumber starKsTunable = new LoggedTunableNumber("Star/kS", starKs);
  private final LoggedTunableNumber starKvTunable = new LoggedTunableNumber("Star/kV", starKv);

  // ---------------- SysId（auto 選單裡選；先把儲球道的球全部拿掉） ----------------
  private final SysIdRoutine starSysId;
  private final SysIdRoutine blueSysId;
  private boolean starCharacterizing = false;
  private boolean blueCharacterizing = false;
  private boolean sysIdJitter = false;

  // 星形輪
  private double starGoalRpm = 0.0;
  private final Debouncer starReadyDebouncer =
      new Debouncer(starReadyDebounceSec, Debouncer.DebounceType.kRising);
  private boolean starReady = false;
  private boolean starWithinTolerance = false;

  // 手動退球（LB）
  private boolean manualReverse = false;
  /** 只有藍輪反轉（test1 十字鍵下）：星形輪照常。 */
  private boolean blueReverse = false;
  /** 放球時 CANrange 看到球、藍輪已停，等射擊指令確認這顆射出（飛輪掉速，onShotFired）再反轉。 */
  private boolean awaitingBallPass = false;

  /** 球通過後，藍輪和星形輪反轉到這個時間（把後面的球拉回去）。 */
  private double passReverseUntil = Double.NEGATIVE_INFINITY;

  // 測試搖桿 test1 的 B：藍輪定速連續送球（0 = 關）
  private double blueTestRpm = 0.0;
  private boolean blueTestRunning = false;

  // 放球
  private ReleaseState releaseState = ReleaseState.IDLE;
  private boolean releaseUsingFixedAngle = false;
  private double releaseStartPositionRot = 0.0;
  private double fixedReleaseTargetRot = 0.0;
  private double releaseRunTimeSec = 0.0;

  // 卡球處理
  private JamClearState jamState = JamClearState.IDLE;
  private double jamStateStartTime = 0.0;

  // 計數
  private double lastPeriodicTime = -1.0;
  private boolean lastDetected = false;
  private double detectStartTime = 0.0;
  private boolean detectStartedWithStarReady = false;
  private int releasedCount = 0;
  private double nominalDetectSec = nominalDetectSecInitial;
  private int doubleBallCount = 0;
  private double lastDoubleBallTime = -100.0;

  // 警示
  private final Alert blueDisconnectedAlert =
      new Alert("藍輪 SPARK MAX 斷線。", AlertType.kError);
  private final Alert starDisconnectedAlert =
      new Alert("星形輪 SPARK MAX 斷線。", AlertType.kError);
  private final Alert sensorDisconnectedAlert =
      new Alert("CANrange 斷線：改用固定角度放球，計數只靠飛輪掉速。", AlertType.kWarning);
  private final Alert doubleBallAlert =
      new Alert("偵測到兩顆球黏在一起送出（有球時間過長）。", AlertType.kWarning);
  private final Alert starUnreachableAlert = new Alert("", AlertType.kError);

  /**
   * @param flywheelInterlockOk 飛輪是否 ≥ 目標的 90%（由 Shooter 提供，互鎖用）
   */
  public Feeder(FeederIO io, BooleanSupplier flywheelInterlockOk) {
    this.io = io;
    this.flywheelInterlockOk = flywheelInterlockOk;

    // 星形輪（直驅 NEO）：準靜態每秒 1 V、動態 6 V
    starSysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(1.0).per(Second),
                Volts.of(6.0),
                Seconds.of(10.0),
                (state) -> Logger.recordOutput("Feeder/Star/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> io.setStarVoltage(voltage.in(Volts)), null, this));
    // 藍輪（直驅 NEO，平常只轉 90 RPM）：電壓給小一點，準靜態每秒 0.5 V、動態 3 V
    blueSysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                Volts.of(0.5).per(Second),
                Volts.of(3.0),
                Seconds.of(8.0),
                (state) -> Logger.recordOutput("Feeder/Blue/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> io.setBlueVoltage(voltage.in(Volts)), null, this));
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Feeder", inputs);

    double now = Timer.getTimestamp();

    updateTunableGains();
    // SysId 用的單位：圈、圈/秒
    Logger.recordOutput("Feeder/Star/SysIdVelocityRps", inputs.starVelocityRpm / 60.0);
    Logger.recordOutput("Feeder/Blue/SysIdVelocityRps", inputs.blueVelocityRpm / 60.0);
    // SysId 的電壓：AdvantageKit 只在數值改變時才寫進紀錄檔，動態測試時電壓固定（例如 6 V），整段只剩幾筆，SysId 會丟掉大部分資料
    // （11/13 實測：動態測試 158 筆位置只配到 5 筆電壓）。加上每個迴圈交替的 ±1 µV，讓每個迴圈都有一筆；對分析沒有影響。
    sysIdJitter = !sysIdJitter;
    double jitter = sysIdJitter ? 1e-6 : -1e-6;
    Logger.recordOutput("Feeder/Star/SysIdVoltage", inputs.starAppliedVolts + jitter);
    Logger.recordOutput("Feeder/Blue/SysIdVoltage", inputs.blueAppliedVolts + jitter);
    double dt = lastPeriodicTime < 0.0 ? 0.02 : MathUtil.clamp(now - lastPeriodicTime, 0.0, 0.1);
    lastPeriodicTime = now;

    // ---------- 星形輪到速 ----------
    starWithinTolerance =
        starGoalRpm > 0.0
            && Math.abs(inputs.starVelocityRpm - starGoalRpm) <= starReadyTolerance * starGoalRpm;
    starReady = starReadyDebouncer.calculate(starWithinTolerance);

    // ---------- CANrange 計數 ----------
    boolean detected = inputs.sensorConnected && inputs.ballDetected;
    if (detected && !lastDetected) {
      releasedCount++; // 放出 +1
      detectStartTime = now;
      detectStartedWithStarReady = starReady;
    } else if (!detected && lastDetected && detectStartedWithStarReady && starReady) {
      // 只在星形輪全程到速時判斷有球時間（星形輪停著時球會一直停在感測器前，不算）
      double duration = now - detectStartTime;
      if (duration > doubleBallFactor * nominalDetectSec) {
        doubleBallCount++;
        lastDoubleBallTime = now;
        Logger.recordOutput("Feeder/LastDoubleBallDurationSec", duration);
      } else {
        nominalDetectSec = 0.8 * nominalDetectSec + 0.2 * duration;
      }
    }
    lastDetected = detected;


    blueTestRunning = false;
    if (DriverStation.isDisabled()) {
      io.stopBlue();
      io.stopStar();
      releaseState = ReleaseState.IDLE;
      jamState = JamClearState.IDLE;
      awaitingBallPass = false;
      passReverseUntil = Double.NEGATIVE_INFINITY;
      blueTestRpm = 0.0; // 再 enable 時藍輪不會自己轉起來
    } else {
      // ---------- 卡球處理（優先於一般星形輪控制） ----------
      switch (jamState) {
        case REVERSING -> {
          io.stopBlue();
          io.setStarVoltage(jamReverseVolts);
          if (now - jamStateStartTime >= jamReverseSec) {
            jamState = JamClearState.RECOVERING;
            jamStateStartTime = now;
          }
        }
        case RECOVERING -> {
          io.stopBlue();
          runStar();
          if (starWithinTolerance) {
            jamState = JamClearState.DONE;
          } else if (now - jamStateStartTime > jamRecoverTimeoutSec) {
            jamState = JamClearState.FAILED;
          }
        }
        default -> {}
      }
      boolean jamActive = jamState == JamClearState.REVERSING || jamState == JamClearState.RECOVERING;

      // ---------- 星形輪 ----------
      if (starCharacterizing) {
        // SysId 在直接給電壓
      } else if (!jamActive) {
        if (manualReverse) {
          io.setStarVoltage(starManualReverseVolts);
        } else if (now < passReverseUntil) {
          io.setStarVoltage(starPassReverseVolts);
        } else {
          runStar();
        }
      }

      // ---------- 藍輪 ----------
      if (blueCharacterizing) {
        // SysId 在直接給電壓
      } else if (!jamActive) {
        if (manualReverse || blueReverse) {
          io.setBlueVoltage(blueManualReverseVolts);
        } else if (releaseState == ReleaseState.RUNNING
            || releaseState == ReleaseState.WAITING_INTERLOCK) {
          runRelease(dt, detected);
        } else if (now < passReverseUntil) {
          io.setBlueVoltage(bluePassReverseVolts);
        } else if (blueTestRpm > 0.0) {
          runBlueTest();
        } else {
          io.stopBlue();
        }
      }
    }

    // ---------- 警示與記錄 ----------
    blueDisconnectedAlert.set(!inputs.blueConnected);
    starDisconnectedAlert.set(!inputs.starConnected);
    sensorDisconnectedAlert.set(!inputs.sensorConnected);
    doubleBallAlert.set(now - lastDoubleBallTime < 3.0);
    boolean starUnreachable = starGoalRpm > starMaxUsableRpm;
    if (starUnreachable) {
      starUnreachableAlert.setText(
          String.format(
              "星形輪目標 %.0f RPM 超過可用上限 %.0f RPM（NEO 空載 ÷ 減速比 %.1f 的 85%%）：到不了速，不會放球。",
              starGoalRpm, starMaxUsableRpm, starGearRatio));
    }
    starUnreachableAlert.set(starUnreachable);

    Logger.recordOutput("Feeder/ReleaseState", releaseState);
    Logger.recordOutput("Feeder/JamClearState", jamState);
    Logger.recordOutput("Feeder/StarGoalRpm", starGoalRpm);
    Logger.recordOutput("Feeder/NominalDetectSec", nominalDetectSec);
    Logger.recordOutput("Feeder/DoubleBallCount", doubleBallCount);
    Logger.recordOutput("Feeder/ManualReverse", manualReverse);
    Logger.recordOutput("Feeder/BlueReverse", blueReverse);
    Logger.recordOutput("Feeder/AwaitingBallPass", awaitingBallPass);
    Logger.recordOutput("Feeder/PassReverse", now < passReverseUntil);
    Logger.recordOutput("Feeder/BlueTestRpm", blueTestRpm);
  }

  /** 測試搖桿 B：藍輪定速一直往前轉（看到球也不停），互鎖沒過就停著等。 */
  private void runBlueTest() {
    if (isInterlockOk()) {
      io.setBlueVelocity(blueTestRpm);
      blueTestRunning = true;
    } else {
      io.stopBlue();
    }
  }

  /** 調參模式下，/Tuning/ 底下的數值改了就套用。 */
  private void updateTunableGains() {
    LoggedTunableNumber.ifChanged(
        hashCode(),
        (values) -> io.setBlueGains(values[0], values[1], values[2], values[3]),
        blueVelocityKpTunable,
        blueKsTunable,
        blueKvTunable,
        bluePositionKpTunable);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        (values) -> io.setStarGains(values[0], values[1], values[2]),
        starVelocityKpTunable,
        starKsTunable,
        starKvTunable);
  }

  /** 星形輪 SysId 準靜態測試（auto 選單）。先把儲球道的球全部拿掉。 */
  public Command starSysIdQuasistatic(SysIdRoutine.Direction direction) {
    return wrapStarSysId(starSysId.quasistatic(direction));
  }

  /** 星形輪 SysId 動態測試（auto 選單）。 */
  public Command starSysIdDynamic(SysIdRoutine.Direction direction) {
    return wrapStarSysId(starSysId.dynamic(direction));
  }

  private Command wrapStarSysId(Command test) {
    return test.beforeStarting(
            () -> {
              stopAll();
              starCharacterizing = true;
            })
        .finallyDo(
            () -> {
              starCharacterizing = false;
              io.stopStar();
            });
  }

  /** 藍輪 SysId 準靜態測試（auto 選單）。藍輪會一直轉，先把儲球道的球全部拿掉。 */
  public Command blueSysIdQuasistatic(SysIdRoutine.Direction direction) {
    return wrapBlueSysId(blueSysId.quasistatic(direction));
  }

  /** 藍輪 SysId 動態測試（auto 選單）。 */
  public Command blueSysIdDynamic(SysIdRoutine.Direction direction) {
    return wrapBlueSysId(blueSysId.dynamic(direction));
  }

  private Command wrapBlueSysId(Command test) {
    return test.beforeStarting(
            () -> {
              stopAll();
              blueCharacterizing = true;
            })
        .finallyDo(
            () -> {
              blueCharacterizing = false;
              io.stopBlue();
            });
  }

  private void runStar() {
    if (starGoalRpm > 0.0) {
      io.setStarVelocity(starGoalRpm);
    } else {
      io.stopStar();
    }
  }

  private void runRelease(double dt, boolean detected) {
    boolean interlockOk = isInterlockOk();

    if (releaseUsingFixedAngle) {
      // CANrange 斷線：藍輪轉固定角度放一顆
      if (!interlockOk) {
        io.stopBlue();
        releaseState = ReleaseState.WAITING_INTERLOCK;
        return;
      }
      releaseState = ReleaseState.RUNNING;
      io.setBluePosition(fixedReleaseTargetRot);
      if (Math.abs(inputs.bluePositionRot - fixedReleaseTargetRot) < blueFixedReleaseToleranceRot) {
        io.stopBlue();
        releaseState = ReleaseState.RELEASED;
      }
      return;
    }

    if (detected || inputs.starCurrentAmps > starBallCurrentAmps) {
      // CANrange 看到球（或星形輪電流突增 = 咬到球，CANrange 漏看時）→ 藍輪停（煞車），星形輪把這顆推進飛輪；
      // 射出確認後（onShotFired）藍輪、星形輪才一起反轉。
      // 11/19 實車：看到球就反轉藍輪或 0.02 s 後反轉星形輪，常把正要進飛輪的球拉回來（飛輪沒掉速 → 卡球處理 → 多射一兩顆）
      io.stopBlue();
      awaitingBallPass = true;
      releaseState = ReleaseState.RELEASED;
      return;
    }
    if (!interlockOk) {
      io.stopBlue();
      releaseState = ReleaseState.WAITING_INTERLOCK;
      return;
    }

    releaseState = ReleaseState.RUNNING;
    releaseRunTimeSec += dt;
    double rotated = inputs.bluePositionRot - releaseStartPositionRot;
    if (rotated > blueMaxRotationsWithoutBall || releaseRunTimeSec > releaseTimeoutSec) {
      io.stopBlue();
      releaseState = ReleaseState.NO_BALL;
      return;
    }
    io.setBlueVelocity(blueReleaseRpm);
  }

  // ======================= 給指令用的介面 =======================

  /** 設定星形輪目標轉速（輪子 RPM）；0 代表停。 */
  public void setStarGoal(double rpm) {
    starGoalRpm = Math.max(rpm, 0.0);
  }

  public void stopStar() {
    setStarGoal(0.0);
  }

  /** 星形輪在目標 ±3% 內並維持 0.1 s。 */
  @AutoLogOutput(key = "Feeder/StarReady")
  public boolean isStarReady() {
    return starReady;
  }

  public double getStarRpm() {
    return inputs.starVelocityRpm;
  }

  public double getStarGoalRpm() {
    return starGoalRpm;
  }

  /** 星形輪實際轉速 ≥ 目標的某個比例；目標為 0 時回傳 false。 */
  public boolean isStarAboveFraction(double fraction) {
    return starGoalRpm > 0.0 && inputs.starVelocityRpm >= fraction * starGoalRpm;
  }

  /** 互鎖：星形輪和飛輪都 ≥ 目標的 90%。 */
  @AutoLogOutput(key = "Feeder/InterlockOk")
  public boolean isInterlockOk() {
    return isStarAboveFraction(interlockFraction) && flywheelInterlockOk.getAsBoolean();
  }

  /** 開始放一顆球（已經在放就不重來）。會關掉測試用的藍輪定速送球。 */
  public void startRelease() {
    stopBlueTest();
    if (releaseState == ReleaseState.RUNNING || releaseState == ReleaseState.WAITING_INTERLOCK) {
      return;
    }
    releaseState = ReleaseState.RUNNING;
    releaseUsingFixedAngle = !inputs.sensorConnected;
    releaseStartPositionRot = inputs.bluePositionRot;
    fixedReleaseTargetRot = inputs.bluePositionRot + blueRotationsPerBall;
    releaseRunTimeSec = 0.0;
  }

  /** 取消放球，藍輪立刻停（回到 IDLE）。 */
  public void cancelRelease() {
    if (releaseState == ReleaseState.RUNNING || releaseState == ReleaseState.WAITING_INTERLOCK) {
      io.stopBlue();
    }
    releaseState = ReleaseState.IDLE;
  }

  public ReleaseState getReleaseState() {
    return releaseState;
  }

  /** 開始卡球處理：停藍輪，星形輪反轉 0.2 s 再正轉。 */
  /**
   * 藍輪、星形輪先反轉 passReverseSec（主搖桿 A 單發開始時用，把擠在星形輪前的球拉回去）。反轉期間星形輪不到速，放球會等它回到轉速。
   */
  public void startPreReverse() {
    awaitingBallPass = false;
    passReverseUntil = Timer.getTimestamp() + passReverseSec;
  }

  /** 射擊指令確認這顆已經射出（飛輪掉速）：藍輪、星形輪反轉 passReverseSec，把後面的球拉回去。 */
  public void onShotFired() {
    if (awaitingBallPass) {
      awaitingBallPass = false;
      passReverseUntil = Timer.getTimestamp() + passReverseSec;
    }
  }

  public void startJamClear() {
    cancelRelease();
    stopBlueTest();
    awaitingBallPass = false;
    passReverseUntil = Double.NEGATIVE_INFINITY;
    jamState = JamClearState.REVERSING;
    jamStateStartTime = Timer.getTimestamp();
  }

  public JamClearState getJamClearState() {
    return jamState;
  }

  /** 卡球處理結束後（DONE／FAILED）清回 IDLE。 */
  public void resetJamClear() {
    jamState = JamClearState.IDLE;
  }

  /** 手動退球（按住 LB）：藍輪、星形輪都反轉。 */
  public void setManualReverse(boolean enabled) {
    manualReverse = enabled;
    if (enabled) {
      cancelRelease();
      stopBlueTest();
      jamState = JamClearState.IDLE;
    }
  }

  /** 只有藍輪反轉（測試用，卡球時把球退回儲球道）；星形輪照常轉。 */
  public void setBlueReverse(boolean enabled) {
    blueReverse = enabled;
    if (enabled) {
      cancelRelease();
      stopBlueTest();
      jamState = JamClearState.IDLE;
    }
  }

  /** 全部停：星形輪目標歸零、取消放球、卡球處理和藍輪定速送球。 */
  public void stopAll() {
    stopStar();
    cancelRelease();
    stopBlueTest();
    jamState = JamClearState.IDLE;
    manualReverse = false;
    blueReverse = false;
  }

  /**
   * 測試用（test1 搖桿 B）：藍輪以固定轉速一直往前轉、連續送球（不像 {@link #startRelease()} 看到球就停）。
   *
   * <p>互鎖照樣要過：星形輪和飛輪都 ≥ 目標的 90% 才會轉，沒過就停著等。手動退球、放球、卡球處理都比這個優先，開始放球、
   * 卡球處理、手動退球或 {@link #stopAll()} 都會把它關掉；disable 時也會自動關掉。
   *
   * @param rpm 藍輪轉速（輪子 RPM）；0 或負值代表關掉
   */
  public void setBlueTestRpm(double rpm) {
    blueTestRpm = Math.max(rpm, 0.0);
  }

  public void stopBlueTest() {
    blueTestRpm = 0.0;
  }

  /** 藍輪定速送球這個迴圈有沒有真的在轉（開著但互鎖沒過、或被其他動作蓋過時是 false）。 */
  @AutoLogOutput(key = "Feeder/BlueTestRunning")
  public boolean isBlueTestRunning() {
    return blueTestRunning;
  }

  /** CANrange 看到的累計放出數。 */
  @AutoLogOutput(key = "Feeder/ReleasedCount")
  public int getReleasedCount() {
    return releasedCount;
  }

  @AutoLogOutput(key = "Feeder/BallDetected")
  public boolean isBallDetected() {
    return inputs.sensorConnected && inputs.ballDetected;
  }

  public boolean isSensorConnected() {
    return inputs.sensorConnected;
  }

  public int getDoubleBallCount() {
    return doubleBallCount;
  }
}
