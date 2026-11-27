package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.auto.PhaseReporter;
import frc.robot.shooting.ShotBook;
import frc.robot.shooting.ShotCalculator;
import frc.robot.shooting.ShotCalculator.ShotParameters;
import frc.robot.shooting.ShotTarget;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.feeder.FeederConstants;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.util.AimHeadingTracker;
import frc.robot.util.LoggedTunableNumber;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * 自動瞄準＋射擊（計畫書「射擊狀態機」）。手動期間：操作手把車開到射擊點、十字鍵選格，按下去就由這個指令自動轉車、調仰角、鎖死、一顆一顆放球。
 *
 * <pre>
 * PREPARE  預轉＋瞄準：飛輪、星形輪轉到目標轉速；車頭 PID（陀螺儀回授）轉到目標角；仰角到位。
 *          → 兩個轉速都在 ±3% 內 0.1 s（TEL 洞飛輪還要 ±1%，最多多等 1 s）、車頭誤差 &lt; 0.5°（TEL 洞 0.3°）且轉停 0.1 s、
 *            仰角停穩、位姿有效
 * LOCK     X 鎖死（TEL 洞預設改成車頭 PID 原地保持，見 holdAim），等 0.1 s 後再讀一次陀螺儀確認沒跑掉 → RELEASE
 *          （跑掉就回 PREPARE 重新瞄準）
 * RELEASE  藍輪慢速往前轉，CANrange 看到球就停（互鎖在 Feeder 裡）→ CONFIRM
 *          轉超過一顆球的角度或 1 s 沒看到球 → 沒球（剩餘 0）就結束，不然當卡球處理
 * CONFIRM  等球經過星形輪進飛輪：飛輪掉速 → 射出 +1 → RECOVER；0.5 s 沒掉速 → 卡球處理
 * RECOVER  等轉速回到 ±3%、確認車頭仍在範圍內 → 放下一顆（單發模式就結束）；車頭跑掉就回 PREPARE
 * JAM_CLEAR 停藍輪，星形輪反轉 0.2 s 再正轉，同時車子原地小幅快速左右轉（預設 ±5°、3 Hz、3 個來回）；
 *          轉速恢復且轉完 → 回 PREPARE 重新瞄準（幅度設 0 就不轉、直接回 RELEASE）；連續 2 次卡球 → 停止放球
 * </pre>
 *
 * <p>車頭目標角 = 幾何目標角＋相機修正（{@link AimHeadingTracker}，角速度低於 0.5 rad/s 才加）。
 *
 * <p>自動期間（比賽狀態機）用 {@link #forAuto}：射到指定顆數就結束；瞄準 2 s 還沒到位就重試一次，再不行回報 AIM_TIMEOUT（跳過這格）。
 */
public class AimAndShootCommand extends Command {
  /** 單發：射出一顆就結束；連發：按住期間一直射；定量：射到指定顆數就結束（自動期間）。 */
  public enum Mode {
    SINGLE,
    CONTINUOUS,
    COUNT
  }

  public enum State {
    PREPARE,
    LOCK,
    RELEASE,
    CONFIRM,
    RECOVER,
    JAM_CLEAR,
    DONE
  }

  /** 指令結束的原因（RobotContainer 依此讓搖桿震動提示操作手）。 */
  public enum Result {
    NONE,
    /** 單發模式射完一顆。 */
    SINGLE_DONE,
    /** 定量模式射完指定顆數。 */
    COUNT_DONE,
    /** 這一格已經射到上限（連發模式）。 */
    CELL_FULL,
    /** 瞄準逾時（自動期間：重試一次還是不行，跳過這格）。 */
    AIM_TIMEOUT,
    /** 沒球了。 */
    EMPTY,
    /** 連續卡球，停止放球。 */
    JAMMED,
    /** 仰角沒有歸零（歸零失敗），不能射。 */
    PIVOT_NOT_HOMED,
    /** 操作手放開按鍵或被其他指令中斷。 */
    INTERRUPTED
  }

  // ---- 車頭 PID（陀螺儀回授，ProfiledPIDController）★ 要實車調 ----
  private static final double ANGLE_KP = 5.0;
  private static final double ANGLE_KI = 0.5;
  private static final double ANGLE_KD = 0.3;
  private static final double ANGLE_IZONE_RAD = Units.degreesToRadians(3.0);
  private static final double ANGLE_MAX_VELOCITY = 4.0; // rad/s
  private static final double ANGLE_MAX_ACCELERATION = 12.0; // rad/s²

  /** 角速度低於這個值才算「轉停了」。 */
  private static final double AIM_MAX_YAW_RATE = 0.1; // rad/s

  /** 誤差在門檻內要維持多久才算到位。 */
  private static final double AIM_SETTLE_SEC = 0.1;

  /** X 鎖死後等模組轉好，再讀一次陀螺儀。 */
  private static final double LOCK_SETTLE_SEC = 0.1;

  /**
   * 鎖死之後的容許誤差 = 到位門檻 × 這個倍率（遲滯）。避免誤差剛好在門檻附近抖動時一直解鎖重瞄；真的被推動誤差會遠大於這個值。
   */
  private static final double LOCKED_TOLERANCE_FACTOR = 1.5;

  /**
   * TEL 洞鎖死後的容許倍率，NT 的 /Tuning/Shoot/TelLockedToleranceFactor（11/21 加）。1.0 = 鎖死後誤差超過到位門檻就解鎖重瞄
   * （不放寬）；11/21 實射有幾顆是在 0.6–0.9° 之間射出去的。
   */
  private static final LoggedTunableNumber TEL_LOCKED_TOLERANCE_FACTOR =
      new LoggedTunableNumber("Shoot/TelLockedToleranceFactor", LOCKED_TOLERANCE_FACTOR);

  /** 計畫書的逾時值：預轉 1.5 s 還沒到 → 記錄並繼續等。 */
  private static final double SPINUP_WARN_SEC = 1.5;

  /** 瞄準 2 s 還沒到：手動期間只記錄警告；自動期間重試一次，再不行跳過這格。 */
  private static final double AIM_WARN_SEC = 2.0;

  /** 放球後 0.5 s 沒掉速 → 卡球處理。 */
  private static final double CONFIRM_TIMEOUT_SEC = 0.5;

  /**
   * CANrange 看到球後這麼久、球已經不在感測器前（被星形輪帶走），也算射出。11/20 實車：有些球進飛輪只掉速 2.2%（門檻 3%），
   * 沒算到 → 被當成卡球又放一顆（每次連射兩顆、落點不同）。球從看到到進飛輪約 0.04–0.16 s，取 0.25 s 才確認並反轉，
   * 不會把還沒進飛輪的球拉回來。真的卡住時球會一直停在感測器前，還是會進卡球處理。
   */
  private static final double BALL_GONE_CONFIRM_SEC = 0.25;

  /** 連續幾次卡球就停止放球。 */
  private static final int MAX_CONSECUTIVE_JAMS = 2;

  // ---- 卡球時原地小幅快速左右轉（11/21 加：使用者實驗過，這樣比前後搖有效）★ 實車調，NT 的 /Tuning/Shoot/JamWiggle/ ----
  // 車頭 = 卡球當下的角度 + 幅度 × sin(2π × 頻率 × t)，轉整數個來回，結束時回到原角度；之後回 PREPARE 重新瞄準。
  // 幅度設 0 = 不轉（跟以前一樣 X 鎖死等星形輪反轉）。
  private static final LoggedTunableNumber JAM_WIGGLE_AMPLITUDE_DEG =
      new LoggedTunableNumber("Shoot/JamWiggle/AmplitudeDeg", 5.0);
  private static final LoggedTunableNumber JAM_WIGGLE_FREQUENCY_HZ =
      new LoggedTunableNumber("Shoot/JamWiggle/FrequencyHz", 3.0);
  private static final LoggedTunableNumber JAM_WIGGLE_CYCLES =
      new LoggedTunableNumber("Shoot/JamWiggle/Cycles", 3.0);

  /** 瞄好之後怎麼停住：0 = 全部 X 鎖死（以前的做法）、1 = TEL 洞用車頭 PID 保持（預設）、2 = 全部用車頭 PID 保持。 */
  private static final LoggedTunableNumber HOLD_HEADING_MODE =
      new LoggedTunableNumber("Shoot/HoldHeadingMode", 1.0);

  /**
   * 瞄準時的最小轉速（°/s），誤差大於門檻一半時才用；0 = 不用。11/21 實車 8°/s：TEL 放球時車頭誤差 0.1–0.3°（原本卡在差
   * 0.74° 推不動）。
   */
  private static final LoggedTunableNumber AIM_MIN_OMEGA_DEG_PER_SEC =
      new LoggedTunableNumber("Shoot/AimMinOmegaDegPerSec", 8.0);

  /** 轉動時車頭跟不上的修正（rad/s 每 rad）。 */
  private static final double JAM_WIGGLE_KP = 6.0;

  /** 轉動的角速度上限（rad/s）。 */
  private static final double JAM_WIGGLE_MAX_OMEGA = 4.0;

  private final Drive drive;
  private final Shooter shooter;
  private final Feeder feeder;
  private final ShotCalculator calculator;
  private final Supplier<ShotTarget> targetSupplier;
  private final ShotBook shotBook;
  private final Mode mode;
  private final int maxShots;
  private final boolean skipOnAimTimeout;
  private final BooleanSupplier stopWhenCellFull;
  private final BooleanSupplier poseValid;
  private final AimHeadingTracker aimTracker;
  private final PhaseReporter phaseReporter;
  private final Consumer<Result> onFinish;

  private final ProfiledPIDController headingController =
      new ProfiledPIDController(
          ANGLE_KP,
          ANGLE_KI,
          ANGLE_KD,
          new TrapezoidProfile.Constraints(ANGLE_MAX_VELOCITY, ANGLE_MAX_ACCELERATION));

  private State state = State.PREPARE;
  private Result result = Result.NONE;
  private double stateStartTime = 0.0;
  private double aimedSince = -1.0;
  private int shotCountAtRelease = 0;

  /**
   * 放球被中斷後的這段時間內，CANrange 還看到球，就代表那顆已經過了藍輪、會被星形輪送去射掉（沒瞄準）。 藍輪直驅時停下會滑一點，
   * 下一顆球本來就貼在 CANrange 前，中斷時常常已經擋不住。
   */
  private static final double ESCAPED_BALL_WINDOW_SEC = 0.5;

  private double escapedBallWatchUntil = -1.0;
  private int releasedCountAtCancel = 0;
  private int consecutiveJams = 0;
  private double jamHeadingRad = 0.0; // 卡球當下的車頭角（原地轉動的中心）
  private double jamWiggleAmplitudeRad = 0.0;
  private double jamWiggleFrequencyHz = 0.0;
  private double jamWiggleDurationSec = 0.0;
  private int shotsThisCommand = 0;
  private boolean warnedSpinup = false;
  private boolean warnedAim = false;
  private boolean retriedAim = false;
  private double exactSpeedWaitSince = -1.0; // TEL 洞：其他都好了、只差轉速還沒穩到 ±1% 的起始時間
  private ShotTarget currentTarget;

  /**
   * 手動期間用。
   *
   * @param targetSupplier 目前選的目標（手動期間就是十字鍵選的格子）
   * @param mode 單發或連發
   * @param stopWhenCellFull 連發模式下，這一格射到上限就自動停
   * @param poseValid 位姿是否可信（LidarPoseGate 正在觀察大跳動時是 false）
   * @param aimTracker 相機修正（可以是 null）
   * @param phaseReporter 回報 AIM／SHOOT 給 Pi（可以是 null）
   * @param onFinish 指令結束時呼叫（傳入結束原因）
   */
  public AimAndShootCommand(
      Drive drive,
      Shooter shooter,
      Feeder feeder,
      ShotCalculator calculator,
      Supplier<ShotTarget> targetSupplier,
      ShotBook shotBook,
      Mode mode,
      BooleanSupplier stopWhenCellFull,
      BooleanSupplier poseValid,
      AimHeadingTracker aimTracker,
      PhaseReporter phaseReporter,
      Consumer<Result> onFinish) {
    this(
        drive,
        shooter,
        feeder,
        calculator,
        targetSupplier,
        shotBook,
        mode,
        mode == Mode.SINGLE ? 1 : Integer.MAX_VALUE,
        false,
        stopWhenCellFull,
        poseValid,
        aimTracker,
        phaseReporter,
        onFinish);
  }

  private AimAndShootCommand(
      Drive drive,
      Shooter shooter,
      Feeder feeder,
      ShotCalculator calculator,
      Supplier<ShotTarget> targetSupplier,
      ShotBook shotBook,
      Mode mode,
      int maxShots,
      boolean skipOnAimTimeout,
      BooleanSupplier stopWhenCellFull,
      BooleanSupplier poseValid,
      AimHeadingTracker aimTracker,
      PhaseReporter phaseReporter,
      Consumer<Result> onFinish) {
    this.drive = drive;
    this.shooter = shooter;
    this.feeder = feeder;
    this.calculator = calculator;
    this.targetSupplier = targetSupplier;
    this.shotBook = shotBook;
    this.mode = mode;
    this.maxShots = maxShots;
    this.skipOnAimTimeout = skipOnAimTimeout;
    this.stopWhenCellFull = stopWhenCellFull;
    this.poseValid = poseValid;
    this.aimTracker = aimTracker;
    this.phaseReporter = phaseReporter;
    this.onFinish = onFinish;
    headingController.enableContinuousInput(-Math.PI, Math.PI);
    headingController.setIZone(ANGLE_IZONE_RAD);
    addRequirements(drive, shooter, feeder);
  }

  /**
   * 自動期間（比賽狀態機）用：對固定目標射 count 顆就結束（這一格先滿了也結束）；瞄準 2 s 還沒到位重試一次，再不行回報
   * AIM_TIMEOUT。
   */
  public static AimAndShootCommand forAuto(
      Drive drive,
      Shooter shooter,
      Feeder feeder,
      ShotCalculator calculator,
      ShotTarget target,
      int count,
      ShotBook shotBook,
      BooleanSupplier poseValid,
      AimHeadingTracker aimTracker,
      PhaseReporter phaseReporter,
      Consumer<Result> onFinish) {
    return new AimAndShootCommand(
        drive,
        shooter,
        feeder,
        calculator,
        () -> target,
        shotBook,
        Mode.COUNT,
        Math.max(count, 1),
        true,
        () -> true,
        poseValid,
        aimTracker,
        phaseReporter,
        onFinish);
  }

  @Override
  public void initialize() {
    result = Result.NONE;
    escapedBallWatchUntil = -1.0;
    consecutiveJams = 0;
    shotsThisCommand = 0;
    retriedAim = false;
    exactSpeedWaitSince = -1.0;
    currentTarget = targetSupplier.get();
    if (mode == Mode.SINGLE) {
      // 11/19：單發（主搖桿 A）先把藍輪、星形輪反轉一下，拉開擠在星形輪前的球；瞄準同時進行，星形輪回到轉速才會放球
      feeder.startPreReverse();
    }
    transitionTo(State.PREPARE);
  }

  public State getState() {
    return state;
  }

  public Result getResult() {
    return result;
  }

  public ShotTarget getCurrentTarget() {
    return currentTarget;
  }

  public int getShotsThisCommand() {
    return shotsThisCommand;
  }

  @Override
  public void execute() {
    double now = Timer.getTimestamp();

    // 中斷放球後還是有一顆跑出去：從剩餘球數扣掉（不算進任何一格，那顆沒瞄準），不然最後會以為還有球、一直判卡球
    if (escapedBallWatchUntil >= 0.0) {
      if (feeder.getReleasedCount() > releasedCountAtCancel) {
        escapedBallWatchUntil = -1.0;
        shotBook.recordEscapedBall();
        Logger.recordOutput("Shoot/Warning", "中斷放球時有一顆已經過了藍輪、被射出去（沒瞄準，不算進九宮格）");
      } else if (now > escapedBallWatchUntil) {
        escapedBallWatchUntil = -1.0;
      }
    }

    // 連發時操作手可以換格：等手上這顆射完（不在 RELEASE／CONFIRM／JAM_CLEAR）才換
    ShotTarget selected = targetSupplier.get();
    boolean targetChanged = selected != currentTarget;
    if (targetChanged
        && (state == State.PREPARE || state == State.LOCK || state == State.RECOVER)) {
      currentTarget = selected;
      if (state != State.PREPARE) {
        transitionTo(State.PREPARE);
      }
      targetChanged = false;
    }

    ShotParameters params = calculator.calculate(drive.getPose(), currentTarget);

    // 車頭目標角 = 幾何目標角＋相機修正（轉得慢、有資料時才有修正）
    double cameraCorrectionRad =
        aimTracker == null
            ? 0.0
            : aimTracker.getCorrectionRad(currentTarget, now, drive.getYawRateRadPerSec());
    double targetHeadingRad = params.robotHeading().getRadians() + cameraCorrectionRad;

    // 整個射擊過程飛輪、星形輪都保持轉速，仰角跟著目標
    shooter.setFlywheelRpm(params.flywheelRpm());
    shooter.setPivotGoal(params.pivotAngleRad());
    feeder.setStarGoal(FeederConstants.starShootRpm);

    double headingErrorRad =
        MathUtil.angleModulus(targetHeadingRad - drive.getRotation().getRadians());
    boolean headingOk = Math.abs(headingErrorRad) < params.headingToleranceRad();
    boolean headingStillOk =
        Math.abs(headingErrorRad)
            < params.headingToleranceRad()
                * (currentTarget.isTel()
                    ? Math.max(TEL_LOCKED_TOLERANCE_FACTOR.get(), 1.0)
                    : LOCKED_TOLERANCE_FACTOR);
    boolean spunUp = isSpunUp(params, now);
    double elapsed = now - stateStartTime;

    switch (state) {
      case PREPARE -> {
        // 只轉車頭、不平移（車子停在射擊點）
        double omega =
            headingController.calculate(drive.getRotation().getRadians(), targetHeadingRad);
        // 最後不到 1° 時 PID 輸出太小、推不動輪子（11/21 實車：命令 5°/s、馬達只拿到 0.13 V，卡在差 0.74°）
        double minOmega = Units.degreesToRadians(Math.max(AIM_MIN_OMEGA_DEG_PER_SEC.get(), 0.0));
        if (minOmega > 0.0
            && Math.abs(headingErrorRad) > params.headingToleranceRad() * 0.5
            && Math.abs(omega) < minOmega) {
          omega = Math.copySign(minOmega, headingErrorRad);
        }
        drive.runVelocity(new ChassisSpeeds(0.0, 0.0, omega));

        boolean aimedNow = headingOk && Math.abs(drive.getYawRateRadPerSec()) < AIM_MAX_YAW_RATE;
        if (!aimedNow) {
          aimedSince = -1.0;
        } else if (aimedSince < 0.0) {
          aimedSince = now;
        }
        boolean aimed = aimedSince >= 0.0 && now - aimedSince >= AIM_SETTLE_SEC;

        if (!spunUp && elapsed > SPINUP_WARN_SEC && !warnedSpinup) {
          warnedSpinup = true;
          Logger.recordOutput(
              "Shoot/Warning",
              String.format(
                  "預轉超過 1.5 s 還沒到速：飛輪 %.0f／%.0f RPM%s、星形輪 %.0f／%.0f RPM%s",
                  shooter.getFlywheelRpm(),
                  shooter.getFlywheelGoalRpm(),
                  shooter.isFlywheelReady() ? "" : "（未到）",
                  feeder.getStarRpm(),
                  feeder.getStarGoalRpm(),
                  feeder.isStarReady() ? "" : "（未到）"));
        }
        if (shooter.getPivotState() == Shooter.PivotState.NOT_HOMED && elapsed > 0.5) {
          finish(Result.PIVOT_NOT_HOMED);
          break;
        }
        // 瞄準逾時：車頭、仰角、位姿 2 s 還沒全部到位（預轉慢不算，只記錄、繼續等）
        boolean aimReady = aimed && shooter.isPivotSettled() && poseValid.getAsBoolean();
        if (!aimReady && elapsed > AIM_WARN_SEC) {
          if (skipOnAimTimeout) {
            if (!retriedAim) {
              retriedAim = true;
              Logger.recordOutput("Shoot/Warning", "瞄準超過 2 s 還沒到位：重試一次");
              transitionTo(State.PREPARE);
            } else {
              Logger.recordOutput("Shoot/Warning", "瞄準重試後還是沒到位：跳過 " + currentTarget.label());
              finish(Result.AIM_TIMEOUT);
            }
            break;
          } else if (!warnedAim) {
            warnedAim = true;
            Logger.recordOutput("Shoot/Warning", "瞄準超過 2 s 還沒到位");
          }
        }

        if (aimed && spunUp && shooter.isPivotSettled() && poseValid.getAsBoolean()) {
          holdAim(targetHeadingRad);
          transitionTo(State.LOCK);
        }
      }

      case LOCK -> {
        holdAim(targetHeadingRad);
        if (!shooter.isPivotHomed()) {
          // 仰角零點遺失（SPARK 重開）：正在重新歸零，回去等仰角到位
          transitionTo(State.PREPARE);
        } else if (elapsed >= LOCK_SETTLE_SEC) {
          if (headingStillOk) {
            beginRelease();
          } else {
            // 鎖死時車頭跑掉了：解鎖重新瞄準
            transitionTo(State.PREPARE);
          }
        }
      }

      case RELEASE -> {
        holdAim(targetHeadingRad);
        Feeder.ReleaseState releaseState = feeder.getReleaseState();
        if (releaseState == Feeder.ReleaseState.RELEASED) {
          // CANrange 看到球：已經碰到星形輪，一定會出去，先確認射出、記下來（不然射擊紀錄少一顆）
          transitionTo(State.CONFIRM);
          break;
        }
        if (!headingStillOk || !shooter.isPivotHomed()) {
          // 被推動，或仰角零點遺失（SPARK 重開、仰角往止點掉）：球還沒到星形輪就停藍輪，重新瞄準
          if (!shooter.isPivotHomed()) {
            Logger.recordOutput("Shoot/Warning", "放球途中仰角零點遺失：停止放球，等重新歸零");
          }
          feeder.cancelRelease();
          escapedBallWatchUntil = now + ESCAPED_BALL_WINDOW_SEC;
          releasedCountAtCancel = feeder.getReleasedCount();
          transitionTo(State.PREPARE);
          break;
        }
        switch (releaseState) {
          case NO_BALL -> {
            feeder.cancelRelease();
            if (shotBook.getRemainingBalls() <= 0) {
              finish(Result.EMPTY);
            } else {
              startJamClear();
            }
          }
          case IDLE -> feeder.startRelease(); // 保險：被別的地方清掉就重新開始
          default -> {} // RUNNING／WAITING_INTERLOCK：繼續等
        }
      }

      case CONFIRM -> {
        holdAim(targetHeadingRad);
        boolean flywheelDropped = shooter.getShotCount() > shotCountAtRelease;
        boolean ballGone = !feeder.isBallDetected() && elapsed >= BALL_GONE_CONFIRM_SEC;
        if (flywheelDropped || ballGone) {
          // 飛輪掉速（或球已被星形輪帶走）→ 射出 +1；藍輪、星形輪反轉，把後面的球拉回去
          feeder.onShotFired();
          shotBook.recordShot(currentTarget);
          shotsThisCommand++;
          consecutiveJams = 0;
          retriedAim = false;
          feeder.cancelRelease();
          transitionTo(State.RECOVER);
        } else if (elapsed > CONFIRM_TIMEOUT_SEC) {
          feeder.cancelRelease();
          startJamClear();
        }
      }

      case RECOVER -> {
        holdAim(targetHeadingRad);
        if (shotsThisCommand >= maxShots) {
          finish(mode == Mode.SINGLE ? Result.SINGLE_DONE : Result.COUNT_DONE);
        } else if (stopWhenCellFull.getAsBoolean() && shotBook.isFull(currentTarget)) {
          finish(Result.CELL_FULL);
        } else if (!headingStillOk) {
          transitionTo(State.PREPARE);
        } else if (spunUp && shooter.isPivotSettled()) {
          // 轉速回到 ±3%、車頭仍在範圍內 → 放下一顆
          beginRelease();
        }
      }

      case JAM_CLEAR -> {
        boolean wiggling = jamWiggleDurationSec > 0.0;
        boolean wiggleDone = elapsed >= jamWiggleDurationSec;
        if (wiggling && !wiggleDone) {
          drive.runVelocity(new ChassisSpeeds(0.0, 0.0, jamWiggleOmega(elapsed)));
        } else {
          drive.stopWithX();
        }
        switch (feeder.getJamClearState()) {
          case DONE -> {
            if (!wiggleDone) {
              break; // 星形輪先恢復了：轉完再放球
            }
            feeder.resetJamClear();
            if (consecutiveJams >= MAX_CONSECUTIVE_JAMS) {
              finish(Result.JAMMED);
            } else if (wiggling) {
              // 車頭動過：重新瞄準（PREPARE → LOCK → RELEASE）再放球
              transitionTo(State.PREPARE);
            } else {
              beginRelease();
            }
          }
          case FAILED -> {
            feeder.resetJamClear();
            finish(Result.JAMMED);
          }
          default -> {} // 反轉／恢復中
        }
      }

      case DONE -> drive.stopWithX();
    }

    if (phaseReporter != null && state != State.DONE) {
      phaseReporter.report(
          state == State.PREPARE || state == State.LOCK
              ? PhaseReporter.Phase.AIM
              : PhaseReporter.Phase.SHOOT,
          currentTarget);
    }

    Logger.recordOutput("Shoot/State", state);
    Logger.recordOutput("Shoot/Target", currentTarget);
    Logger.recordOutput("Shoot/HeadingTargetDeg", Units.radiansToDegrees(targetHeadingRad));
    Logger.recordOutput("Shoot/CameraCorrectionDeg", Units.radiansToDegrees(cameraCorrectionRad));
    Logger.recordOutput("Shoot/HeadingErrorDeg", Units.radiansToDegrees(headingErrorRad));
    Logger.recordOutput("Shoot/DistanceMeters", params.distanceMeters());
    Logger.recordOutput("Shoot/PivotTargetDeg", Units.radiansToDegrees(params.pivotAngleRad()));
    Logger.recordOutput("Shoot/FlywheelTargetRpm", params.flywheelRpm());
    Logger.recordOutput("Shoot/SpunUp", spunUp);
    Logger.recordOutput("Shoot/HeadingOk", headingOk);
    Logger.recordOutput("Shoot/ShotsThisCommand", shotsThisCommand);
    Logger.recordOutput("Shoot/ConsecutiveJams", consecutiveJams);
  }

  /**
   * 飛輪、星形輪到速（±3% 維持 0.1 s）。TEL 洞還要飛輪現在在 ±1% 內（{@link
   * ShooterConstants#flywheelReadyToleranceTel}）；只差這一項等超過 1 s 就照 ±3% 射，不要卡住。
   */
  private boolean isSpunUp(ShotParameters params, double now) {
    boolean ready = shooter.isFlywheelReady() && feeder.isStarReady();
    boolean exact = shooter.isFlywheelWithin(params.flywheelToleranceFraction());
    if (!ready || exact) {
      exactSpeedWaitSince = -1.0;
      return ready;
    }
    if (exactSpeedWaitSince < 0.0) {
      exactSpeedWaitSince = now;
    }
    if (now - exactSpeedWaitSince <= ShooterConstants.flywheelTightToleranceMaxWaitSec) {
      return false;
    }
    Logger.recordOutput(
        "Shoot/Warning",
        String.format(
            "飛輪 1 s 內穩不到 ±%.0f%%：照 ±3%% 射（TEL 洞可能打低，飛輪 PID 要再調）",
            100.0 * params.flywheelToleranceFraction()));
    return true;
  }

  private void transitionTo(State newState) {
    if (newState == State.PREPARE) {
      // 重新瞄準：從目前角度與角速度重設車頭 PID，避免積分累積和曲線跳動
      headingController.reset(drive.getRotation().getRadians(), drive.getYawRateRadPerSec());
      aimedSince = -1.0;
      warnedSpinup = false;
      warnedAim = false;
    }
    state = newState;
    stateStartTime = Timer.getTimestamp();
  }

  private void beginRelease() {
    escapedBallWatchUntil = -1.0; // 開始放下一顆之後，看到的球就是這一顆的
    shotCountAtRelease = shooter.getShotCount();
    feeder.startRelease();
    transitionTo(State.RELEASE);
  }

  private void startJamClear() {
    consecutiveJams++;
    Logger.recordOutput("Shoot/Warning", "卡球處理（連續第 " + consecutiveJams + " 次）");
    feeder.startJamClear();
    jamHeadingRad = drive.getRotation().getRadians();
    jamWiggleAmplitudeRad = Units.degreesToRadians(Math.max(JAM_WIGGLE_AMPLITUDE_DEG.get(), 0.0));
    jamWiggleFrequencyHz = Math.max(JAM_WIGGLE_FREQUENCY_HZ.get(), 0.1);
    double cycles = Math.max(Math.round(JAM_WIGGLE_CYCLES.get()), 0);
    jamWiggleDurationSec = jamWiggleAmplitudeRad > 0.0 ? cycles / jamWiggleFrequencyHz : 0.0;
    transitionTo(State.JAM_CLEAR);
  }

  /**
   * 瞄好之後停住：預設 X 鎖死；TEL 洞（或 /Tuning/Shoot/HoldHeadingMode = 2 時全部）改成車頭 PID 原地保持、不轉 X 字。
   * 11/21 實車：轉成 X 字時車頭被帶偏約 2°（九宮格 1.47° → −0.55°），TEL 洞的門檻只有 0.5° 左右，會一直解鎖重瞄。
   */
  private void holdAim(double targetHeadingRad) {
    int mode = (int) Math.round(HOLD_HEADING_MODE.get());
    boolean hold = mode >= 2 || (mode == 1 && currentTarget.isTel());
    if (hold) {
      double omega =
          headingController.calculate(drive.getRotation().getRadians(), targetHeadingRad);
      drive.runVelocity(new ChassisSpeeds(0.0, 0.0, omega));
    } else {
      drive.stopWithX();
    }
  }

  /** 卡球原地轉動：照 sin 曲線的角速度（前饋）＋跟曲線的角度差（P）。 */
  private double jamWiggleOmega(double t) {
    double w = 2.0 * Math.PI * jamWiggleFrequencyHz;
    double desiredRad = jamHeadingRad + jamWiggleAmplitudeRad * Math.sin(w * t);
    double feedforward = jamWiggleAmplitudeRad * w * Math.cos(w * t);
    double errorRad = MathUtil.angleModulus(desiredRad - drive.getRotation().getRadians());
    double omega =
        MathUtil.clamp(
            feedforward + JAM_WIGGLE_KP * errorRad, -JAM_WIGGLE_MAX_OMEGA, JAM_WIGGLE_MAX_OMEGA);
    Logger.recordOutput("Shoot/JamWiggleTargetDeg", Units.radiansToDegrees(desiredRad));
    return omega;
  }

  private void finish(Result finishResult) {
    result = finishResult;
    feeder.cancelRelease();
    transitionTo(State.DONE);
  }

  @Override
  public boolean isFinished() {
    return state == State.DONE;
  }

  @Override
  public void end(boolean interrupted) {
    feeder.cancelRelease();
    if (feeder.getJamClearState() != Feeder.JamClearState.IDLE) {
      feeder.resetJamClear();
    }
    drive.stop();
    if (result == Result.NONE) {
      result = Result.INTERRUPTED;
    }
    Logger.recordOutput("Shoot/State", State.DONE);
    Logger.recordOutput("Shoot/Result", result);
    onFinish.accept(result);
  }
}
