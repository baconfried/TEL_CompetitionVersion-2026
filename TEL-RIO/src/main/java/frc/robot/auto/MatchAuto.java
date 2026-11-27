package frc.robot.auto;

import static frc.robot.auto.AutoConstants.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.MatchSettings;
import frc.robot.MatchSettings.Half;
import frc.robot.auto.ShotPlanner.Step;
import frc.robot.commands.DriveToShootingPointCommand;
import frc.robot.commands.ShotPlanCommand;
import frc.robot.shooting.GridColumn;
import frc.robot.shooting.ShotBook;
import frc.robot.shooting.ShotCalculator;
import frc.robot.shooting.ShotCalculator.ShotParameters;
import frc.robot.shooting.ShotTarget;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.feeder.FeederConstants;
import frc.robot.subsystems.perception.Perception;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.util.AimHeadingTracker;
import frc.robot.util.OpponentGuard;
import frc.robot.util.OpponentGuard.Opponent;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * 自動期間的比賽狀態機（計畫書的 AutoStrategy、「開賽流程」）。
 *
 * <pre>
 * 1. 開始    位姿設成起始框的起點（儀表板選的左右側）；射擊紀錄歸零（「接續」時從存檔還原）
 * 2. DRIVE   用 Nav2 開到射擊點（定位避障 Pi 離線、Nav2 沒指令 → roboRIO 直線路徑），最後一段 roboRIO 定位；
 *            離射擊點 1.2 m 內開始預轉，仰角先轉到第一格。下半場射擊點被對手佔住 → 改去備用點；
 *            下半場看不到對手（定位避障 Pi 離線，或在線但對手資料停了）→ 速度上限降低
 * 3. 到點    X 鎖死，等 LiDAR 累積平均收斂（0.3–0.5 s），確認亮的是哪個 TEL 洞
 * 4. 射擊    照 ShotPlanner 的順序一格一格射（換欄：解鎖 → 轉車 → 穩定 → 鎖死 → 確認車頭角 → 射）
 * 5. 完成    保持鎖死；第 61 秒起換手動
 * </pre>
 */
public class MatchAuto {
  /** 自動選單的三種跑法。 */
  public enum Mode {
    /** 一般比賽。 */
    NORMAL,
    /** 重開後接續存檔的進度（機器要放回起始框）。 */
    RESUME,
    /** 不用 Nav2，強制走 roboRIO 直線路徑（保底自動）。 */
    FALLBACK_ONLY
  }

  private final Drive drive;
  private final Shooter shooter;
  private final Feeder feeder;
  private final Perception perception;
  private final ShotCalculator calculator;
  private final ShotBook shotBook;
  private final MatchSettings settings;
  private final AimHeadingTracker aimTracker;
  private final PhaseReporter phaseReporter;
  private final Supplier<String> progressContent;

  // 儀表板（SmartDashboard/Auto/...）
  private final LoggedNetworkNumber telBallsFirstHalf =
      new LoggedNetworkNumber("/SmartDashboard/Auto/TelBallsFirstHalf", defaultTelBallsFirstHalf);
  private final LoggedNetworkNumber telBallsSecondHalf =
      new LoggedNetworkNumber("/SmartDashboard/Auto/TelBallsSecondHalf", defaultTelBallsSecondHalf);
  private final LoggedNetworkBoolean useNav2 =
      new LoggedNetworkBoolean("/SmartDashboard/Auto/UseNav2", true);

  // 這一場的狀態
  private Mode mode = Mode.NORMAL;
  private Half half = Half.FIRST;
  private Pose2d shootingPose = Pose2d.kZero;
  private Pose2d backupPose = Pose2d.kZero;
  private boolean usingBackup = false;
  private GridColumn savedDesignated = null;
  private GridColumn decidedDesignated = null;
  private boolean designatedDecided = false;
  private double settleStart = 0.0;

  /**
   * @param progressContent 目前的進度存檔內容（ProgressIO 的 input）
   */
  public MatchAuto(
      Drive drive,
      Shooter shooter,
      Feeder feeder,
      Perception perception,
      ShotCalculator calculator,
      ShotBook shotBook,
      MatchSettings settings,
      AimHeadingTracker aimTracker,
      PhaseReporter phaseReporter,
      Supplier<String> progressContent) {
    this.drive = drive;
    this.shooter = shooter;
    this.feeder = feeder;
    this.perception = perception;
    this.calculator = calculator;
    this.shotBook = shotBook;
    this.settings = settings;
    this.aimTracker = aimTracker;
    this.phaseReporter = phaseReporter;
    this.progressContent = progressContent;
  }

  /** 建立一整場的自動指令。 */
  public Command build(Mode runMode) {
    DriveToShootingPointCommand driveCommand =
        new DriveToShootingPointCommand(
            drive,
            perception,
            this::driveTarget,
            () -> runMode != Mode.FALLBACK_ONLY && useNav2.get(),
            () -> true,
            this::activeOpponents,
            // 下半場看不到對手：定位避障 Pi 離線，或在線但 /pi/opponents 0.5 s 沒更新（opponent_tracker 當掉、重開）
            () -> half == Half.SECOND && !perception.isOpponentDataFresh(),
            phaseReporter);
    return Commands.sequence(
            Commands.runOnce(() -> start(runMode), drive, shooter, feeder),
            driveCommand.deadlineFor(
                Commands.run(() -> preSpin(driveCommand.getRemainingDistance()), shooter, feeder)),
            Commands.run(this::settle, drive, shooter, feeder)
                .until(this::isSettled)
                .beforeStarting(() -> settleStart = Timer.getTimestamp()),
            Commands.defer(this::shootingCommand, Set.of(drive, shooter, feeder)),
            Commands.run(this::holdDone, drive, shooter, feeder))
        .withName("MatchAuto(" + runMode + ")");
  }

  // ======================= 各階段 =======================

  private void start(Mode runMode) {
    mode = runMode;
    half = settings.getHalf();
    usingBackup = false;
    savedDesignated = null;
    decidedDesignated = null;
    designatedDecided = false;
    aimTracker.clear();

    if (runMode == Mode.RESUME) {
      Optional<MatchProgress.Saved> saved = MatchProgress.parse(progressContent.get());
      if (saved.isPresent() && saved.get().half() == half) {
        // 先設指定格：restore 會觸發存檔，這時還沒設的話存檔會被寫成「不知道」
        savedDesignated = saved.get().designated();
        shotBook.restore(half, saved.get().shots(), saved.get().remaining());
        Logger.recordOutput("Auto/Status", "接續：" + saved.get().summary());
      } else {
        shotBook.reset(half);
        Logger.recordOutput("Auto/Warning", "沒有可以接續的存檔（或半場不一樣），從頭開始");
      }
    } else {
      shotBook.reset(half);
      Logger.recordOutput("Auto/Status", "開始：" + half.label);
    }
    shotBook.notifyChanged(); // 新的一場：存檔從這裡開始

    Pose2d startPose = settings.getStartPose();
    drive.setPose(startPose);
    // disable 時 RobotContainer 已經每 1 s 送過（StartPoseBroadcaster，「接續」除外），開賽時照樣再送一次
    perception.publishInitialPose(startPose, Timer.getTimestamp());
    shootingPose = settings.getShootingPose();
    backupPose = settings.getBackupShootingPose();
    Logger.recordOutput("Auto/Mode", runMode);
    Logger.recordOutput("Auto/ShootingPose", shootingPose);
  }

  /** 開車的目標：射擊點（下半場被佔住就換備用點），車頭先轉向第一格。 */
  private Pose2d driveTarget() {
    if (half == Half.SECOND
        && !usingBackup
        && OpponentGuard.isOccupied(
            shootingPose.getTranslation(), activeOpponents(), Timer.getTimestamp())) {
      usingBackup = true;
      Logger.recordOutput("Auto/Warning", "射擊點被對手佔住，改去備用點");
    }
    Pose2d base = usingBackup ? backupPose : shootingPose;
    ShotTarget first = firstTarget();
    Rotation2d heading =
        first == null ? base.getRotation() : calculator.calculate(base, first).robotHeading();
    Logger.recordOutput("Auto/UsingBackupPoint", usingBackup);
    return new Pose2d(base.getTranslation(), heading);
  }

  /** 照目前知道的資訊，第一個要射的目標（預轉、轉車頭用）。 */
  private ShotTarget firstTarget() {
    List<Step> plan = makePlan(currentDesignatedGuess());
    return plan.isEmpty() ? null : plan.get(0).target();
  }

  private GridColumn currentDesignatedGuess() {
    if (designatedDecided) {
      return decidedDesignated;
    }
    return perception.getDesignatedColumn().orElse(savedDesignated);
  }

  /** 飛輪、星形輪預轉，仰角先轉到第一格（只在接近射擊點時）。 */
  private void preSpin(double remainingDistance) {
    feeder.cancelRelease();
    if (remainingDistance > preSpinDistanceMeters) {
      shooter.stopFlywheel();
      feeder.stopStar();
      return;
    }
    spinForFirstTarget();
  }

  private void spinForFirstTarget() {
    ShotTarget first = firstTarget();
    if (first == null) {
      return;
    }
    Pose2d base = usingBackup ? backupPose : shootingPose;
    ShotParameters params = calculator.calculate(base, first);
    shooter.setFlywheelRpm(params.flywheelRpm());
    shooter.setPivotGoal(params.pivotAngleRad());
    feeder.setStarGoal(FeederConstants.starShootRpm);
  }

  /** 到點：X 鎖死、保持預轉，等 LiDAR 收斂、等 LED 判斷。 */
  private void settle() {
    drive.stopWithX();
    feeder.cancelRelease();
    spinForFirstTarget();
    phaseReporter.report(PhaseReporter.Phase.AIM, firstTarget());
  }

  private boolean isSettled() {
    double t = Timer.getTimestamp() - settleStart;
    // LiDAR 收斂只在定位避障 Pi 在線時等；LED 只在視覺 Pi 在線時等（離線的那一片不用等）
    boolean lidarOk =
        !perception.isNavPiOnline()
            || drive.getLidarAveragingCount() >= settleLidarSamples
            || t >= settleMaxSec;
    boolean ledOk =
        !perception.isVisionPiOnline()
            || perception.getDesignatedColumn().isPresent()
            || savedDesignated != null
            || t >= designatedWaitSec;
    return t >= settleMinSec && lidarOk && ledOk;
  }

  /** 到點後決定指定格、排出射擊計畫。 */
  private Command shootingCommand() {
    decidedDesignated = perception.getDesignatedColumn().orElse(savedDesignated);
    designatedDecided = true;
    if (decidedDesignated == null) {
      Logger.recordOutput("Auto/Warning", "LED 判斷不出來：不射 TEL，球改射九宮格");
    }
    List<Step> plan = makePlan(decidedDesignated);
    Logger.recordOutput(
        "Auto/Designated", decidedDesignated == null ? "不知道" : decidedDesignated.label);
    Logger.recordOutput("Auto/PlannedBalls", ShotPlanner.totalBalls(plan));
    shotBook.notifyChanged(); // 進度存檔記下指定格
    GridColumn lastColumn = plan.isEmpty() ? GridColumn.CENTER : plan.get(plan.size() - 1).target().column;
    return new ShotPlanCommand(
        drive,
        shooter,
        feeder,
        calculator,
        shotBook,
        aimTracker,
        phaseReporter,
        plan,
        () -> ShotPlanner.fillRemaining(half, shotBook, lastColumn));
  }

  private List<Step> makePlan(GridColumn designated) {
    int tel =
        (int)
            Math.round(half == Half.FIRST ? telBallsFirstHalf.get() : telBallsSecondHalf.get());
    List<Step> plan = ShotPlanner.plan(half, settings.getOwnColumn(), designated, tel);
    plan = ShotPlanner.subtractShots(plan, shotBook);
    return ShotPlanner.limitToBalls(plan, shotBook.getRemainingBalls());
  }

  /** 射完：保持鎖死，飛輪停。 */
  private void holdDone() {
    drive.stopWithX();
    shooter.stopFlywheel();
    feeder.stopStar();
    feeder.cancelRelease();
    phaseReporter.report(PhaseReporter.Phase.DONE, null);
  }

  private List<Opponent> activeOpponents() {
    return half == Half.SECOND ? perception.getOpponents() : List.of();
  }

  /** 這一場決定的指定格（存檔用；還沒決定時用目前的猜測）。 */
  public GridColumn getDesignatedForProgress() {
    return designatedDecided ? decidedDesignated : currentDesignatedGuess();
  }

  public Mode getMode() {
    return mode;
  }
}
