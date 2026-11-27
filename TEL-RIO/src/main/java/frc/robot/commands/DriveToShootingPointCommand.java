package frc.robot.commands;

import static frc.robot.auto.AutoConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.auto.PhaseReporter;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.perception.Perception;
import frc.robot.subsystems.perception.Perception.NavCommand;
import frc.robot.subsystems.perception.Perception.NavStatus;
import frc.robot.util.OpponentGuard;
import frc.robot.util.OpponentGuard.Opponent;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * 開到射擊點（計畫書「自動路徑（Nav2）」的分工）。
 *
 * <pre>
 * NAV_WAIT  送目標點（射擊點後方 0.2 m）到 /rio/nav/goal，等 Nav2 第一個指令（最多 0.5 s）
 * NAV       執行 /pi/nav/cmd_vel（限速、紅線防護、下半場依對手距離限速）
 *           定位避障 Pi 離線、Nav2 回報失敗、或 0.2 s 沒有新指令 → FALLBACK
 *           Nav2 回報到達、或離射擊點 0.3 m 內 → FINAL
 * FALLBACK  roboRIO 自己的直線路徑（ProfiledPIDController，只靠里程計／融合位姿）→ 0.3 m 內 → FINAL
 * FINAL     用融合後的位姿以 x、y、θ 三個 PID 收到射擊點，停穩 → DONE（之後由射擊流程 X 鎖死、瞄準）
 * </pre>
 *
 * <p>目標點每個迴圈重新向 targetSupplier 要（LED 判斷出來時第一格的車頭角會變；下半場射擊點被對手佔住時會換成備用點）。
 * 目標換了就重送給 Nav2，Nav2 重新規劃的 0.5 s 內舊目標的指令接著用，不會一換目標就掉到保底路徑。
 *
 * <p>沒有對手資料時（下半場定位避障 Pi 離線，或 Pi 在線但 /pi/opponents 停了），速度上限降到 noOpponentDataMaxSpeed：
 * OpponentGuard 拿到空的清單不會限速。
 */
public class DriveToShootingPointCommand extends Command {
  public enum Stage {
    NAV_WAIT,
    NAV,
    FALLBACK,
    FINAL,
    DONE
  }

  private static int nextGoalId = 1;

  private final Drive drive;
  private final Perception perception;
  private final Supplier<Pose2d> targetSupplier;
  private final BooleanSupplier useNav2;
  private final BooleanSupplier redLineGuard;
  private final Supplier<List<Opponent>> opponents;
  private final BooleanSupplier noOpponentData;
  private final PhaseReporter phaseReporter;

  private final ProfiledPIDController driveController =
      new ProfiledPIDController(
          fallbackDriveKp, 0.0, 0.0, new TrapezoidProfile.Constraints(fallbackMaxSpeed, fallbackMaxAccel));
  private final ProfiledPIDController thetaController =
      new ProfiledPIDController(
          fallbackThetaKp,
          0.0,
          0.0,
          new TrapezoidProfile.Constraints(fallbackMaxOmega, fallbackMaxAlpha));

  private Stage stage = Stage.DONE;
  private Pose2d target = Pose2d.kZero;
  private double fallbackHeadingRad = 0.0; // 進直線路徑時的車頭角（fallbackHoldHeading）
  private int goalId = 0;
  private int previousGoalId = 0; // 剛換目標、Nav2 還在重新規劃：舊目標的指令先接著用
  private double goalSentSec = 0.0;
  private boolean navGoalSent = false;
  private boolean navAcknowledged = false; // Pi 回報過「導航中」：之後的「到達」才算數
  private boolean usedNav2 = false;
  private double startTime = 0.0;
  private double stageStartTime = 0.0;
  private double settledSince = -1.0;
  private String fallbackReason = "";
  private boolean slowForNoOpponentData = false;

  /**
   * @param targetSupplier 射擊點（含到點時的車頭角）
   * @param useNav2 要不要用 Nav2（儀表板可以關掉，強制走保底路徑）
   * @param redLineGuard 紅線防護
   * @param opponents 要避開的對手（上半場給空的）
   * @param noOpponentData 應該要有對手資料卻沒有（下半場定位避障 Pi 離線，或在線但對手資料停了）：速度上限降低
   */
  public DriveToShootingPointCommand(
      Drive drive,
      Perception perception,
      Supplier<Pose2d> targetSupplier,
      BooleanSupplier useNav2,
      BooleanSupplier redLineGuard,
      Supplier<List<Opponent>> opponents,
      BooleanSupplier noOpponentData,
      PhaseReporter phaseReporter) {
    this.drive = drive;
    this.perception = perception;
    this.targetSupplier = targetSupplier;
    this.useNav2 = useNav2;
    this.redLineGuard = redLineGuard;
    this.opponents = opponents;
    this.noOpponentData = noOpponentData;
    this.phaseReporter = phaseReporter;
    thetaController.enableContinuousInput(-Math.PI, Math.PI);
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    double now = Timer.getTimestamp();
    startTime = now;
    target = targetSupplier.get();
    navGoalSent = false;
    previousGoalId = 0;
    usedNav2 = false;
    fallbackReason = "";
    settledSince = -1.0;
    updateSpeedLimit();
    if (useNav2.getAsBoolean() && perception.isNavPiOnline()) {
      sendGoal();
      enter(Stage.NAV_WAIT);
    } else {
      toFallback(useNav2.getAsBoolean() ? "定位避障 Pi 離線" : "儀表板關掉 Nav2", drive.getPose());
    }
  }

  @Override
  public void execute() {
    double now = Timer.getTimestamp();
    Pose2d pose = drive.getPose();

    // 目標點換了（例如改去備用點）
    Pose2d newTarget = targetSupplier.get();
    if (newTarget.getTranslation().getDistance(target.getTranslation()) > 0.05
        || Math.abs(newTarget.getRotation().minus(target.getRotation()).getRadians())
            > Units.degreesToRadians(5.0)) {
      target = newTarget;
      if (stage == Stage.NAV) {
        sendGoal();
      } else if (stage == Stage.NAV_WAIT) {
        sendGoal();
        enter(Stage.NAV_WAIT); // 重新等新目標的第一個指令
      } else if (stage == Stage.FALLBACK) {
        resetFallback(pose);
      }
    }
    double distance = pose.getTranslation().getDistance(target.getTranslation());

    // ---------- 階段切換 ----------
    switch (stage) {
      case NAV_WAIT -> {
        if (perception.getNavStatus(goalId) == NavStatus.NAVIGATING) {
          navAcknowledged = true;
        }
        if (perception.getFreshNavCommand(goalId, navCommandTimeoutSec).isPresent()) {
          enter(Stage.NAV);
          usedNav2 = true;
        } else if (!perception.isNavPiOnline()) {
          toFallback("定位避障 Pi 離線", pose);
        } else if (perception.getNavStatus(goalId) == NavStatus.FAILED) {
          toFallback("Nav2 回報失敗", pose);
        } else if (now - stageStartTime > navFirstCommandTimeoutSec) {
          toFallback("Nav2 沒送指令", pose);
        }
      }
      case NAV -> {
        NavStatus status = perception.getNavStatus(goalId);
        if (status == NavStatus.NAVIGATING) {
          navAcknowledged = true;
        }
        if (distance <= handoverDistanceMeters
            || (navAcknowledged && status == NavStatus.ARRIVED)) {
          enterFinal();
        } else if (!perception.isNavPiOnline()) {
          toFallback("定位避障 Pi 離線", pose);
        } else if (perception.getNavStatus(goalId) == NavStatus.FAILED) {
          toFallback("Nav2 回報失敗", pose);
        } else if (freshNavCommand(now).isEmpty()) {
          toFallback(
              previousGoalId != 0 ? "換目標後 Nav2 沒送新目標的指令" : "cmd_vel 超過 0.2 s 沒更新", pose);
        }
      }
      case FALLBACK -> {
        if (distance <= handoverDistanceMeters) {
          enterFinal();
        }
      }
      default -> {}
    }

    // ---------- 速度 ----------
    updateSpeedLimit();
    ChassisSpeeds fieldSpeeds = new ChassisSpeeds();
    switch (stage) {
      case NAV -> {
        Optional<NavCommand> cmd = freshNavCommand(now);
        if (cmd.isPresent()) {
          fieldSpeeds = navToField(cmd.get(), pose);
        }
      }
      case FALLBACK -> fieldSpeeds = fallbackSpeeds(pose);
      case FINAL -> {
        fieldSpeeds = finalSpeeds(pose);
        updateFinalDone(pose, now);
      }
      default -> {}
    }

    if (redLineGuard.getAsBoolean()) {
      fieldSpeeds = DriveCommands.applyRedLineGuard(fieldSpeeds, redLinePose(pose));
    }
    List<Opponent> opp = opponents.get();
    if (!opp.isEmpty()) {
      fieldSpeeds = OpponentGuard.limit(fieldSpeeds, pose.getTranslation(), opp, now);
    }
    if (slowForNoOpponentData) {
      fieldSpeeds = limitLinearSpeed(fieldSpeeds, noOpponentDataMaxSpeed);
    }

    if (stage == Stage.DONE || stage == Stage.NAV_WAIT) {
      drive.stop();
    } else {
      drive.runVelocity(ChassisSpeeds.fromFieldRelativeSpeeds(fieldSpeeds, pose.getRotation()));
    }
    if (phaseReporter != null) {
      phaseReporter.report(PhaseReporter.Phase.DRIVE, null);
    }

    Logger.recordOutput("Auto/Drive/Stage", stage);
    Logger.recordOutput("Auto/Drive/Target", target);
    Logger.recordOutput("Auto/Drive/DistanceMeters", distance);
    Logger.recordOutput("Auto/Drive/FallbackReason", fallbackReason);
    Logger.recordOutput("Auto/Drive/UsedNav2", usedNav2);
    Logger.recordOutput("Auto/Drive/SlowNoOpponentData", slowForNoOpponentData);
  }

  /** 看不到對手時降低速度上限；直線路徑的速度曲線也跟著改，不然曲線會一直跑在車子前面。 */
  private void updateSpeedLimit() {
    boolean slow = noOpponentData.getAsBoolean();
    if (slow != slowForNoOpponentData) {
      slowForNoOpponentData = slow;
      driveController.setConstraints(
          new TrapezoidProfile.Constraints(
              slow ? noOpponentDataMaxSpeed : fallbackMaxSpeed, fallbackMaxAccel));
      if (slow) {
        String why =
            perception.isNavPiOnline() ? "定位避障 Pi 在線但 /pi/opponents 超過 0.5 s 沒更新" : "定位避障 Pi 離線";
        Logger.recordOutput(
            "Auto/Warning",
            String.format("下半場沒有對手資料（%s）：速度上限降到 %.1f m/s", why, noOpponentDataMaxSpeed));
      }
    }
  }

  /**
   * Nav2 給目前目標的指令。剛換目標（例如 LED 判斷出來、車頭角變了）時 Nav2 要重新規劃，這段期間（最多
   * navFirstCommandTimeoutSec）舊目標的指令先接著用，車子才不會急停、也不會一換目標就掉到保底路徑。
   */
  private Optional<NavCommand> freshNavCommand(double now) {
    Optional<NavCommand> cmd = perception.getFreshNavCommand(goalId, navCommandTimeoutSec);
    if (cmd.isPresent()) {
      previousGoalId = 0;
      return cmd;
    }
    if (previousGoalId != 0 && now - goalSentSec <= navFirstCommandTimeoutSec) {
      return perception.getFreshNavCommand(previousGoalId, navCommandTimeoutSec);
    }
    return Optional.empty();
  }

  /**
   * 紅線防護用的位姿：融合位姿和純里程計取 x 比較大（比較靠近紅線）的那個。LiDAR 地圖往後偏時，融合位姿會以為離紅線還很遠，
   * 模擬裡地圖偏 10 cm 車框前緣就開到離紅線 4 cm；開賽後只開 5 m，純里程計的誤差小，拿來多一道保險。
   */
  private Pose2d redLinePose(Pose2d fused) {
    Pose2d odometry = drive.getOdometryOnlyPose();
    return odometry.getX() > fused.getX()
        ? new Pose2d(odometry.getX(), fused.getY(), fused.getRotation())
        : fused;
  }

  /** 平移速度超過上限就等比例縮小（不動旋轉）。 */
  private static ChassisSpeeds limitLinearSpeed(ChassisSpeeds speeds, double maxSpeed) {
    double speed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    if (speed <= maxSpeed || speed < 1e-9) {
      return speeds;
    }
    double k = maxSpeed / speed;
    return new ChassisSpeeds(
        speeds.vxMetersPerSecond * k, speeds.vyMetersPerSecond * k, speeds.omegaRadiansPerSecond);
  }

  /** Nav2 的指令是車身座標，換成場地座標並限速。 */
  private ChassisSpeeds navToField(NavCommand cmd, Pose2d pose) {
    Translation2d v = new Translation2d(cmd.vx(), cmd.vy()).rotateBy(pose.getRotation());
    double speed = v.getNorm();
    if (speed > navMaxLinearSpeed) {
      v = v.times(navMaxLinearSpeed / speed);
    }
    double omega = MathUtil.clamp(cmd.omega(), -navMaxAngularSpeed, navMaxAngularSpeed);
    return new ChassisSpeeds(v.getX(), v.getY(), omega);
  }

  /** 保底直線路徑：沿著「車 → 目標」的直線，用梯形速度曲線開過去。 */
  private ChassisSpeeds fallbackSpeeds(Pose2d pose) {
    Translation2d toTarget = target.getTranslation().minus(pose.getTranslation());
    double distance = toTarget.getNorm();
    double pid = driveController.calculate(distance, 0.0);
    double distanceRate = pid + driveController.getSetpoint().velocity; // 距離的變化率（負的 = 靠近）
    Translation2d direction = distance > 1e-6 ? toTarget.div(distance) : Translation2d.kZero;
    Translation2d v = direction.times(-distanceRate);
    // 車頭維持進直線路徑時的角度（fallbackHoldHeading），到 FINAL 才轉：邊開快邊轉輪子會刮地，里程計失準
    double headingGoal =
        fallbackHoldHeading ? fallbackHeadingRad : target.getRotation().getRadians();
    double omega =
        thetaController.calculate(pose.getRotation().getRadians(), headingGoal)
            + thetaController.getSetpoint().velocity;
    return new ChassisSpeeds(v.getX(), v.getY(), omega);
  }

  /** 最後一段：x、y、θ 三個 P 控制，限速。 */
  private ChassisSpeeds finalSpeeds(Pose2d pose) {
    double vx = finalKp * (target.getX() - pose.getX());
    double vy = finalKp * (target.getY() - pose.getY());
    double speed = Math.hypot(vx, vy);
    if (speed > finalMaxSpeed) {
      vx *= finalMaxSpeed / speed;
      vy *= finalMaxSpeed / speed;
    }
    double angleError = MathUtil.angleModulus(target.getRotation().minus(pose.getRotation()).getRadians());
    double omega = MathUtil.clamp(finalThetaKp * angleError, -finalMaxOmega, finalMaxOmega);
    return new ChassisSpeeds(vx, vy, omega);
  }

  private void updateFinalDone(Pose2d pose, double now) {
    double posError = pose.getTranslation().getDistance(target.getTranslation());
    double angleError = Math.abs(target.getRotation().minus(pose.getRotation()).getRadians());
    boolean atTarget =
        posError < finalPositionToleranceMeters
            && angleError < finalAngleToleranceRad
            && drive.getLinearSpeedMetersPerSec() < finalSettledSpeed;
    if (!atTarget) {
      settledSince = -1.0;
    } else if (settledSince < 0.0) {
      settledSince = now;
    }
    if (settledSince >= 0.0 && now - settledSince >= finalSettleSec) {
      enter(Stage.DONE);
    } else if (now - stageStartTime > finalTimeoutSec) {
      Logger.recordOutput(
          "Auto/Warning", String.format("最後一段定位逾時（差 %.0f mm），直接開始射", posError * 1000.0));
      enter(Stage.DONE);
    }
  }

  private void sendGoal() {
    if (navGoalSent) {
      perception.cancelNavGoal(goalId);
      previousGoalId = goalId;
    }
    goalId = nextGoalId++;
    goalSentSec = Timer.getTimestamp();
    navAcknowledged = false;
    Pose2d navGoal =
        new Pose2d(
            target.getX() - navGoalSetbackMeters, target.getY(), target.getRotation());
    perception.publishNavGoal(goalId, navGoal);
    navGoalSent = true;
  }

  private void toFallback(String reason, Pose2d pose) {
    fallbackReason = reason;
    Logger.recordOutput("Auto/Warning", "改走保底直線路徑：" + reason);
    if (navGoalSent) {
      perception.cancelNavGoal(goalId);
      navGoalSent = false;
    }
    resetFallback(pose);
    enter(Stage.FALLBACK);
  }

  private void resetFallback(Pose2d pose) {
    Translation2d toTarget = target.getTranslation().minus(pose.getTranslation());
    double distance = toTarget.getNorm();
    Translation2d direction = distance > 1e-6 ? toTarget.div(distance) : Translation2d.kZero;
    ChassisSpeeds v = drive.getFieldVelocity();
    double towardTarget = v.vxMetersPerSecond * direction.getX() + v.vyMetersPerSecond * direction.getY();
    driveController.reset(distance, -towardTarget);
    thetaController.reset(pose.getRotation().getRadians(), drive.getYawRateRadPerSec());
    fallbackHeadingRad = pose.getRotation().getRadians();
  }

  private void enterFinal() {
    if (navGoalSent) {
      perception.cancelNavGoal(goalId);
      navGoalSent = false;
    }
    settledSince = -1.0;
    enter(Stage.FINAL);
  }

  private void enter(Stage newStage) {
    stage = newStage;
    stageStartTime = Timer.getTimestamp();
  }

  @Override
  public boolean isFinished() {
    return stage == Stage.DONE || Timer.getTimestamp() - startTime > driveTimeoutSec;
  }

  @Override
  public void end(boolean interrupted) {
    if (navGoalSent) {
      perception.cancelNavGoal(goalId);
      navGoalSent = false;
    }
    if (stage != Stage.DONE && !interrupted) {
      Logger.recordOutput("Auto/Warning", "開到射擊點逾時，從目前位置開始射");
    }
    drive.stop();
    Logger.recordOutput("Auto/Drive/Stage", Stage.DONE);
  }

  /** 離射擊點還有多遠（預轉用）。 */
  public double getRemainingDistance() {
    return drive.getPose().getTranslation().getDistance(target.getTranslation());
  }

  public Stage getStage() {
    return stage;
  }

  public boolean usedNav2() {
    return usedNav2;
  }

  public String getFallbackReason() {
    return fallbackReason;
  }
}
