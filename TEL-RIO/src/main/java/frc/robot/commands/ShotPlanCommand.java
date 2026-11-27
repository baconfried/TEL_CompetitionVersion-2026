package frc.robot.commands;

import static frc.robot.auto.AutoConstants.*;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.auto.PhaseReporter;
import frc.robot.auto.ShotPlanner;
import frc.robot.auto.ShotPlanner.Step;
import frc.robot.commands.AimAndShootCommand.Result;
import frc.robot.shooting.ShotBook;
import frc.robot.shooting.ShotCalculator;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.util.AimHeadingTracker;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

/**
 * 照射擊計畫一步一步射（每一步是一個 {@link AimAndShootCommand#forAuto}）。
 *
 * <ul>
 *   <li>射完指定顆數或這一格滿了 → 下一步。
 *   <li>瞄準重試後還是沒到位（AIM_TIMEOUT）→ 跳過這格（計畫書：2 s 還沒到 → 重試一次，再不行跳過這格）。
 *   <li>沒球（EMPTY）、連續卡球（JAMMED）→ 停止射擊（61 秒後改遙控或用救援卡）。
 *   <li>仰角零點遺失（PIVOT_NOT_HOMED）→ 等自動重新歸零（最多 4 s）再重射這一步。
 *   <li>計畫做完還有球（有格子被跳過）→ 把剩下的球填進還沒滿的格子，只補一次。
 * </ul>
 */
public class ShotPlanCommand extends Command {
  private final Drive drive;
  private final Shooter shooter;
  private final Feeder feeder;
  private final ShotCalculator calculator;
  private final ShotBook shotBook;
  private final AimHeadingTracker aimTracker;
  private final PhaseReporter phaseReporter;
  private final List<Step> initialPlan;
  private final Supplier<List<Step>> fillPlan;

  private final List<Step> steps = new ArrayList<>();
  private int index = 0;
  private AimAndShootCommand current = null;
  private Result lastResult = Result.NONE;
  private boolean filled = false;
  private boolean done = false;
  private double waitingForHomingSince = -1.0;
  private String stopReason = "";
  private int skipped = 0;

  public ShotPlanCommand(
      Drive drive,
      Shooter shooter,
      Feeder feeder,
      ShotCalculator calculator,
      ShotBook shotBook,
      AimHeadingTracker aimTracker,
      PhaseReporter phaseReporter,
      List<Step> plan,
      Supplier<List<Step>> fillPlan) {
    this.drive = drive;
    this.shooter = shooter;
    this.feeder = feeder;
    this.calculator = calculator;
    this.shotBook = shotBook;
    this.aimTracker = aimTracker;
    this.phaseReporter = phaseReporter;
    this.initialPlan = List.copyOf(plan);
    this.fillPlan = fillPlan;
    addRequirements(drive, shooter, feeder);
  }

  @Override
  public void initialize() {
    steps.clear();
    steps.addAll(initialPlan);
    index = 0;
    filled = false;
    done = false;
    stopReason = "";
    skipped = 0;
    waitingForHomingSince = -1.0;
    Logger.recordOutput("Auto/Plan", ShotPlanner.describe(steps));
    startStep();
  }

  @Override
  public void execute() {
    if (done) {
      drive.stopWithX();
      return;
    }
    if (waitingForHomingSince >= 0.0) {
      drive.stopWithX();
      if (phaseReporter != null) {
        phaseReporter.report(PhaseReporter.Phase.AIM, steps.get(index).target());
      }
      if (shooter.isPivotHomed()) {
        waitingForHomingSince = -1.0;
        startStep();
      } else if (Timer.getTimestamp() - waitingForHomingSince > pivotHomingWaitSec) {
        stop("仰角歸零失敗，停止射擊");
      }
      return;
    }
    if (current == null) {
      return;
    }
    current.execute();
    if (current.isFinished()) {
      current.end(false);
      current = null;
      handleResult(lastResult);
    }
  }

  private void handleResult(Result result) {
    Step step = steps.get(index);
    Logger.recordOutput("Auto/LastStepResult", step + " → " + result);
    switch (result) {
      case COUNT_DONE, CELL_FULL, SINGLE_DONE -> nextStep();
      case AIM_TIMEOUT -> {
        skipped++;
        Logger.recordOutput("Auto/Warning", "跳過 " + step.target().label() + "（瞄準逾時）");
        nextStep();
      }
      case EMPTY -> stop("沒球了");
      case JAMMED -> stop("連續卡球，停止放球");
      case PIVOT_NOT_HOMED -> waitingForHomingSince = Timer.getTimestamp();
      default -> nextStep();
    }
  }

  private void nextStep() {
    index++;
    startStep();
  }

  /** 從 index 開始找下一個還要射的步驟並開始。 */
  private void startStep() {
    while (true) {
      if (shotBook.getRemainingBalls() <= 0) {
        stop("球射完了");
        return;
      }
      if (index >= steps.size()) {
        if (!filled) {
          filled = true;
          List<Step> extra = fillPlan.get();
          if (!extra.isEmpty()) {
            Logger.recordOutput("Auto/Warning", "計畫做完還有球：補射 " + ShotPlanner.totalBalls(extra) + " 顆");
            steps.addAll(extra);
            Logger.recordOutput("Auto/Plan", ShotPlanner.describe(steps));
            continue;
          }
        }
        stop("計畫完成");
        return;
      }
      Step step = steps.get(index);
      int room = shotBook.getHalf().maxBalls(step.target()) - shotBook.getShots(step.target());
      int count = Math.min(step.count(), Math.min(room, shotBook.getRemainingBalls()));
      if (count <= 0) {
        index++;
        continue;
      }
      lastResult = Result.NONE;
      current =
          AimAndShootCommand.forAuto(
              drive,
              shooter,
              feeder,
              calculator,
              step.target(),
              count,
              shotBook,
              drive::isPoseValid,
              aimTracker,
              phaseReporter,
              r -> lastResult = r);
      current.initialize();
      Logger.recordOutput("Auto/StepIndex", index);
      Logger.recordOutput("Auto/Step", step.target().label() + " ×" + count);
      return;
    }
  }

  private void stop(String reason) {
    stopReason = reason;
    done = true;
    current = null;
    Logger.recordOutput("Auto/PlanStopReason", reason);
  }

  @Override
  public boolean isFinished() {
    return done;
  }

  @Override
  public void end(boolean interrupted) {
    if (current != null) {
      current.end(true);
      current = null;
    }
    if (interrupted && stopReason.isEmpty()) {
      Logger.recordOutput("Auto/PlanStopReason", "被中斷（換手動或 disable）");
    }
  }

  public String getStopReason() {
    return stopReason;
  }

  public int getSkippedCount() {
    return skipped;
  }
}
