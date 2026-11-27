package frc.robot.shooting;

import static frc.robot.subsystems.shooter.ShooterConstants.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import frc.robot.FieldConstants;
import java.util.EnumMap;
import java.util.Map;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * 由目前位姿算出射擊參數（計畫書「轉車瞄準流程」第 1 步與「仰角」一節）：
 *
 * <ul>
 *   <li>車頭角：θ = atan2(目標洞 − 車中心)，發射口不在中心線上時再補 asin(偏移／距離)。洞的位置有算板子往後仰（{@link
 *       FieldConstants#holeTarget}）。
 *   <li>仰角：依目標排查「水平距離 → 仰角」內插表（距離量到板子底邊那條線，表是照這個定義建的）。
 *   <li>每格一組「車頭修正、仰角修正、轉速」放在 NT（/Tuning/Targets/...），到駁二現場可以即時調。 調好的值記得抄回程式，NT 上的值重開機就不見了。
 *   <li>校正模式（/Tuning/Calibration/Enabled = true）：仰角與轉速改用 NT 上手動輸入的值，用來建仰角表。
 * </ul>
 */
public class ShotCalculator {
  /**
   * 九宮格（40 cm）車頭到位門檻：1.5°（3 m 外左右容許 ±16.5 cm ≈ 3.2°，取一半）。11/18 從 0.5° 放寬：實車車頭穩不到 0.5° 內，
   * 一直在「轉車頭」和「X 鎖死」之間切換，每次切換四個輪子都要轉 90°，看起來像輪子原地打轉。
   */
  public static final double gridHeadingToleranceRad = Units.degreesToRadians(1.5);

  /** TEL 洞（20 cm）車頭到位門檻：0.6°（±6.5 cm ≈ 1.2°，取一半）。11/18 從 0.3° 放寬，原因同上。 */
  public static final double telHeadingToleranceRad = Units.degreesToRadians(0.5);

  /**
   * TEL 洞車頭到位門檻（度），NT 的 /Tuning/Shoot/TelHeadingToleranceDeg 可以現場調（11/21 加）。11/21 3:15 實射：TEL
   * 放球時車頭誤差 0.2–0.9°（換算到洞 1–5 cm），約 75% 進。收緊前先看輪子會不會又在轉車頭和 X 鎖死之間一直切換。
   */
  // 11/21 實車用 0.5°（配合瞄準最小轉速 8°/s、TEL 不轉 X 字）
  private final LoggedNetworkNumber telHeadingToleranceDeg =
      new LoggedNetworkNumber("/Tuning/Shoot/TelHeadingToleranceDeg", 0.5);

  /**
   * 一次射擊需要的所有參數。
   *
   * @param flywheelToleranceFraction 放球時飛輪轉速要在目標的這個比例內（TEL 洞比較緊）
   */
  public record ShotParameters(
      ShotTarget target,
      Rotation2d robotHeading,
      double distanceMeters,
      double pivotAngleRad,
      double flywheelRpm,
      double headingToleranceRad,
      double flywheelToleranceFraction) {}

  private static class TargetTuning {
    final LoggedNetworkNumber headingTrimDeg;
    final LoggedNetworkNumber pivotTrimDeg;
    final LoggedNetworkNumber flywheelRpm;

    TargetTuning(ShotTarget target) {
      String prefix = "/Tuning/Targets/" + target.name() + "/";
      headingTrimDeg = new LoggedNetworkNumber(prefix + "HeadingTrimDeg", 0.0);
      pivotTrimDeg = new LoggedNetworkNumber(prefix + "PivotTrimDeg", 0.0);
      flywheelRpm = new LoggedNetworkNumber(prefix + "FlywheelRpm", shootRpmFor(target.row, target.column));
    }
  }

  private final Map<ShotTarget, TargetTuning> tuning = new EnumMap<>(ShotTarget.class);
  private final LoggedNetworkBoolean calibrationEnabled =
      new LoggedNetworkBoolean("/Tuning/Calibration/Enabled", false);
  private final LoggedNetworkNumber calibrationPivotDeg =
      new LoggedNetworkNumber("/Tuning/Calibration/PivotDeg", 30.0);
  private final LoggedNetworkNumber calibrationRpm =
      new LoggedNetworkNumber("/Tuning/Calibration/FlywheelRpm", flywheelShootRpm);

  public ShotCalculator() {
    for (ShotTarget target : ShotTarget.values()) {
      tuning.put(target, new TargetTuning(target));
    }
  }

  /** 依車子目前位姿算出對某個目標的射擊參數。 */
  public ShotParameters calculate(Pose2d robotPose, ShotTarget target) {
    // 仰角表的距離：到板子底邊那條線（仰角表的定義，實射校正也照這個量）
    double distance =
        FieldConstants.columnTarget(target.column).getDistance(robotPose.getTranslation());
    // 車頭角：瞄洞真正的位置（板子往後仰，越高的洞越後面）
    Translation2d toHole = FieldConstants.holeTarget(target).minus(robotPose.getTranslation());
    double holeDistance = toHole.getNorm();
    double bearing = Math.atan2(toHole.getY(), toHole.getX());

    // 發射口在車中心左邊 d：要讓「發射口那條平行線」通過目標，車頭要往右轉 asin(d / D)
    double offsetCorrection = 0.0;
    if (holeDistance > Math.abs(shooterOffsetYMeters) + 0.01) {
      offsetCorrection = Math.asin(shooterOffsetYMeters / holeDistance);
    }

    TargetTuning t = tuning.get(target);
    Rotation2d heading =
        new Rotation2d(
            bearing - offsetCorrection + Units.degreesToRadians(t.headingTrimDeg.get()));

    double pivotAngle =
        lookupPivotAngleRad(target.row, distance) + Units.degreesToRadians(t.pivotTrimDeg.get());
    double rpm = t.flywheelRpm.get();
    if (calibrationEnabled.get()) {
      pivotAngle = Units.degreesToRadians(calibrationPivotDeg.get());
      rpm = calibrationRpm.get();
    }

    return new ShotParameters(
        target,
        heading,
        distance,
        pivotAngle,
        rpm,
        target.isTel()
            ? Units.degreesToRadians(Math.max(telHeadingToleranceDeg.get(), 0.1))
            : gridHeadingToleranceRad,
        target.isTel() ? flywheelReadyToleranceTel : flywheelReadyTolerance);
  }

  public boolean isCalibrationMode() {
    return calibrationEnabled.get();
  }
}
