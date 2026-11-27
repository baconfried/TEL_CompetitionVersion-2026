// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.
//
// 改自 AdvantageKit Spark Swerve 範本（v26）：
// - 拿掉紅藍聯盟翻轉（TEL 場地只有一個方向，操作手永遠在操作區看九宮格板）
// - 手動駕駛加上慢速模式、車身座標模式、紅線防護

package frc.robot.commands;

import static frc.robot.subsystems.drive.DriveConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.FieldConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.util.OpponentGuard;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.LinkedList;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class DriveCommands {
  private static final double DEADBAND = 0.1;
  private static final double FF_START_DELAY = 2.0; // 秒
  private static final double FF_RAMP_RATE = 0.1; // V/s
  private static final double WHEEL_RADIUS_MAX_VELOCITY = 0.25; // rad/s
  private static final double WHEEL_RADIUS_RAMP_RATE = 0.05; // rad/s²

  /** 紅線防護：車框最前緣離紅線還有多遠就要能停下來 (m)。 */
  private static final double RED_LINE_MARGIN = 0.05;

  /** 紅線防護：假設的煞車減速度 (m/s²)，越小越早開始減速。 */
  private static final double RED_LINE_DECEL = 3.0;

  private DriveCommands() {}

  /** 搖桿 → 平移方向與大小（含死區、平方曲線讓小推量更細）。 */
  private static Translation2d getLinearVelocityFromJoysticks(double x, double y) {
    double linearMagnitude = MathUtil.applyDeadband(Math.hypot(x, y), DEADBAND);
    Rotation2d linearDirection = new Rotation2d(Math.atan2(y, x));
    linearMagnitude = linearMagnitude * linearMagnitude;
    return new Pose2d(Translation2d.kZero, linearDirection)
        .transformBy(new Transform2d(linearMagnitude, 0.0, Rotation2d.kZero))
        .getTranslation();
  }

  /**
   * 手動駕駛（預設指令）。
   *
   * @param xSupplier 往九宮格板方向（+x）的推量，-1 ~ 1
   * @param ySupplier 往左（+y）的推量，-1 ~ 1
   * @param omegaSupplier 逆時針旋轉的推量，-1 ~ 1
   * @param slowMode true 時速度乘上 {@link DriveConstants#teleopSlowModeScale}
   * @param robotRelative true 時用車身座標（推前就是車頭方向），false 時用場地座標
   * @param redLineGuard true 時靠近紅線會自動限制往前的速度
   * @param opponents 下半場要依距離限速的對手（沒有就給空的）
   */
  public static Command teleopDrive(
      Drive drive,
      DoubleSupplier xSupplier,
      DoubleSupplier ySupplier,
      DoubleSupplier omegaSupplier,
      BooleanSupplier slowMode,
      BooleanSupplier robotRelative,
      BooleanSupplier redLineGuard,
      Supplier<List<OpponentGuard.Opponent>> opponents) {
    return Commands.run(
        () -> {
          double scale = slowMode.getAsBoolean() ? teleopSlowModeScale : 1.0;

          Translation2d linearVelocity =
              getLinearVelocityFromJoysticks(xSupplier.getAsDouble(), ySupplier.getAsDouble());
          double omega = MathUtil.applyDeadband(omegaSupplier.getAsDouble(), DEADBAND);
          omega = Math.copySign(omega * omega, omega);

          double vx = linearVelocity.getX() * teleopMaxLinearSpeed * scale;
          double vy = linearVelocity.getY() * teleopMaxLinearSpeed * scale;
          double w = omega * teleopMaxAngularSpeed * scale;

          Rotation2d heading = drive.getRotation();
          ChassisSpeeds fieldSpeeds =
              robotRelative.getAsBoolean()
                  ? ChassisSpeeds.fromRobotRelativeSpeeds(new ChassisSpeeds(vx, vy, w), heading)
                  : new ChassisSpeeds(vx, vy, w);

          if (redLineGuard.getAsBoolean()) {
            fieldSpeeds = applyRedLineGuard(fieldSpeeds, drive.getPose());
          }
          // 下半場靠近對手時依距離限速（避免被判快速衝撞）；對手位置從 Pi 的擷取時間補到現在
          List<OpponentGuard.Opponent> opp = opponents.get();
          if (!opp.isEmpty()) {
            fieldSpeeds =
                OpponentGuard.limit(
                    fieldSpeeds, drive.getPose().getTranslation(), opp, Timer.getTimestamp());
          }

          drive.runVelocity(ChassisSpeeds.fromFieldRelativeSpeeds(fieldSpeeds, heading));
        },
        drive);
  }

  /**
   * 紅線防護：依車框最前緣到紅線的距離，限制場地座標 +x 方向的速度，讓車子來得及在紅線前停下（越線會被判黃牌）。 只限制往紅線的方向，往後退、橫移都不受影響。
   */
  public static ChassisSpeeds applyRedLineGuard(ChassisSpeeds fieldSpeeds, Pose2d pose) {
    double theta = pose.getRotation().getRadians();
    // 車子轉了角度之後，最前面的那個角往前凸出多少
    double frontExtent =
        halfFrameLength * Math.abs(Math.cos(theta)) + halfFrameWidth * Math.abs(Math.sin(theta));
    double distance = FieldConstants.redLineX - RED_LINE_MARGIN - (pose.getX() + frontExtent);
    double maxVx = distance > 0.0 ? Math.sqrt(2.0 * RED_LINE_DECEL * distance) : 0.0;
    boolean limited = fieldSpeeds.vxMetersPerSecond > maxVx;
    Logger.recordOutput("Drive/RedLineGuard/DistanceMeters", distance);
    Logger.recordOutput("Drive/RedLineGuard/Limiting", limited);
    if (!limited) {
      return fieldSpeeds;
    }
    return new ChassisSpeeds(
        maxVx, fieldSpeeds.vyMetersPerSecond, fieldSpeeds.omegaRadiansPerSecond);
  }

  /**
   * 量測驅動馬達的前饋常數 kS、kV（auto 選單裡選，結果印在 Driver Station 的 console）。
   *
   * <p>這個指令只能在電壓控制模式下使用。
   */
  public static Command feedforwardCharacterization(Drive drive) {
    List<Double> velocitySamples = new LinkedList<>();
    List<Double> voltageSamples = new LinkedList<>();
    Timer timer = new Timer();

    return Commands.sequence(
        Commands.runOnce(
            () -> {
              velocitySamples.clear();
              voltageSamples.clear();
            }),
        Commands.run(
                () -> {
                  drive.runCharacterization(0.0);
                },
                drive)
            .withTimeout(FF_START_DELAY),
        Commands.runOnce(timer::restart),
        Commands.run(
                () -> {
                  double voltage = timer.get() * FF_RAMP_RATE;
                  drive.runCharacterization(voltage);
                  velocitySamples.add(drive.getFFCharacterizationVelocity());
                  voltageSamples.add(voltage);
                },
                drive)
            .finallyDo(
                () -> {
                  int n = velocitySamples.size();
                  double sumX = 0.0;
                  double sumY = 0.0;
                  double sumXY = 0.0;
                  double sumX2 = 0.0;
                  for (int i = 0; i < n; i++) {
                    sumX += velocitySamples.get(i);
                    sumY += voltageSamples.get(i);
                    sumXY += velocitySamples.get(i) * voltageSamples.get(i);
                    sumX2 += velocitySamples.get(i) * velocitySamples.get(i);
                  }
                  double kS = (sumY * sumX2 - sumX * sumXY) / (n * sumX2 - sumX * sumX);
                  double kV = (n * sumXY - sumX * sumY) / (n * sumX2 - sumX * sumX);

                  NumberFormat formatter = new DecimalFormat("#0.00000");
                  System.out.println("********** Drive FF Characterization Results **********");
                  System.out.println("\tkS: " + formatter.format(kS));
                  System.out.println("\tkV: " + formatter.format(kV));
                }));
  }

  /** 原地轉圈量測輪子半徑（auto 選單裡選，結果印在 console）。 */
  public static Command wheelRadiusCharacterization(Drive drive) {
    SlewRateLimiter limiter = new SlewRateLimiter(WHEEL_RADIUS_RAMP_RATE);
    WheelRadiusCharacterizationState state = new WheelRadiusCharacterizationState();

    return Commands.parallel(
        Commands.sequence(
            Commands.runOnce(
                () -> {
                  limiter.reset(0.0);
                }),
            Commands.run(
                () -> {
                  double speed = limiter.calculate(WHEEL_RADIUS_MAX_VELOCITY);
                  drive.runVelocity(new ChassisSpeeds(0.0, 0.0, speed));
                },
                drive)),
        Commands.sequence(
            Commands.waitSeconds(1.0),
            Commands.runOnce(
                () -> {
                  state.positions = drive.getWheelRadiusCharacterizationPositions();
                  state.lastAngle = drive.getRotation();
                  state.gyroDelta = 0.0;
                }),
            Commands.run(
                    () -> {
                      var rotation = drive.getRotation();
                      state.gyroDelta += Math.abs(rotation.minus(state.lastAngle).getRadians());
                      state.lastAngle = rotation;
                    })
                .finallyDo(
                    () -> {
                      double[] positions = drive.getWheelRadiusCharacterizationPositions();
                      double wheelDelta = 0.0;
                      for (int i = 0; i < 4; i++) {
                        wheelDelta += Math.abs(positions[i] - state.positions[i]) / 4.0;
                      }
                      double wheelRadius =
                          (state.gyroDelta * DriveConstants.driveBaseRadius) / wheelDelta;

                      NumberFormat formatter = new DecimalFormat("#0.000");
                      System.out.println(
                          "********** Wheel Radius Characterization Results **********");
                      System.out.println(
                          "\tWheel Delta: " + formatter.format(wheelDelta) + " radians");
                      System.out.println(
                          "\tGyro Delta: " + formatter.format(state.gyroDelta) + " radians");
                      System.out.println(
                          "\tWheel Radius: "
                              + formatter.format(wheelRadius)
                              + " meters, "
                              + formatter.format(Units.metersToInches(wheelRadius))
                              + " inches");
                    })));
  }

  private static class WheelRadiusCharacterizationState {
    double[] positions = new double[4];
    Rotation2d lastAngle = Rotation2d.kZero;
    double gyroDelta = 0.0;
  }
}
