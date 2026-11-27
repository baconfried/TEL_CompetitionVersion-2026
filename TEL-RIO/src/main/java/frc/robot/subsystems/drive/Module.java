// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import static frc.robot.subsystems.drive.DriveConstants.*;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import org.littletonrobotics.junction.Logger;

public class Module {
  private final ModuleIO io;
  private final ModuleIOInputsAutoLogged inputs = new ModuleIOInputsAutoLogged();
  private final int index;

  private final Alert driveDisconnectedAlert;
  private final Alert turnDisconnectedAlert;
  private final Alert turnEncoderDisconnectedAlert;
  private final Alert turnEncoderResyncAlert;
  private final Alert turnEncoderRatioAlert;
  private SwerveModulePosition[] odometryPositions = new SwerveModulePosition[] {};

  public Module(ModuleIO io, int index) {
    this.io = io;
    this.index = index;
    driveDisconnectedAlert =
        new Alert(
            "Disconnected drive motor on module " + Integer.toString(index) + ".",
            AlertType.kError);
    turnDisconnectedAlert =
        new Alert(
            "Disconnected turn motor on module " + Integer.toString(index) + ".", AlertType.kError);
    turnEncoderDisconnectedAlert =
        new Alert("模組 " + index + " 的 CANcoder 斷線：轉向角度可能不對。", AlertType.kError);
    turnEncoderResyncAlert =
        new Alert(
            "模組 "
                + index
                + " 的轉向一直要重新對齊 CANcoder：檢查 turnMotorReduction、turnInverted、CANcoder 方向，或齒輪是否打滑。",
            AlertType.kWarning);
    turnEncoderRatioAlert = new Alert("", AlertType.kError);
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Drive/Module" + Integer.toString(index), inputs);

    // Calculate positions for odometry
    int sampleCount = inputs.odometryTimestamps.length; // All signals are sampled together
    odometryPositions = new SwerveModulePosition[sampleCount];
    for (int i = 0; i < sampleCount; i++) {
      double positionMeters = inputs.odometryDrivePositionsRad[i] * wheelRadiusMeters;
      Rotation2d angle = inputs.odometryTurnPositions[i];
      odometryPositions[i] = new SwerveModulePosition(positionMeters, angle);
    }

    // Update alerts
    driveDisconnectedAlert.set(!inputs.driveConnected);
    turnDisconnectedAlert.set(!inputs.turnConnected);
    turnEncoderDisconnectedAlert.set(!inputs.turnEncoderConnected);
    // 開機對齊 1 次、轉向 SPARK 重開時再 1 次都正常；一直增加代表減速比或方向設錯
    turnEncoderResyncAlert.set(inputs.turnEncoderResyncCount > 3);
    // CANcoder ÷ 馬達編碼器的轉動量比值（正常 ≈ 1）：負的 = 方向相反，偏離 1 = 減速比不對
    double ratio = inputs.turnEncoderRatio;
    boolean ratioBad =
        inputs.turnResyncDisabled || (ratio != 0.0 && Math.abs(ratio - 1.0) > turnRatioWarnTolerance);
    if (ratioBad) {
      turnEncoderRatioAlert.setText(
          String.format(
              "模組 %d 轉向馬達編碼器和 CANcoder 轉的量對不上（CANcoder／馬達 = %.2f，應該是 1）：%s%s",
              index,
              ratio,
              ratio < 0.0
                  ? "方向相反，檢查 turnInverted[" + index + "]、turnCancoderClockwisePositive[" + index + "]。"
                  : "減速比 turnMotorReduction 大概要除以這個比值（實際減速比 ≈ turnMotorReduction ÷ 比值）。",
              inputs.turnResyncDisabled ? "已停用靜止時的重新對齊。" : ""));
    }
    turnEncoderRatioAlert.set(ratioBad);
  }

  /** Runs the module with the specified setpoint state. Mutates the state to optimize it. */
  public void runSetpoint(SwerveModuleState state) {
    // Optimize velocity setpoint
    state.optimize(getAngle());
    state.cosineScale(inputs.turnPosition);

    // Apply setpoints
    io.setDriveVelocity(state.speedMetersPerSecond / wheelRadiusMeters);
    io.setTurnPosition(state.angle);
  }

  /** Runs the module with the specified output while controlling to zero degrees. */
  public void runCharacterization(double output) {
    io.setDriveOpenLoop(output);
    io.setTurnPosition(Rotation2d.kZero);
  }

  /** 即時改驅動增益（調參模式用）。 */
  public void setDriveGains(double kP, double kD, double kS, double kV) {
    io.setDriveGains(kP, kD, kS, kV);
  }

  /** 即時改轉向增益（調參模式用）。 */
  public void setTurnGains(double kP, double kD) {
    io.setTurnGains(kP, kD);
  }

  /** Disables all outputs to motors. */
  public void stop() {
    io.setDriveOpenLoop(0.0);
    io.setTurnOpenLoop(0.0);
  }

  /** Returns the current turn angle of the module. */
  public Rotation2d getAngle() {
    return inputs.turnPosition;
  }

  /** Returns the current drive position of the module in meters. */
  public double getPositionMeters() {
    return inputs.drivePositionRad * wheelRadiusMeters;
  }

  /** Returns the current drive velocity of the module in meters per second. */
  public double getVelocityMetersPerSec() {
    return inputs.driveVelocityRadPerSec * wheelRadiusMeters;
  }

  /** Returns the module position (turn angle and drive position). */
  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(getPositionMeters(), getAngle());
  }

  /** Returns the module state (turn angle and drive velocity). */
  public SwerveModuleState getState() {
    return new SwerveModuleState(getVelocityMetersPerSec(), getAngle());
  }

  /** Returns the module positions received this cycle. */
  public SwerveModulePosition[] getOdometryPositions() {
    return odometryPositions;
  }

  /** Returns the timestamps of the samples received this cycle. */
  public double[] getOdometryTimestamps() {
    return inputs.odometryTimestamps;
  }

  /** Returns the module position in radians. */
  public double getWheelRadiusCharacterizationPosition() {
    return inputs.drivePositionRad;
  }

  /** Returns the module velocity in rad/sec. */
  public double getFFCharacterizationVelocity() {
    return inputs.driveVelocityRadPerSec;
  }
}
