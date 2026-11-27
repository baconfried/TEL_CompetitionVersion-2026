// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

public interface ModuleIO {
  @AutoLog
  public static class ModuleIOInputs {
    public boolean driveConnected = false;
    public double drivePositionRad = 0.0;
    public double driveVelocityRadPerSec = 0.0;
    public double driveAppliedVolts = 0.0;
    public double driveCurrentAmps = 0.0;

    public boolean turnConnected = false;
    public Rotation2d turnPosition = Rotation2d.kZero; // 轉向馬達編碼器（已用 CANcoder 校正）
    public double turnVelocityRadPerSec = 0.0;
    public double turnAppliedVolts = 0.0;
    public double turnCurrentAmps = 0.0;

    // CTRE CANcoder（模組絕對角度）
    public boolean turnEncoderConnected = false;
    public Rotation2d turnAbsolutePosition = Rotation2d.kZero; // 已扣掉零點
    public int turnEncoderResyncCount = 0; // 馬達編碼器重新對齊 CANcoder 的次數（開機 1 次是正常的）
    public double turnEncoderRatio = 0.0; // CANcoder 轉的量 ÷ 馬達編碼器轉的量，正常 ≈ 1（0 = 還沒量到）
    public boolean turnResyncDisabled = false; // 比值不對，已停用靜止時的重新對齊

    public double[] odometryTimestamps = new double[] {};
    public double[] odometryDrivePositionsRad = new double[] {};
    public Rotation2d[] odometryTurnPositions = new Rotation2d[] {};
  }

  /** Updates the set of loggable inputs. */
  public default void updateInputs(ModuleIOInputs inputs) {}

  /** Run the drive motor at the specified open loop value. */
  public default void setDriveOpenLoop(double output) {}

  /** Run the turn motor at the specified open loop value. */
  public default void setTurnOpenLoop(double output) {}

  /** Run the drive motor at the specified velocity. */
  public default void setDriveVelocity(double velocityRadPerSec) {}

  /** Run the turn motor to the specified rotation. */
  public default void setTurnPosition(Rotation2d rotation) {}

  /** 即時改驅動速度閉迴路（調參模式用）：kP、kD（SPARK 板上）、kS、kV（前饋，V／輪子 rad/s）。模擬不套用。 */
  public default void setDriveGains(double kP, double kD, double kS, double kV) {}

  /** 即時改轉向位置閉迴路的 kP、kD（調參模式用，SPARK 板上）。模擬不套用。 */
  public default void setTurnGains(double kP, double kD) {}
}
