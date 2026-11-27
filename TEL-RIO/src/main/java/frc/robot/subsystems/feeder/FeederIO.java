package frc.robot.subsystems.feeder;

import org.littletonrobotics.junction.AutoLog;

/** 送球硬體介面：藍輪（放球閘門）、星形輪（預加速）、CANrange（兩輪之間計數）。 */
public interface FeederIO {
  @AutoLog
  public static class FeederIOInputs {
    // 藍輪
    public boolean blueConnected = false;
    public double bluePositionRot = 0.0; // 輪子圈數
    public double blueVelocityRpm = 0.0; // 輪子 RPM
    public double blueAppliedVolts = 0.0;
    public double blueCurrentAmps = 0.0;

    // 星形輪
    public boolean starConnected = false;
    public double starPositionRot = 0.0; // 輪子圈數（SysId 用）
    public double starVelocityRpm = 0.0; // 輪子 RPM
    public double starAppliedVolts = 0.0;
    public double starCurrentAmps = 0.0;

    // CANrange
    public boolean sensorConnected = false;
    public boolean ballDetected = false;
    public double sensorDistanceMeters = 0.0;
    public double sensorSignalStrength = 0.0;
  }

  public default void updateInputs(FeederIOInputs inputs) {}

  /** 藍輪速度閉迴路（輪子 RPM）。 */
  public default void setBlueVelocity(double rpm) {}

  /** 藍輪位置閉迴路（輪子圈數），CANrange 壞掉時固定角度放球用。 */
  public default void setBluePosition(double rotations) {}

  public default void setBlueVoltage(double volts) {}

  /** 藍輪停（brake，擋住儲球道）。 */
  public default void stopBlue() {}

  /** 星形輪速度閉迴路（輪子 RPM）。 */
  public default void setStarVelocity(double rpm) {}

  public default void setStarVoltage(double volts) {}

  public default void stopStar() {}

  /** 即時改藍輪增益（調參模式用）：速度 kP（duty／輪子 RPM）、kS（V）、kV（V／輪子 RPM）、位置 kP（duty／圈）。 */
  public default void setBlueGains(
      double velocityKp, double kS, double kV, double positionKp) {}

  /** 即時改星形輪增益（調參模式用）：速度 kP（duty／輪子 RPM）、kS（V）、kV（V／輪子 RPM）。 */
  public default void setStarGains(double velocityKp, double kS, double kV) {}
}
