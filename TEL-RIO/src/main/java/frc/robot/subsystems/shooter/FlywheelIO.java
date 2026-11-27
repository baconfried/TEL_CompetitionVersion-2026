package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;

/** 飛輪硬體介面。速度一律用「飛輪（機構端）RPM」。 */
public interface FlywheelIO {
  @AutoLog
  public static class FlywheelIOInputs {
    public boolean connected = false;
    public double positionRot = 0.0; // 飛輪（機構端）累計圈數，SysId 用
    public double velocityRpm = 0.0;
    public double appliedVolts = 0.0;
    public double statorCurrentAmps = 0.0;
    public double supplyCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  /** 讀取感測值。 */
  public default void updateInputs(FlywheelIOInputs inputs) {}

  /** 速度閉迴路（VelocityVoltage：kS、kV 前饋＋kP）。 */
  public default void setVelocity(double velocityRpm) {}

  /** 開迴路電壓。 */
  public default void setVoltage(double volts) {}

  /** 停止輸出（飛輪設 coast，會自己慢慢停）。 */
  public default void stop() {}

  /** 即時改速度閉迴路的增益（調參模式用；單位：V、機構端 轉/秒）。 */
  public default void setGains(double kP, double kS, double kV) {}
}
