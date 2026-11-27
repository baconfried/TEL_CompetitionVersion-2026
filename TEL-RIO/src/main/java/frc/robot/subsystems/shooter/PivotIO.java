package frc.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;

/** 仰角硬體介面。角度一律是「仰角（機構端）弧度」，來自 NEO 內建編碼器（相對式，要靠止點歸零）。 */
public interface PivotIO {
  @AutoLog
  public static class PivotIOInputs {
    public boolean connected = false;
    public double positionRad = 0.0;
    public double velocityRadPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
    public double tempCelsius = 0.0;

    /** SPARK MAX 的 sticky warning「hasReset」：控制器重開過，位置會從 0 重算。 */
    public boolean hasReset = false;
  }

  /** 讀取感測值。 */
  public default void updateInputs(PivotIOInputs inputs) {}

  /** 開迴路電壓。 */
  public default void setVoltage(double volts) {}

  /**
   * SPARK MAX 板上位置閉迴路。
   *
   * @param positionRad 目標仰角
   * @param feedforwardVolts 重力前饋（ArmFeedforward 算好的電壓，當 arbFF 送出）
   */
  public default void setPosition(double positionRad, double feedforwardVolts) {}

  /** 把編碼器讀數設成指定角度（歸零用）。 */
  public default void resetEncoder(double positionRad) {}

  /** 清除 sticky fault／warning（歸零完成後呼叫，計畫書：再 clearFaults()）。 */
  public default void clearStickyFaults() {}

  /** 停止輸出（brake 模式）。 */
  public default void stop() {}

  /** 即時改 SPARK 位置閉迴路的 P、D（調參模式用；誤差單位弧度，輸出 duty cycle）。 */
  public default void setGains(double kP, double kD) {}
}
