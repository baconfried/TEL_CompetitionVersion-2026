package frc.robot.util;

import frc.robot.Constants;
import java.util.Arrays;
import java.util.HashMap;
import java.util.Map;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * 可以在 AdvantageScope（Tuning 模式）或 Elastic 現場修改的數值，用來即時調 PID／前饋。
 *
 * <p>{@link Constants#tuningMode} 是 true 時發布在 NetworkTables 的 /Tuning/&lt;key&gt;，改了立刻生效；false 時一律用程式裡寫的預設值
 * （比賽時關掉，避免有人誤改）。數值的變化會記進 AdvantageKit 紀錄檔，重播時一樣。
 *
 * <p>調好的值要抄回對應的 Constants 檔，不然重開機會回到預設值。
 */
public class LoggedTunableNumber implements DoubleSupplier {
  private static final String tableKey = "/Tuning";

  private final String key;
  private final double defaultValue;
  private LoggedNetworkNumber dashboardNumber = null;
  private final Map<Integer, Double> lastHasChangedValues = new HashMap<>();

  /**
   * @param dashboardKey 例如 "Flywheel/kP"，會出現在 /Tuning/Flywheel/kP
   * @param defaultValue 預設值（通常就是 Constants 裡的常數）
   */
  public LoggedTunableNumber(String dashboardKey, double defaultValue) {
    this.key = tableKey + "/" + dashboardKey;
    this.defaultValue = defaultValue;
    if (Constants.tuningMode) {
      dashboardNumber = new LoggedNetworkNumber(key, defaultValue);
    }
  }

  /** 目前的值。 */
  public double get() {
    return dashboardNumber != null ? dashboardNumber.get() : defaultValue;
  }

  @Override
  public double getAsDouble() {
    return get();
  }

  /**
   * 跟上次用同一個 id 問的時候比，值有沒有變。第一次問一定回傳 true。
   *
   * @param id 呼叫的地方各自用一個 id（通常傳 hashCode()），同一個數值可以給好幾個地方各自判斷
   */
  public boolean hasChanged(int id) {
    double currentValue = get();
    Double lastValue = lastHasChangedValues.get(id);
    if (lastValue == null || currentValue != lastValue) {
      lastHasChangedValues.put(id, currentValue);
      return true;
    }
    return false;
  }

  /**
   * 這幾個數值裡有任何一個變了，就用全部的目前值（照傳入順序）呼叫 action。第一次呼叫一定會執行。
   *
   * @param id 呼叫的地方用的 id（通常傳 hashCode()）
   */
  public static void ifChanged(
      int id, Consumer<double[]> action, LoggedTunableNumber... tunableNumbers) {
    // 不能用 anyMatch：它找到第一個變的就停，後面的數值這次沒被記下來，下次會再觸發一次
    boolean changed = false;
    for (LoggedTunableNumber number : tunableNumbers) {
      changed |= number.hasChanged(id);
    }
    if (changed) {
      action.accept(Arrays.stream(tunableNumbers).mapToDouble(LoggedTunableNumber::get).toArray());
    }
  }
}
