package frc.robot.auto;

import org.littletonrobotics.junction.AutoLog;

/**
 * 比賽進度存檔（計畫書「失效時的備援」：每射一顆就把進度寫進 roboRIO 的檔案，重開後選「接續」程式接著射）。
 *
 * <p>讀到的內容當成 AdvantageKit 的 input 記錄下來，重播時才會跟實際比賽一樣。
 */
public interface ProgressIO {
  @AutoLog
  public static class ProgressIOInputs {
    /** 有沒有存檔。 */
    public boolean available = false;

    /** 存檔內容（最近一次寫入或開機時讀到的）。 */
    public String content = "";
  }

  public default void updateInputs(ProgressIOInputs inputs) {}

  /** 寫入存檔（在背景執行緒寫，不會卡住主迴圈）。 */
  public default void save(String content) {}
}
