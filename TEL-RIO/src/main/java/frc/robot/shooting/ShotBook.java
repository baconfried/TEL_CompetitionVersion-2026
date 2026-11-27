package frc.robot.shooting;

import frc.robot.MatchSettings.Half;
import java.util.Arrays;
import org.littletonrobotics.junction.Logger;

/**
 * 射擊紀錄：每個目標射了幾顆（以「飛輪掉速確認射出」為準，不是命中數）、儲球道剩幾顆。 剩餘 = 裝填數 − 射出數（計畫書「計數」）。
 */
public class ShotBook {
  private final int[] shots = new int[ShotTarget.values().length];
  private Half half;
  private int remainingBalls;
  private Runnable onChange = () -> {};

  public ShotBook(Half half) {
    reset(half);
  }

  /** 紀錄有變動時呼叫（每射一顆就把進度寫進檔案，重開後可以接續）。 */
  public void setOnChange(Runnable onChange) {
    this.onChange = onChange;
  }

  /**
   * 全部歸零（換場次或換上／下半場時）。不會觸發存檔：開機時儀表板同步半場設定也會走到這裡，不能把重開前的進度蓋掉；
   * 比賽自動開始時會另外存一次。
   */
  public void reset(Half half) {
    this.half = half;
    Arrays.fill(shots, 0);
    remainingBalls = half.initialBalls;
  }

  /** 補球：剩餘球數回到裝填數，已射紀錄保留（上半場用救援卡回起始框補球時）。 */
  public void reload() {
    remainingBalls = half.initialBalls;
    onChange.run();
  }

  /** 從存檔還原（重開後「接續」）。 */
  public void restore(Half half, int[] savedShots, int savedRemaining) {
    this.half = half;
    Arrays.fill(shots, 0);
    System.arraycopy(savedShots, 0, shots, 0, Math.min(savedShots.length, shots.length));
    remainingBalls = Math.max(0, Math.min(savedRemaining, half.initialBalls));
    onChange.run();
  }

  public void recordShot(ShotTarget target) {
    shots[target.ordinal()]++;
    remainingBalls = Math.max(0, remainingBalls - 1);
    onChange.run();
  }

  /** 中斷放球時有一顆已經跑出去、沒瞄準就射掉了：只扣剩餘球數，不算進任何一格。 */
  public void recordEscapedBall() {
    remainingBalls = Math.max(0, remainingBalls - 1);
    onChange.run();
  }

  /** 紀錄以外的東西改了（例如決定了指定格），一樣觸發存檔。 */
  public void notifyChanged() {
    onChange.run();
  }

  /** 每個目標射了幾顆（依 ShotTarget 的順序）。 */
  public int[] getShotsArray() {
    return shots.clone();
  }

  /** 總共射出幾顆。 */
  public int getTotalShots() {
    int sum = 0;
    for (int s : shots) sum += s;
    return sum;
  }

  public int getShots(ShotTarget target) {
    return shots[target.ordinal()];
  }

  /** 這一格已經射到上限（上半場每格 3 顆、下半場 2 顆；TEL 洞 3／2 顆）。 */
  public boolean isFull(ShotTarget target) {
    return getShots(target) >= half.maxBalls(target);
  }

  public int getRemainingBalls() {
    return remainingBalls;
  }

  public Half getHalf() {
    return half;
  }

  /** 記錄到 AdvantageKit（儀表板可以直接顯示這幾個欄位）。 */
  public void log() {
    Logger.recordOutput("ShotBook/Half", half.label);
    Logger.recordOutput("ShotBook/RemainingBalls", remainingBalls);
    Logger.recordOutput("ShotBook/ShotsPerTarget", shots.clone());
    // 文字版九宮格，從上排往下：例如「上排  左:1  中:0  右:2」
    GridRow[] rows = {GridRow.TEL, GridRow.TOP, GridRow.MIDDLE, GridRow.BOTTOM};
    String[] lines = new String[rows.length];
    for (int i = 0; i < rows.length; i++) {
      GridRow row = rows[i];
      lines[i] =
          String.format(
              "%s  左:%d  中:%d  右:%d",
              row.label,
              getShots(ShotTarget.of(GridColumn.LEFT, row)),
              getShots(ShotTarget.of(GridColumn.CENTER, row)),
              getShots(ShotTarget.of(GridColumn.RIGHT, row)));
    }
    Logger.recordOutput("ShotBook/Grid", lines);
  }
}
