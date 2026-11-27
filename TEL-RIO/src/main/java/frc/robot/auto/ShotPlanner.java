package frc.robot.auto;

import frc.robot.MatchSettings.Half;
import frc.robot.shooting.GridColumn;
import frc.robot.shooting.GridRow;
import frc.robot.shooting.ShotBook;
import frc.robot.shooting.ShotTarget;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.EnumSet;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * 射擊順序與配球（計畫書「比賽策略」）。只做計算、不碰硬體，可以直接在電腦上測。
 *
 * <p><b>上半場</b>（27 顆，站中間點）：TEL 3 顆，每欄下排 3、中排 3、上排 2。亮燈那一欄先射（TEL → 上 → 中 → 下），再轉到相鄰那欄
 * 由下往上，最後一欄由上往下（仰角像蛇一樣來回）；亮在中欄就先中欄，再左欄、右欄。TEL 少射的球回到上排；LED 判斷不出來就不射 TEL，
 * 上排補成 3 顆。
 *
 * <p><b>下半場</b>（18 顆，站我方那一欄）：TEL 2 顆＋九格各 1 顆（9）＋第二顆 7 顆。第一輪亮燈那一欄先射（TEL → 那一欄 3 格各
 * 1 顆），再把另外兩欄各射 1 顆；第二輪從最後那一欄往回補第二顆：中間格、四個角、下排中間、我方那一欄的中間格。上排中間和遠側中間格
 * 只射 1 顆；LED 判斷不出來時這兩格也補第二顆。
 */
public final class ShotPlanner {
  private ShotPlanner() {}

  /** 對某個目標射幾顆。 */
  public record Step(ShotTarget target, int count) {
    @Override
    public String toString() {
      return target.label() + "×" + count;
    }
  }

  private static final GridRow[] DOWN = {GridRow.TOP, GridRow.MIDDLE, GridRow.BOTTOM};
  private static final GridRow[] UP = {GridRow.BOTTOM, GridRow.MIDDLE, GridRow.TOP};

  /**
   * 整場的射擊計畫（還沒扣掉已經射過的）。
   *
   * @param half 上／下半場
   * @param ownColumn 下半場我方那一欄（上半場不用）
   * @param designated 亮燈的 TEL 洞（null = 判斷不出來）
   * @param telBalls 想射幾顆 TEL（會被限制在規則上限內）
   */
  public static List<Step> plan(Half half, GridColumn ownColumn, GridColumn designated, int telBalls) {
    return half == Half.FIRST
        ? planFirstHalf(designated, telBalls)
        : planSecondHalf(ownColumn, designated, telBalls);
  }

  private static List<Step> planFirstHalf(GridColumn designated, int telBalls) {
    Half half = Half.FIRST;
    int tel = designated == null ? 0 : clamp(telBalls, 0, half.maxTelBalls);
    List<GridColumn> columns =
        designated == GridColumn.LEFT
            ? List.of(GridColumn.LEFT, GridColumn.CENTER, GridColumn.RIGHT)
            : designated == GridColumn.RIGHT
                ? List.of(GridColumn.RIGHT, GridColumn.CENTER, GridColumn.LEFT)
                : List.of(GridColumn.CENTER, GridColumn.LEFT, GridColumn.RIGHT);

    // 上排基本 2 顆；TEL 少射幾顆，就依射擊順序把上排補到 3 顆
    Map<GridColumn, Integer> topCount = new EnumMap<>(GridColumn.class);
    int extra = half.maxTelBalls - tel;
    for (GridColumn c : columns) {
      int add = Math.min(extra, half.maxBallsPerCell - 2);
      topCount.put(c, 2 + add);
      extra -= add;
    }

    List<Step> steps = new ArrayList<>();
    for (int i = 0; i < columns.size(); i++) {
      GridColumn c = columns.get(i);
      if (i == 0 && tel > 0) {
        steps.add(new Step(ShotTarget.of(c, GridRow.TEL), tel));
      }
      for (GridRow row : i % 2 == 0 ? DOWN : UP) {
        int count = row == GridRow.TOP ? topCount.get(c) : half.maxBallsPerCell;
        steps.add(new Step(ShotTarget.of(c, row), count));
      }
    }
    return steps;
  }

  private static List<Step> planSecondHalf(GridColumn own, GridColumn designated, int telBalls) {
    Half half = Half.SECOND;
    GridColumn own2 = own == GridColumn.CENTER ? GridColumn.LEFT : own;
    GridColumn far = own2 == GridColumn.LEFT ? GridColumn.RIGHT : GridColumn.LEFT;
    int tel = designated == null ? 0 : clamp(telBalls, 0, half.maxTelBalls);

    List<GridColumn> columns;
    if (designated == null) {
      columns = List.of(own2, GridColumn.CENTER, far);
    } else if (designated == GridColumn.CENTER) {
      columns = List.of(GridColumn.CENTER, own2, far);
    } else {
      GridColumn other = designated == GridColumn.LEFT ? GridColumn.RIGHT : GridColumn.LEFT;
      columns = List.of(designated, GridColumn.CENTER, other);
    }

    // 第二顆：中間格、四個角、下排中間、我方那一欄的中間格；TEL 少射的球補到上排中間、遠側中間格
    Set<ShotTarget> second =
        EnumSet.of(
            ShotTarget.CENTER_MIDDLE,
            ShotTarget.LEFT_TOP,
            ShotTarget.RIGHT_TOP,
            ShotTarget.LEFT_BOTTOM,
            ShotTarget.RIGHT_BOTTOM,
            ShotTarget.CENTER_BOTTOM,
            ShotTarget.of(own2, GridRow.MIDDLE));
    int extra = half.maxTelBalls - tel;
    if (extra >= 1) second.add(ShotTarget.CENTER_TOP);
    if (extra >= 2) second.add(ShotTarget.of(far, GridRow.MIDDLE));

    List<Step> steps = new ArrayList<>();
    // 第一輪：每格一顆（蛇形）
    for (int i = 0; i < columns.size(); i++) {
      GridColumn c = columns.get(i);
      if (i == 0 && tel > 0) {
        steps.add(new Step(ShotTarget.of(c, GridRow.TEL), tel));
      }
      for (GridRow row : i % 2 == 0 ? DOWN : UP) {
        steps.add(new Step(ShotTarget.of(c, row), 1));
      }
    }
    // 第二輪：從最後那一欄往回（方向接著蛇形，轉車最少）
    boolean down = (columns.size() - 1) % 2 != 0; // 最後一欄第一輪的反方向
    for (int i = columns.size() - 1; i >= 0; i--) {
      GridColumn c = columns.get(i);
      for (GridRow row : down ? DOWN : UP) {
        ShotTarget t = ShotTarget.of(c, row);
        if (second.contains(t)) {
          steps.add(new Step(t, 1));
        }
      }
      down = !down;
    }
    return steps;
  }

  /**
   * 扣掉已經射過的球（接續用）：依順序，每個目標已射的顆數從它最前面的步驟開始扣。
   */
  public static List<Step> subtractShots(List<Step> plan, ShotBook book) {
    Map<ShotTarget, Integer> done = new EnumMap<>(ShotTarget.class);
    for (ShotTarget t : ShotTarget.values()) {
      done.put(t, book.getShots(t));
    }
    List<Step> out = new ArrayList<>();
    for (Step s : plan) {
      int already = done.get(s.target());
      int skip = Math.min(already, s.count());
      done.put(s.target(), already - skip);
      if (s.count() - skip > 0) {
        out.add(new Step(s.target(), s.count() - skip));
      }
    }
    return out;
  }

  /** 總數不超過剩下的球（球裝得比計畫少時，從後面砍）。 */
  public static List<Step> limitToBalls(List<Step> plan, int balls) {
    List<Step> out = new ArrayList<>();
    int left = balls;
    for (Step s : plan) {
      if (left <= 0) break;
      int c = Math.min(s.count(), left);
      out.add(new Step(s.target(), c));
      left -= c;
    }
    return out;
  }

  /**
   * 主計畫做完還有球時（有格子被跳過、或卡球後恢復），把剩下的球填進還沒滿的九宮格：從 startColumn 開始蛇形。
   */
  public static List<Step> fillRemaining(Half half, ShotBook book, GridColumn startColumn) {
    List<GridColumn> columns =
        startColumn == GridColumn.LEFT
            ? List.of(GridColumn.LEFT, GridColumn.CENTER, GridColumn.RIGHT)
            : startColumn == GridColumn.RIGHT
                ? List.of(GridColumn.RIGHT, GridColumn.CENTER, GridColumn.LEFT)
                : List.of(GridColumn.CENTER, GridColumn.LEFT, GridColumn.RIGHT);
    List<Step> steps = new ArrayList<>();
    for (int i = 0; i < columns.size(); i++) {
      for (GridRow row : i % 2 == 0 ? DOWN : UP) {
        ShotTarget t = ShotTarget.of(columns.get(i), row);
        int room = half.maxBallsPerCell - book.getShots(t);
        if (room > 0) {
          steps.add(new Step(t, room));
        }
      }
    }
    return limitToBalls(steps, book.getRemainingBalls());
  }

  public static int totalBalls(List<Step> plan) {
    int sum = 0;
    for (Step s : plan) sum += s.count();
    return sum;
  }

  /** 儀表板顯示用。 */
  public static String[] describe(List<Step> plan) {
    String[] out = new String[plan.size()];
    for (int i = 0; i < plan.size(); i++) {
      out[i] = (i + 1) + ". " + plan.get(i);
    }
    return out;
  }

  private static int clamp(int v, int lo, int hi) {
    return Math.max(lo, Math.min(hi, v));
  }
}
