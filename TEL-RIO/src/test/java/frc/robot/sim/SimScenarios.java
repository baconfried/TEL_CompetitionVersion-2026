package frc.robot.sim;

import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.MatchSettings.Half;
import frc.robot.auto.AutoConstants;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.function.Consumer;
import java.util.function.Predicate;

/**
 * 無頭模擬的 11 個情境：兩場正常的上半場，加上計畫書「失效時的備援」表裡的故障（LiDAR 地圖偏、兩片 Pi 都離線、Pi 開車途中離線、
 * Nav2 當掉＋卡球、射擊中仰角 SPARK 重開、下半場對手佔住射擊點、下半場看不到對手、斷電重開後接續、下半場 Pi 在線但對手資料停了）。
 * 編號 11 留給對接測試，所以最後一個是 12。
 */
final class SimScenarios {
  private SimScenarios() {}

  /** 一段跑完之後要成立的條件（m = phaseN.properties 的指標）；沒過的話這一段算失敗（simulateMatch 結束碼不是 0）。 */
  record Check(String label, Predicate<Map<String, String>> ok) {}

  /** 指標的數值（空的或不是數字時是 NaN，比較一定不成立）。 */
  static double num(Map<String, String> m, String key) {
    try {
      return Double.parseDouble(m.getOrDefault(key, "").trim());
    } catch (NumberFormatException e) {
      return Double.NaN;
    }
  }

  static final String AUTO_NORMAL = "比賽自動";
  static final String AUTO_RESUME = "比賽自動（接續上次進度，機器要放回起始框）";

  /** 一段模擬：disable 1 s → 自動 autoSec → 手動 teleopSec（按住 RT 連發）→ disable。 */
  static final class Phase {
    String autoChoice = AUTO_NORMAL;
    double autoSec = 60.0;
    double teleopSec = 10.0;

    /** 手動期間從第 1 秒起按住 RT（自動瞄準＋連發）幾秒。 */
    double teleopHoldRtSec = 6.0;

    /** 自動跑完就斷電（不進手動、不 disable）。 */
    boolean powerCutAfterAuto = false;

    /** 這一段開始時比賽已經過了幾秒（接續用；TEL 洞只在開賽後 60 秒內算分）。 */
    double matchTimeOffsetSec = 0.0;

    boolean navPiOnline = true;
    boolean visionPiOnline = true;

    /** disable 期間（自動開始前）做的設定，例如 LiDAR 偏差、對手位置、卡球。 */
    Consumer<SimContext> setup = c -> {};

    final List<Timed> actions = new ArrayList<>();
    final List<Trigger> triggers = new ArrayList<>();
    final List<Check> checks = new ArrayList<>();
  }

  /** 自動開始後 tSec 秒做的事（故障注入）。 */
  record Timed(double tSec, String label, Consumer<SimContext> action) {}

  /** 自動期間條件第一次成立時做的事（故障注入；例如「開始放第 13 顆的那一刻」，不受時間軸前後移動影響）。 */
  record Trigger(String label, Predicate<SimContext> when, Consumer<SimContext> action) {}

  static final class Scenario {
    final int id;
    final String title;
    final Half half;
    final boolean leftSide;

    /** 亮燈的 TEL 洞：0 左欄、1 中欄、2 右欄（對接測試可以是 −1 = 都不亮）。 */
    final int led;

    final List<Phase> phases = new ArrayList<>();

    Scenario(int id, String title, Half half, boolean leftSide, int led) {
      this.id = id;
      this.title = title;
      this.half = half;
      this.leftSide = leftSide;
      this.led = led;
      phases.add(new Phase());
    }

    Phase first() {
      return phases.get(0);
    }

    Scenario setup(Consumer<SimContext> setup) {
      first().setup = setup;
      return this;
    }

    Scenario at(double tSec, String label, Consumer<SimContext> action) {
      first().actions.add(new Timed(tSec, label, action));
      return this;
    }

    Scenario when(String label, Predicate<SimContext> when, Consumer<SimContext> action) {
      first().triggers.add(new Trigger(label, when, action));
      return this;
    }

    Scenario piOnline(boolean nav, boolean vision) {
      first().navPiOnline = nav;
      first().visionPiOnline = vision;
      return this;
    }

    Scenario check(String label, Predicate<Map<String, String>> ok) {
      first().checks.add(new Check(label, ok));
      return this;
    }
  }

  static List<Scenario> all() {
    List<Scenario> list = new ArrayList<>();
    list.add(new Scenario(1, "上半場・左側・LED 左欄：全部正常", Half.FIRST, true, 0));
    list.add(new Scenario(2, "上半場・右側・LED 中欄：全部正常", Half.FIRST, false, 1));
    list.add(
        new Scenario(3, "上半場・左側・LED 右欄：LiDAR 地圖偏 (−10, +5) cm", Half.FIRST, true, 2)
            .setup(c -> c.pi.lidarBias = new Translation2d(-0.10, 0.05)));
    list.add(
        new Scenario(4, "上半場・右側・LED 左欄：兩片 Pi 都離線（保底自動）", Half.FIRST, false, 0)
            .piOnline(false, false));
    list.add(
        new Scenario(5, "上半場・左側・LED 中欄：定位避障 Pi 開車途中（1.5 s）離線", Half.FIRST, true, 1)
            .at(1.5, "定位避障 Pi 離線", c -> c.setNavPiOnline(false)));
    list.add(
        new Scenario(6, "上半場・右側・LED 右欄：Nav2 1.2 s 後當掉＋卡球 2 次", Half.FIRST, false, 2)
            .setup(
                c -> {
                  c.pi.nav2StopsAfterSec = 1.2;
                  c.feederSim.jamOnBall.addAll(List.of(6, 15));
                }));
    list.add(
        new Scenario(7, "上半場・左側・LED 左欄：放第 13 顆球的瞬間仰角 SPARK 重開", Half.FIRST, true, 0)
            .when(
                "仰角 SPARK 重開（第 13 顆開始放球）",
                c -> c.shotBook.getTotalShots() == 12 && c.shootState().equals("RELEASE"),
                SimContext::pressPivotReset));
    list.add(
        new Scenario(8, "下半場・左側・LED 右欄：對手停在我方射擊點", Half.SECOND, true, 2)
            .setup(c -> c.pi.opponents.add(new double[] {7, 4.45, 2.80, 0.0, 0.0})));
    list.add(
        new Scenario(9, "下半場・右側・LED 左欄：定位避障 Pi 離線（看不到對手）", Half.SECOND, false, 0)
            .piOnline(false, true));

    Scenario resume =
        new Scenario(10, "上半場・左側・LED 右欄：第 20 s 斷電，重開後選「接續」", Half.FIRST, true, 2);
    resume.first().autoSec = 20.0;
    resume.first().powerCutAfterAuto = true;
    Phase second = new Phase();
    second.autoChoice = AUTO_RESUME;
    second.autoSec = 30.0;
    second.matchTimeOffsetSec = 30.0; // 斷電、救援卡回起始框、重開機大約 10 s
    resume.phases.add(second);
    list.add(resume);

    // 2026/11/11：定位避障 Pi 的 heartbeat 照跳，但 /pi/opponents 停了（opponent_tracker 當掉）→ 跟 Pi 離線一樣當成看不到對手
    double slowLimit = AutoConstants.noOpponentDataMaxSpeed + 0.05;
    list.add(
        new Scenario(
                12, "下半場・左側・LED 中欄：開車途中（1.0 s）對手追蹤當掉（定位避障 Pi 在線）", Half.SECOND, true, 1)
            .at(1.0, "opponent_tracker 當掉（heartbeat 照跳）", c -> c.pi.opponentTrackerRunning = false)
            .check("當掉之前照常開（開車最快 ≥ 1.5 m/s）", m -> num(m, "maxDriveSpeed") >= 1.5)
            .check(
                String.format("資料停了 0.5 s 之後降速：之後最快 ≤ %.2f m/s", slowLimit),
                m -> num(m, "maxDriveSpeedSlow") <= slowLimit)
            .check("降速維持到開完（SlowNoOpponentData ≥ 1 s）", m -> num(m, "slowNoOpponentDataSec") >= 1.0)
            .check("Pi 在線、照樣用 Nav2", m -> "true".equals(m.get("usedNav2")))
            .check("儀表板跳「對手資料沒更新」的警示", m -> num(m, "opponentStaleAlertSec") >= 1.0)
            .check("到點後照樣射（自動射出 ≥ 1 顆）", m -> num(m, "autoShots") >= 1));
    return list;
  }

  /** 對接測試的情境編號（不在 {@link #all()} 裡）。 */
  static final int REAL_PI_ID = 11;

  /** 對接測試（-PrealPi）：跟 Constants.simUseRealPi 同一個開關（父行程不碰 Constants：它的初始化會載入 HAL）。 */
  static boolean realPiRequested() {
    return Boolean.getBoolean("tel.realPi") || "1".equals(System.getenv("TEL_REAL_PI"));
  }

  /**
   * 對接測試（-PrealPi）：接真的視覺 Pi 跑上半場。亮哪一格由 Pi 上的 fake_camera 決定，這裡的 led 只拿來算分、判斷結果：系統屬性
   * tel.pi.cell（−1 = 都不亮）、tel.pi.side（left／right）。定位避障 Pi 沒接，照它離線的備援走（直線路徑、只用里程計）。
   */
  static Scenario realPi() {
    int cell = Integer.getInteger("tel.pi.cell", 2);
    boolean left = !"right".equalsIgnoreCase(System.getProperty("tel.pi.side", "left"));
    if (realNavPi()) {
      // 定位避障 Pi（11/12）：視覺 Pi 沒接（照它離線的備援：不射 TEL、只用幾何目標角）；Nav2、LiDAR 位姿、對手來自真的 Pi
      Half half = "second".equalsIgnoreCase(System.getProperty("tel.pi.half", "first")) ? Half.SECOND : Half.FIRST;
      StringBuilder title =
          new StringBuilder("接真的定位避障 Pi：").append(half == Half.FIRST ? "上半場" : "下半場").append("・")
              .append(left ? "左側" : "右側");
      String stopAt = System.getProperty("tel.pi.stopAt", "");
      if (!stopAt.isEmpty()) title.append("・開賽 ").append(stopAt).append(" s 停掉 Pi");
      return new Scenario(REAL_PI_ID, title.toString(), half, left, cell);
    }
    String lit = cell >= 0 && cell <= 2 ? new String[] {"左欄", "中欄", "右欄"}[cell] : "都不亮";
    StringBuilder title =
        new StringBuilder("接真的視覺 Pi：上半場・").append(left ? "左側" : "右側").append("・LED ").append(lit);
    String yawError = System.getProperty("tel.pi.yawError", "");
    if (!yawError.isEmpty()) title.append("・相機多轉 ").append(yawError).append("°");
    String stopAt = System.getProperty("tel.pi.stopAt", "");
    if (!stopAt.isEmpty()) title.append("・開賽 ").append(stopAt).append(" s 停掉 Pi");
    return new Scenario(REAL_PI_ID, title.toString(), Half.FIRST, left, cell);
  }

  /** 對接測試接的是定位避障 Pi（-Pwhich=nav → 系統屬性 tel.pi.which=nav）；預設是視覺 Pi。 */
  static boolean realNavPi() {
    return "nav".equalsIgnoreCase(System.getProperty("tel.pi.which", "vision"));
  }

  static Scenario byId(int id) {
    if (id == REAL_PI_ID) {
      return realPi();
    }
    for (Scenario s : all()) {
      if (s.id == id) {
        return s;
      }
    }
    throw new IllegalArgumentException("沒有情境 " + id);
  }
}
