package frc.robot.sim;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.MatchSettings.Half;
import frc.robot.MatchSettings.Side;
import frc.robot.Robot;
import frc.robot.shooting.ShotTarget;
import frc.robot.sim.SimScenarios.Phase;
import frc.robot.sim.SimScenarios.Scenario;
import frc.robot.sim.SimScenarios.Timed;
import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.Date;
import java.util.List;
import java.util.Properties;
import java.util.TreeSet;
import java.util.concurrent.TimeUnit;
import java.util.stream.Stream;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/**
 * 無頭比賽模擬（不開 Sim GUI）：用 HAL 的模擬時間一次 20 ms 跑整場（disable 1 s → 自動 → 手動按住 RT 連發 → disable），
 * 照 {@link SimScenarios} 注入故障，記錄每個階段和每一顆球（{@link SimRecorder}）。
 *
 * <pre>
 * ./gradlew simulateMatch                 11 個情境全部跑（每一段開一個新的 JVM，互不影響；有設檢查的沒過時結束碼不是 0）
 * ./gradlew simulateMatch -Pscenario=3    只跑第 3 個（也可以寫 1,5,8）
 * </pre>
 *
 * <p>結果在 build/sim-results/：summary.md（總表）；run-XX/ 裡每一段的 phaseN.md（報告、事件、每顆球）、phaseN.csv（每
 * 20 ms 的時間軸）、phaseN.wpilog（用 AdvantageScope 開）、phaseN.log（主控台輸出）。
 */
public final class MatchSimulation {
  private MatchSimulation() {}

  public static void main(String[] args) throws Exception {
    if (args.length >= 3 && args[0].equals("child")) {
      int code = 0;
      try {
        runChild(Integer.parseInt(args[1]), Integer.parseInt(args[2]), Path.of("").toAbsolutePath());
      } catch (Throwable t) {
        t.printStackTrace();
        code = 1;
      }
      System.out.flush();
      System.exit(code);
    }

    Path outRoot =
        Path.of(System.getProperty("sim.out", "build/sim-results")).toAbsolutePath().normalize();
    String which = args.length >= 1 && !args[0].isBlank() ? args[0] : "all";
    List<Scenario> selected = new ArrayList<>();
    if (SimScenarios.realPiRequested()) {
      // 對接測試：只跑接真的視覺 Pi 的那一場，每次一個新的資料夾（build/pi-link/日期時間_條件/）
      selected.add(SimScenarios.realPi());
      outRoot = outRoot.resolve(realPiRunName());
    } else if (which.equals("all")) {
      selected.addAll(SimScenarios.all());
    } else {
      for (String s : which.split(",")) {
        selected.add(SimScenarios.byId(Integer.parseInt(s.trim())));
      }
    }

    Files.createDirectories(outRoot);
    boolean allOk = true;
    for (Scenario sc : selected) {
      Path runDir = outRoot.resolve(String.format("run-%02d", sc.id));
      deleteRecursively(runDir);
      Files.createDirectories(runDir);
      for (int p = 0; p < sc.phases.size(); p++) {
        long start = System.nanoTime();
        int code = spawnChild(sc.id, p, runDir);
        double sec = (System.nanoTime() - start) / 1e9;
        // 主控台只印 ASCII：Gradle 轉送子程序輸出時用系統編碼，中文會變亂碼
        System.out.printf("scenario %2d phase %d: %s (%.1f s)%n", sc.id, p + 1, code == 0 ? "ok" : "FAILED", sec);
        if (code != 0) {
          allOk = false;
          System.out.println("  see " + runDir.resolve("phase" + p + ".log"));
          break;
        }
      }
    }
    writeSummary(outRoot, selected);
    System.out.println("summary: " + outRoot.resolve("summary.md"));
    if (SimScenarios.realPiRequested() && allOk) {
      // 對接測試的判斷（中文的細節在 phase0.md：主控台只印 ASCII）
      Path runDir = outRoot.resolve(String.format("run-%02d", SimScenarios.REAL_PI_ID));
      Properties p = new Properties();
      try (var r = Files.newBufferedReader(runDir.resolve("phase0.properties"), StandardCharsets.UTF_8)) {
        p.load(r);
      }
      int ng = i(p, "piLink.ng");
      System.out.println("pi-link: " + (ng == 0 ? "PASS" : "FAIL (" + ng + " NG)") + "  see " + runDir.resolve("phase0.md"));
      allOk = ng == 0;
    }
    System.exit(allOk ? 0 : 1);
  }

  /** 對接測試的資料夾名稱：日期時間＋條件，例如 20261031-1530_cell2_yaw2.0_stop12、20261112-1530_nav_right。 */
  private static String realPiRunName() {
    StringBuilder sb =
        new StringBuilder(new SimpleDateFormat("yyyyMMdd-HHmmss").format(new Date()));
    if (SimScenarios.realNavPi()) {
      sb.append("_nav");
      if ("second".equalsIgnoreCase(System.getProperty("tel.pi.half", ""))) sb.append("_second");
    } else {
      sb.append("_cell").append(Integer.getInteger("tel.pi.cell", 2));
    }
    if ("right".equalsIgnoreCase(System.getProperty("tel.pi.side", ""))) sb.append("_right");
    String yaw = System.getProperty("tel.pi.yawError", "");
    if (!yaw.isEmpty()) sb.append("_yaw").append(yaw);
    String stop = System.getProperty("tel.pi.stopAt", "");
    if (!stop.isEmpty()) sb.append("_stop").append(stop);
    return sb.toString();
  }

  /** 開一個新的 JVM 跑一段（HAL、NT、AdvantageKit 都是全域的，不能在同一個 JVM 裡重來）。 */
  private static int spawnChild(int id, int phase, Path runDir) throws IOException, InterruptedException {
    String java = Path.of(System.getProperty("java.home"), "bin", "java").toString();
    String libPath = System.getProperty("java.library.path", "");
    List<String> cmd = new ArrayList<>(List.of(java, "-Dfile.encoding=UTF-8", "-Djava.library.path=" + libPath));
    // 對接測試的開關和條件（tel.realPi、tel.pi.*）也傳給子行程
    for (String key : new TreeSet<>(System.getProperties().stringPropertyNames())) {
      if (key.startsWith("tel.")) cmd.add("-D" + key + "=" + System.getProperty(key));
    }
    cmd.addAll(List.of(MatchSimulation.class.getName(), "child", Integer.toString(id), Integer.toString(phase)));
    ProcessBuilder pb = new ProcessBuilder(cmd);
    // 工作目錄 = 這個情境的資料夾：模擬的進度存檔（build/tel_progress_sim.txt）在這裡，「接續」的第二段才讀得到第一段的
    pb.directory(runDir.toFile());
    pb.environment().put("CLASSPATH", System.getProperty("java.class.path"));
    pb.environment().put("PATH", libPath + File.pathSeparator + System.getenv("PATH"));
    pb.redirectErrorStream(true);
    pb.redirectOutput(runDir.resolve("phase" + phase + ".log").toFile());
    Process proc = pb.start();
    // 一段正常只要幾秒（對接測試照真實時間跑，約 1.5 分鐘）；卡住就放棄這個情境
    if (!proc.waitFor(SimScenarios.realPiRequested() ? 6 : 2, TimeUnit.MINUTES)) {
      proc.destroyForcibly();
      return -1;
    }
    return proc.exitValue();
  }

  // ======================= 一段模擬（在子 JVM 裡） =======================

  private static void runChild(int id, int phaseIndex, Path runDir) throws Exception {
    Scenario sc = SimScenarios.byId(id);
    Phase ph = sc.phases.get(phaseIndex);

    HAL.initialize(500, 0);
    SimHooks.pauseTiming();
    // 暫停後歸零再走 1 s：模擬時鐘每次都從 1.000000 s 開始。不這樣做的話起點是程式開到這裡花的真實時間，「現在 ≥ 下次時間」
    // 這類比較的浮點捨入每次不同，10 Hz 的 LiDAR 有時晚一個迴圈，同一個情境每次跑的結果會有小差異。
    // 不能停在 0：LoggedRobot 把 waitForNotifierAlarm 回傳 0 當成「notifier 停了」，會直接結束主迴圈。
    SimHooks.restartTiming();
    SimHooks.stepTiming(1.0);
    if (SimContext.REAL_PI) {
      // 對接測試：NT server 一開（new Robot()）時鐘就要照真實時間走。Pi（pyntcore）一連上就算時差，之後不會重算；
      // 時鐘在那時停著的話，Pi 算出來的 NT server 時間會一直快好幾百 ms（10/31 實測：一筆偏角都送不出去）
      SimHooks.resumeTiming();
    }
    DriverStationSim.resetData();
    DriverStationSim.setDsAttached(true);
    SimContext.setMode(false, false);

    Logger.addDataReceiver(new WPILOGWriter(runDir.resolve("phase" + phaseIndex + ".wpilog").toString()));
    Robot robot = new Robot();
    Thread robotThread = new Thread(robot::startCompetition, "SimRobot");
    robotThread.setDaemon(true);
    robotThread.start();
    long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(30);
    while (!SimHooks.getProgramStarted()) {
      if (System.nanoTime() > deadline) throw new IllegalStateException("機器人程式 30 秒內沒有啟動");
      Thread.sleep(10);
    }
    Thread.sleep(500); // 等機器人執行緒跑完第一個迴圈、停在等待，之後每一步都同步
    if (!SimContext.REAL_PI) {
      SimHooks.stepTiming(0.0);
    }

    SimContext c = new SimContext(robot);
    SimRecorder rec = new SimRecorder(sc, phaseIndex, c);
    if (SimContext.REAL_PI) {
      c.beginRealTime(); // 停住時鐘，改由 step() 跟著牆上的時鐘一小步一小步走（時間接得上，不會跳）
      waitForVisionPi(c, rec);
    }

    // ---- disable 1 s：儀表板選好、設定假的 Pi ----
    for (int i = 0; i < 50; i++) {
      if (i == 2) {
        c.selectMatch(sc.half, sc.leftSide, ph.autoChoice);
        c.setNavPiOnline(ph.navPiOnline);
        c.setVisionPiOnline(ph.visionPiOnline);
      }
      if (i == 5) {
        if (c.pi != null) c.pi.designatedCell = sc.led;
        c.feederSim.refill(phaseIndex == 0 ? sc.half.initialBalls : previousHopperBalls(runDir, phaseIndex));
        ph.setup.accept(c);
      }
      c.step();
      rec.sample("DISABLED", (i - 50) * SimContext.DT);
    }
    checkSettings(c, sc, ph);

    // ---- 自動 ----
    SimContext.setMode(true, true);
    List<Timed> pending = new ArrayList<>(ph.actions);
    List<SimScenarios.Trigger> triggers = new ArrayList<>(ph.triggers);
    int autoSteps = (int) Math.round(ph.autoSec / SimContext.DT);
    for (int i = 0; i < autoSteps; i++) {
      double t = i * SimContext.DT;
      for (var it = pending.iterator(); it.hasNext(); ) {
        Timed a = it.next();
        if (t >= a.tSec() - 1e-9) {
          a.action().accept(c);
          rec.events.add(new SimRecorder.Event(t, "AUTO", "故障注入", a.label()));
          it.remove();
        }
      }
      c.step();
      rec.sample("AUTO", (i + 1) * SimContext.DT);
      for (var it = triggers.iterator(); it.hasNext(); ) {
        SimScenarios.Trigger trig = it.next();
        if (trig.when().test(c)) {
          trig.action().accept(c);
          rec.events.add(new SimRecorder.Event((i + 1) * SimContext.DT, "AUTO", "故障注入", trig.label()));
          it.remove();
        }
      }
    }

    if (!ph.powerCutAfterAuto) {
      // ---- 手動：第 1 秒起按住 RT（自動瞄準＋連發），放開後按一下 B（全部停） ----
      SimContext.setMode(true, false);
      int teleopSteps = (int) Math.round(ph.teleopSec / SimContext.DT);
      int rtStart = 50;
      int rtEnd = rtStart + (int) Math.round(ph.teleopHoldRtSec / SimContext.DT);
      for (int i = 0; i < teleopSteps; i++) {
        if (i == rtStart && ph.teleopHoldRtSec > 0.0) c.setRightTrigger(1.0);
        if (i == rtEnd) c.setRightTrigger(0.0);
        if (i == rtEnd + 25) c.setBButton(true);
        if (i == rtEnd + 30) c.setBButton(false);
        c.step();
        rec.sample("TELEOP", ph.autoSec + (i + 1) * SimContext.DT);
      }
      SimContext.setMode(false, false);
      for (int i = 0; i < 25; i++) {
        c.step();
        rec.sample("DISABLED", ph.autoSec + ph.teleopSec + (i + 1) * SimContext.DT);
      }
    }

    if (SimContext.REAL_PI) {
      System.out.printf("照真實時間跑：模擬時鐘最多比牆上的時鐘慢 %.1f ms%n", c.maxRealTimeLagMicros() / 1000.0);
    }
    rec.write(runDir);
    robot.endCompetition();
    robotThread.join(5000);
    Thread.sleep(300); // 進度存檔是背景執行緒寫的
    if (rec.failedChecks > 0) {
      // 主控台只印 ASCII（見 main）；哪一項沒過寫在 phaseN.md 的「檢查」
      throw new IllegalStateException(
          rec.failedChecks + " check(s) failed, see " + runDir.resolve("phase" + phaseIndex + ".md"));
    }
  }

  /** 對接測試：disable 著等真的 Pi（視覺 Pi，-Pwhich=nav 時定位避障 Pi）連上（heartbeat 有在跳），最多等 tel.pi.waitSec 秒（預設 60）；沒連上照樣跑（離線的備援）。 */
  private static void waitForVisionPi(SimContext c, SimRecorder rec) {
    double maxSec = Double.parseDouble(System.getProperty("tel.pi.waitSec", "60"));
    // -Pwhich=nav（11/12）：等定位避障 Pi
    String name = SimScenarios.realNavPi() ? "定位避障 Pi" : "視覺 Pi";
    String key = SimScenarios.realNavPi() ? "Perception/NavPiOnline" : "Perception/VisionPiOnline";
    System.out.println("等 " + name + " 連上（NT server 在這台電腦的 5810 埠）…");
    int steps = 0;
    while (!SimRecorder.bool(SimContext.loggerEntry(), key)) {
      if (steps * SimContext.DT >= maxSec) {
        System.out.printf("%s %.0f 秒都沒連上：照離線的備援跑%n", name, maxSec);
        rec.piOnlineAfterSec = -1.0;
        return;
      }
      c.step();
      steps++;
    }
    rec.piOnlineAfterSec = steps * SimContext.DT;
    System.out.printf("%s 連上了（等了 %.1f 秒）%n", name, steps * SimContext.DT);
    if (SimScenarios.realNavPi()) {
      // 定位避障 Pi 的 Nav2 要等 TF odom → base_link（nav_bridge 收到這裡送的 /rio/odom 才有）才開得完：disable 著再送一陣子
      // 里程計（tel.pi.settleSec，預設 20 s），不然開賽第一段 Nav2 還沒開好、改走直線
      double settle = Double.parseDouble(System.getProperty("tel.pi.settleSec", "20"));
      System.out.printf("再等 %.0f 秒（Nav2 開好）%n", settle);
      for (int i = 0; i * SimContext.DT < settle; i++) {
        c.step();
      }
    }
  }

  /** 斷電重開的下一段：儲球道裡是上一段結束時實際剩下的球。 */
  private static int previousHopperBalls(Path runDir, int phaseIndex) throws IOException {
    Properties prev = new Properties();
    try (var r =
        Files.newBufferedReader(
            runDir.resolve("phase" + (phaseIndex - 1) + ".properties"), StandardCharsets.UTF_8)) {
      prev.load(r);
    }
    return Integer.parseInt(prev.getProperty("hopperBalls", "0"));
  }

  /** 確認儀表板的選擇真的生效了（選項名稱打錯的話會默默用預設值）。 */
  private static void checkSettings(SimContext c, Scenario sc, Phase ph) {
    Side side = sc.leftSide ? Side.LEFT : Side.RIGHT;
    LoggedDashboardChooser<Command> chooser = SimContext.get(c.container, "autoChooser");
    String autoName = chooser.get() == null ? "null" : chooser.get().getName();
    String expectedAuto = ph.autoChoice.equals(SimScenarios.AUTO_RESUME) ? "MatchAuto(RESUME)" : "MatchAuto(NORMAL)";
    if (c.settings.getHalf() != sc.half || c.settings.getSide() != side || !autoName.equals(expectedAuto)) {
      throw new IllegalStateException(
          "儀表板設定沒有生效：" + c.settings.getHalf() + " " + c.settings.getSide() + " " + autoName);
    }
  }

  // ======================= 總表 =======================

  private static void writeSummary(Path outRoot, List<Scenario> scenarios) throws IOException {
    StringBuilder sb = new StringBuilder("# 無頭比賽模擬總表\n\n");
    sb.append("| # | 情境 | 到點 (s) | 開車 | 指定格 | 自動射出 | 手動射出 | 估計命中 | 估計分數 | 最後一顆 (s) | 重瞄／卡球／跳過 | 警告 | 停止原因 |\n");
    sb.append("|---|---|---|---|---|---|---|---|---|---|---|---|---|\n");
    for (Scenario sc : scenarios) {
      Path runDir = outRoot.resolve(String.format("run-%02d", sc.id));
      List<Properties> phases = new ArrayList<>();
      for (int p = 0; p < sc.phases.size(); p++) {
        Path f = runDir.resolve("phase" + p + ".properties");
        if (!Files.exists(f)) break;
        Properties prop = new Properties();
        try (var r = Files.newBufferedReader(f, StandardCharsets.UTF_8)) {
          prop.load(r);
        }
        phases.add(prop);
      }
      if (phases.isEmpty()) {
        sb.append("| ").append(sc.id).append(" | ").append(sc.title).append(" | 失敗 |||||||||||\n");
        continue;
      }
      // 多段（斷電重開）：命中、射出數加總，分數用加總後的命中算
      int[] gridHits = new int[ShotTarget.values().length];
      int telLit = 0;
      int autoShots = 0;
      int teleopShots = 0;
      int hits = 0;
      int reaims = 0;
      int jams = 0;
      int skips = 0;
      int warnings = 0;
      StringBuilder arrival = new StringBuilder();
      StringBuilder drive = new StringBuilder();
      for (Properties p : phases) {
        for (ShotTarget t : ShotTarget.values()) {
          if (!t.isTel()) gridHits[t.ordinal()] += i(p, "gridHits." + t.name());
        }
        telLit += i(p, "telLitHits");
        autoShots += i(p, "autoShots");
        teleopShots += i(p, "teleopShots");
        hits += i(p, "hits");
        reaims += i(p, "reaims");
        jams += i(p, "jamClears");
        skips += i(p, "aimTimeouts");
        warnings += i(p, "warnings");
        if (arrival.length() > 0) arrival.append("／");
        arrival.append(p.getProperty("arrivalSec"));
        if (!p.getProperty("arrivalTarget", "射擊點").equals("射擊點")) {
          arrival.append("（").append(p.getProperty("arrivalTarget")).append("）");
        }
        if (drive.length() > 0) drive.append("／");
        String reason = p.getProperty("fallbackReason", "");
        boolean nav2 = "true".equals(p.getProperty("usedNav2"));
        drive.append(nav2 ? (reason.isEmpty() ? "Nav2" : "Nav2→保底") : "保底");
        if (!reason.isEmpty()) {
          drive.append("（").append(reason).append("）");
        }
      }
      Properties last = phases.get(phases.size() - 1);
      int score = SimRecorder.score(sc.half, gridHits, telLit);
      sb.append("| ").append(sc.id).append(" | ").append(sc.title).append(" | ").append(arrival)
          .append(" | ").append(drive).append(" | ").append(last.getProperty("designated"))
          .append(" | ").append(autoShots).append(" | ").append(teleopShots).append(" | ").append(hits)
          .append(" | ").append(score).append("／").append(SimRecorder.maxScore(sc.half))
          .append(" | ").append(last.getProperty("lastAutoShotSec")).append(" | ").append(reaims)
          .append("／").append(jams).append("／").append(skips).append(" | ").append(warnings)
          .append(" | ").append(last.getProperty("planStopReason")).append(" |\n");
    }
    // 有設檢查的情境（SimScenarios 的 check）：過了幾項
    StringBuilder checks = new StringBuilder();
    for (Scenario sc : scenarios) {
      Path runDir = outRoot.resolve(String.format("run-%02d", sc.id));
      for (int p = 0; p < sc.phases.size(); p++) {
        if (sc.phases.get(p).checks.isEmpty()) continue;
        Properties prop = new Properties();
        Path f = runDir.resolve("phase" + p + ".properties");
        if (Files.exists(f)) {
          try (var r = Files.newBufferedReader(f, StandardCharsets.UTF_8)) {
            prop.load(r);
          }
        }
        int total = sc.phases.get(p).checks.size();
        int failed = prop.containsKey("checks.failed") ? i(prop, "checks.failed") : total;
        checks.append(checks.length() > 0 ? "、" : "").append("情境 ").append(sc.id)
            .append(failed == 0 ? " ✓ " : " ✗ ").append(total - failed).append("／").append(total);
      }
    }
    if (checks.length() > 0) {
      sb.append("\n檢查（沒過的項目見 run-XX/phaseN.md 的「檢查」）：").append(checks).append("\n");
    }
    sb.append("\n各情境的事件、每顆球的細節在 run-XX/phaseN.md；phaseN.wpilog 可以用 AdvantageScope 開。\n");
    Files.writeString(outRoot.resolve("summary.md"), sb, StandardCharsets.UTF_8);
  }

  private static int i(Properties p, String key) {
    try {
      return Integer.parseInt(p.getProperty(key, "0").trim());
    } catch (NumberFormatException e) {
      return 0;
    }
  }

  private static void deleteRecursively(Path dir) throws IOException {
    if (!Files.exists(dir)) return;
    try (Stream<Path> walk = Files.walk(dir)) {
      for (Path p : walk.sorted(Comparator.reverseOrder()).toList()) {
        Files.delete(p);
      }
    }
  }
}
