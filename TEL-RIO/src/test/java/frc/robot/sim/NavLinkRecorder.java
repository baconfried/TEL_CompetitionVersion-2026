package frc.robot.sim;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import frc.robot.MatchSettings.Half;
import frc.robot.auto.AutoConstants;
import frc.robot.util.LidarPoseGate;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.LogTable.LogValue;

/**
 * 對接測試（-PrealPi -Pwhich=nav，11/12 加的）：roboRIO 從真的定位避障 Pi 收到什麼、怎麼用。Pi 上跑真的 nav_bridge、AMCL、Nav2、
 * 對手追蹤，掃描是 fake_scan 照 Pi 收到的 /rio/odom 和這裡的真值合成的（TEL-NAV 的 scripts/rio_link_test.sh）。
 *
 * <ul>
 *   <li>每一筆 /pi/lidar/pose：收到時多舊（現在 − 擷取時間）、跟擷取時間那一刻的真值差多少；車子在動的那些再算「沿著移動方向的誤差
 *       ÷ 速度」＝時間戳差了幾 ms（Pi 的時間換算、掃描時間戳一路對不對）。LidarPoseGate 收了幾成。
 *   <li>每一次開往射擊點（DriveToShootingPointCommand）：有沒有用 Nav2、有沒有改走直線（原因）、有沒有逾時（逾時算「注意」）。
 *   <li>定位避障 Pi 在不在線；下半場的對手資料新不新、多舊（OpponentGuard 的延遲補償）。
 *   <li>最後照條件（tel.pi.stopAt：開賽幾秒停掉 Pi）判斷 OK／NG，寫進 phaseN.md；每一筆 LiDAR 位姿寫進 phaseN_lidar.csv。
 * </ul>
 */
final class NavLinkRecorder implements LinkRecorder {
  /** LidarPoseGate 的 maxAgeSec：比這個舊的 roboRIO 不收。 */
  static final double GATE_MAX_AGE_SEC = 0.25;

  /** 超過 GATE_MAX_AGE_SEC 的比例上限（TEL-NAV amcl_test.sh 的門檻）。 */
  static final double MAX_OLD_FRACTION = 0.05;

  /** 停著（< 0.05 m/s）的誤差中位數、在動的 95% 誤差：超過只是「注意」（AMCL 的準度在 TEL-NAV 的 amcl_test.sh 量）。 */
  static final double STILL_MEDIAN_M = 0.03;

  static final double MOVING_P95_M = 0.10;

  /** 時間戳偏差（ms）：TEL-NAV 的 amcl_test.sh 量到 +7 ms；超過 WARN 注意、超過 BAD NG（時間換算錯了）。 */
  static final double BIAS_WARN_MS = 20.0;

  static final double BIAS_BAD_MS = 40.0;

  /** 融合後的位姿跟真值差超過這個（m）就是 NG（模擬裡里程計就是真值，LiDAR 只會把它拉歪）。 */
  static final double MAX_FUSED_ERROR_M = 0.30;

  record LidarRow(
      double tSec,
      String mode,
      String phase,
      double ageSec,
      double errX,
      double errY,
      double errThetaRad,
      double sigmaXY,
      double vx,
      double vy) {}

  /** DriveToShootingPointCommand 逾時（AutoConstants.driveTimeoutSec）結束時寫的 Auto/Warning（跟 Stage DONE 同一圈）。 */
  static final String DRIVE_TIMEOUT_WARNING = "開到射擊點逾時，從目前位置開始射";

  record DriveRow(
      double startSec,
      Pose2d from,
      Pose2d to,
      boolean usedNav2,
      String fallback,
      double fallbackSec,
      double endSec,
      boolean timedOut) {}

  record Check(String level, String text) {}

  private final SimContext c;
  private final double stopAtSec;
  private final TimeInterpolatableBuffer<Pose2d> truthHistory = TimeInterpolatableBuffer.createBuffer(2.0);
  final List<LidarRow> lidar = new ArrayList<>();
  final List<DriveRow> drives = new ArrayList<>();
  private final Map<String, Double> gateCounts = new LinkedHashMap<>();
  private final Set<String> navStatuses = new LinkedHashSet<>();

  double firstOfflineAuto = Double.NaN;
  int offlineStepsBeforeStop = 0;
  double firstOfflineBeforeStop = Double.NaN;
  int autoStepsBeforeStop = 0;
  double maxFusedErr = 0.0;
  double maxFusedErrAt = 0.0;
  int phaseChanges = 0;
  int opponentSteps = 0;
  int opponentFreshSteps = 0;
  int opponentNonEmptySteps = 0;
  final List<Double> opponentLatency = new ArrayList<>();
  private String lastPublished = "";
  private String lastStage = "DONE";
  private double driveStart = Double.NaN;
  private Pose2d driveFrom = Pose2d.kZero;
  private Pose2d lastTruth = Pose2d.kZero;
  int driveSteps = 0;
  private boolean driveNav2 = false;
  private String driveFallback = "";
  private double driveFallbackSec = Double.NaN;

  NavLinkRecorder(SimContext c) {
    this.c = c;
    String stop = System.getProperty("tel.pi.stopAt", "");
    this.stopAtSec = stop.isEmpty() ? Double.NaN : Double.parseDouble(stop);
  }

  private boolean beforeStop(double tSec) {
    return Double.isNaN(stopAtSec) || tSec < stopAtSec;
  }

  @Override
  public void sample(LogTable log, String mode, double tSec, String autoPhase) {
    double now = log.getTimestamp() / 1e6;
    Pose2d truth = c.drive.getOdometryOnlyPose();
    truthHistory.addSample(now, truth);

    // ---- 這個迴圈收到的 /pi/lidar/pose ----
    double[] ts = doubles(log, "Perception/LidarTimestamps");
    double[] xs = doubles(log, "Perception/LidarX");
    double[] ys = doubles(log, "Perception/LidarY");
    double[] ths = doubles(log, "Perception/LidarTheta");
    double[] sxs = doubles(log, "Perception/LidarSigmaX");
    double[] sys = doubles(log, "Perception/LidarSigmaY");
    int n = Math.min(Math.min(ts.length, xs.length), Math.min(ys.length, ths.length));
    for (int i = 0; i < n; i++) {
      Optional<Pose2d> t0 = truthHistory.getSample(ts[i]);
      Optional<Pose2d> t1 = truthHistory.getSample(ts[i] + 0.02);
      if (t0.isEmpty()) continue;
      Pose2d p = t0.get();
      double vx = t1.isPresent() ? (t1.get().getX() - p.getX()) / 0.02 : 0.0;
      double vy = t1.isPresent() ? (t1.get().getY() - p.getY()) / 0.02 : 0.0;
      double sig = i < sxs.length && i < sys.length ? Math.max(sxs[i], sys[i]) : Double.NaN;
      lidar.add(
          new LidarRow(
              tSec, mode, autoPhase, now - ts[i], xs[i] - p.getX(), ys[i] - p.getY(),
              MathUtil.angleModulus(ths[i] - p.getRotation().getRadians()), sig, vx, vy));
    }

    // ---- LidarPoseGate 的累計（LidarGate/<結果> = 到現在為止幾筆） ----
    for (LidarPoseGate.Result r : LidarPoseGate.Result.values()) {
      if (SimRecorder.value(log, "LidarGate/" + r.name()) != null) {
        gateCounts.put(r.name(), SimRecorder.num(log, "LidarGate/" + r.name()));
      }
    }

    // ---- 在不在線、融合後的位姿、對手 ----
    boolean online = SimRecorder.bool(log, "Perception/NavPiOnline");
    String status = SimRecorder.str(log, "Perception/NavStatus");
    if (!status.isEmpty()) navStatuses.add(status);
    if (mode.equals("AUTO")) {
      if (!online && Double.isNaN(firstOfflineAuto)) firstOfflineAuto = tSec;
      if (beforeStop(tSec)) {
        autoStepsBeforeStop++;
        if (!online) {
          offlineStepsBeforeStop++;
          if (Double.isNaN(firstOfflineBeforeStop)) firstOfflineBeforeStop = tSec;
        }
        double err = c.drive.getPose().getTranslation().getDistance(truth.getTranslation());
        if (err > maxFusedErr) {
          maxFusedErr = err;
          maxFusedErrAt = tSec;
        }
        if (c.settings.getHalf() == Half.SECOND) {
          opponentSteps++;
          if (SimRecorder.bool(log, "Perception/OpponentDataFresh")) opponentFreshSteps++;
          if (SimRecorder.num(log, "Perception/OpponentCount") > 0) {
            opponentNonEmptySteps++;
            opponentLatency.add(SimRecorder.num(log, "Perception/OpponentsLatencySec"));
          }
        }
      }
    }

    // ---- 每一次開往射擊點 ----
    String stage = SimRecorder.str(log, "Auto/Drive/Stage");
    if (!stage.isEmpty()) {
      boolean active = !stage.equals("DONE");
      boolean wasActive = !lastStage.equals("DONE");
      if (active && !wasActive) {
        driveStart = tSec;
        driveFrom = truth;
        driveNav2 = false;
        driveFallback = "";
        driveFallbackSec = Double.NaN;
      }
      if (active) {
        driveNav2 |= SimRecorder.bool(log, "Auto/Drive/UsedNav2");
        String fb = SimRecorder.str(log, "Auto/Drive/FallbackReason");
        if (!fb.isEmpty()) {
          if (driveFallback.isEmpty()) driveFallbackSec = tSec;
          driveFallback = fb;
        }
      }
      if (!active && wasActive) {
        // 逾時：DriveToShootingPointCommand.end() 在同一圈寫 Auto/Warning（只有 MatchAuto 用這個指令，一場只開一次）
        boolean timedOut = DRIVE_TIMEOUT_WARNING.equals(SimRecorder.str(log, "Auto/Warning"));
        drives.add(
            new DriveRow(driveStart, driveFrom, truth, driveNav2, driveFallback, driveFallbackSec, tSec, timedOut));
      }
      lastStage = stage;
    }
    lastTruth = truth;
    if (mode.equals("AUTO") && beforeStop(tSec) && "DRIVE".equals(autoPhase)) driveSteps++;

    String published = SimRecorder.str(log, "Perception/PublishedPhase");
    if (!published.isEmpty() && !published.equals(lastPublished)) {
      phaseChanges++;
      lastPublished = published;
    }
  }

  // ======================= 結果 =======================

  @Override
  public String write(Path dir, String prefix, Map<String, String> m, SimRecorder rec) throws IOException {
    if (!lastStage.equals("DONE") && !Double.isNaN(driveStart)) {
      drives.add(
          new DriveRow(driveStart, driveFrom, lastTruth, driveNav2, driveFallback, driveFallbackSec, Double.NaN, false));
    }
    List<Check> checks = new ArrayList<>();
    StringBuilder md = new StringBuilder("\n## 定位避障 Pi 對接（-PrealPi -Pwhich=nav）\n\n");

    // ---- 連線 ----
    if (rec.piOnlineAfterSec >= 0.0) {
      checks.add(ok(String.format(Locale.ROOT, "disable 時連上（NT 開好後 %.1f s 看到 /pi/heartbeat）", rec.piOnlineAfterSec)));
    } else {
      checks.add(ng("disable 時一直沒連上（SSH 反向通道、nav_bridge 的 nt_server:=127.0.0.1？）"));
    }
    String until = Double.isNaN(stopAtSec) ? "整個自動期間" : String.format(Locale.ROOT, "自動開始到 %.1f s（停掉 Pi）", stopAtSec);
    checks.add(
        offlineStepsBeforeStop == 0
            ? ok("Perception/NavPiOnline " + until + "都是 true")
            : ng(String.format(
                Locale.ROOT, "%s有 %d 個迴圈離線（第一次 %.2f s）", until, offlineStepsBeforeStop, firstOfflineBeforeStop)));
    if (!Double.isNaN(stopAtSec)) {
      double after = firstOfflineAuto - stopAtSec;
      if (Double.isNaN(firstOfflineAuto)) {
        checks.add(ng("停掉 Pi 之後一直沒判斷離線（Pi 有沒有真的停？）"));
      } else {
        String text = String.format(Locale.ROOT, "停掉 Pi（%.1f s）後 %.2f s 判斷離線（heartbeat 0.5 s 沒變）", stopAtSec, after);
        checks.add(after >= 0.0 && after <= 2.0 ? ok(text) : ng(text));
      }
    }

    // ---- LiDAR 位姿 ----
    List<LidarRow> used = new ArrayList<>();
    for (LidarRow r : lidar) {
      if (r.mode().equals("AUTO") && beforeStop(r.tSec())) used.add(r);
    }
    m.put("navLink.lidarSamples", Integer.toString(used.size()));
    double autoSec = autoStepsBeforeStop * SimContext.DT;
    if (used.isEmpty()) {
      checks.add(ng("自動期間（停掉 Pi 之前）一筆 /pi/lidar/pose 都沒收到（AMCL 沒開好？掃描、TF 有沒有？）"));
    } else {
      int driveRows = 0;
      for (LidarRow r : used) {
        if ("DRIVE".equals(r.phase())) driveRows++;
      }
      double driveSec = driveSteps * SimContext.DT;
      double rate = driveSec > 0 ? driveRows / driveSec : 0.0;
      String rateText =
          String.format(
              Locale.ROOT,
              "自動期間收到 /pi/lidar/pose %d 筆（平均 %.1f Hz；AMCL 只在車子動、AIM／SHOOT 時更新）；開車（DRIVE）時 %.1f Hz",
              used.size(), autoSec > 0 ? used.size() / autoSec : 0.0, rate);
      checks.add(driveSec <= 0 || rate >= 7.0 ? ok(rateText) : warn(rateText));
      List<Double> ages = new ArrayList<>();
      int old = 0;
      for (LidarRow r : used) {
        ages.add(r.ageSec());
        if (r.ageSec() > GATE_MAX_AGE_SEC) old++;
      }
      double oldFrac = (double) old / used.size();
      String ageText =
          String.format(
              Locale.ROOT,
              "收到時是擷取時間之後 %.0f ms（中位數；95%% %.0f、最大 %.0f ms）；超過 %.0f ms（LidarPoseGate 不收）%.1f%%",
              median(ages) * 1000, percentile(ages, 0.95) * 1000, Collections.max(ages) * 1000,
              GATE_MAX_AGE_SEC * 1000, oldFrac * 100);
      boolean future = Collections.min(ages) < -0.005;
      if (future) {
        checks.add(ng(ageText + "；有負的（擷取時間在未來：時間換算錯了）"));
      } else {
        checks.add(oldFrac <= MAX_OLD_FRACTION ? ok(ageText) : ng(ageText));
      }
      List<Double> still = new ArrayList<>();
      List<Double> moving = new ArrayList<>();
      List<Double> biasMs = new ArrayList<>();
      double maxTh = 0.0;
      for (LidarRow r : used) {
        double e = Math.hypot(r.errX(), r.errY());
        double v = Math.hypot(r.vx(), r.vy());
        maxTh = Math.max(maxTh, Math.abs(r.errThetaRad()));
        if (v < 0.05) {
          still.add(e);
        } else {
          moving.add(e);
          if (v > 0.5) {
            // 沿著移動方向的誤差 ÷ 速度（跟 TEL-NAV amcl_test.sh 一樣）：正的 = 位姿比擷取時間那一刻的真值超前（擷取時間標得太早）
            biasMs.add((r.errX() * r.vx() + r.errY() * r.vy()) / (v * v) * 1000.0);
          }
        }
      }
      if (!still.isEmpty()) {
        String t = String.format(Locale.ROOT, "停著的誤差：中位數 %.1f cm、最大 %.1f cm（%d 筆）", median(still) * 100,
            Collections.max(still) * 100, still.size());
        checks.add(median(still) <= STILL_MEDIAN_M ? ok(t) : warn(t));
      }
      if (!moving.isEmpty()) {
        String t = String.format(Locale.ROOT, "在動的誤差：中位數 %.1f cm、95%% %.1f cm（%d 筆）；θ 最大 %.1f°", median(moving) * 100,
            percentile(moving, 0.95) * 100, moving.size(), Math.toDegrees(maxTh));
        checks.add(percentile(moving, 0.95) <= MOVING_P95_M ? ok(t) : warn(t));
      }
      if (biasMs.size() >= 10) {
        double b = median(biasMs);
        String t = String.format(Locale.ROOT, "時間戳偏差 %+.0f ms（位姿實際的時間 − 標的擷取時間＝沿著移動方向的誤差 ÷ 速度，0.5 m/s 以上的 %d 筆；TEL-NAV amcl_test.sh 量到 +7 ms）",
            b, biasMs.size());
        checks.add(Math.abs(b) <= BIAS_WARN_MS ? ok(t) : Math.abs(b) <= BIAS_BAD_MS ? warn(t) : ng(t + "：時間換算或掃描的時間戳錯了"));
      }
    }
    double accepted = 0.0;
    double total = 0.0;
    StringBuilder gate = new StringBuilder();
    for (var e : gateCounts.entrySet()) {
      total += e.getValue();
      if (e.getKey().startsWith("ACCEPTED_")) accepted += e.getValue();
      if (e.getValue() > 0) gate.append(gate.length() == 0 ? "" : "、").append(e.getKey()).append(' ').append(SimRecorder.f0(e.getValue()));
    }
    if (total > 0) {
      String t = String.format(Locale.ROOT, "LidarPoseGate 收了 %.0f%%（%s）", accepted / total * 100, gate);
      checks.add(accepted / total >= 0.5 ? ok(t) : warn(t));
    }
    String fused = String.format(Locale.ROOT, "融合後的位姿跟真值最多差 %.1f cm（%.1f s；模擬裡里程計就是真值，LiDAR 只會把它拉歪）",
        maxFusedErr * 100, maxFusedErrAt);
    checks.add(maxFusedErr <= MAX_FUSED_ERROR_M ? ok(fused) : ng(fused));

    // ---- Nav2 ----
    List<DriveRow> before = new ArrayList<>();
    for (DriveRow d : drives) {
      if (beforeStop(d.startSec())) before.add(d);
    }
    if (before.isEmpty()) {
      checks.add(ng("停掉 Pi 之前沒有開往射擊點（DriveToShootingPointCommand 沒跑？）"));
    }
    for (DriveRow d : drives) {
      String t = String.format(Locale.ROOT, "%.2f s 開車 (%.2f, %.2f) → (%.2f, %.2f)：%s%s%s", d.startSec(), d.from().getX(),
          d.from().getY(), d.to().getX(), d.to().getY(),
          d.usedNav2() ? "用了 Nav2" : "沒用 Nav2",
          d.fallback().isEmpty() ? "" : String.format(Locale.ROOT, "，%.2f s 改走直線（%s）", d.fallbackSec(), d.fallback()),
          Double.isNaN(d.endSec()) ? "（還沒結束）" : String.format(Locale.ROOT, "，%.1f s", d.endSec() - d.startSec()));
      Check check;
      if (!beforeStop(d.startSec())) {
        check = d.fallback().isEmpty() ? warn(t + "（停掉 Pi 之後應該改走直線）") : ok(t + "（停掉 Pi 之後，改走直線是對的）");
      } else if (!d.fallback().isEmpty() && !beforeStop(d.fallbackSec())) {
        // 停掉 Pi 時 Nav2 先回報失敗（bt_navigator 關掉時 abort）或 heartbeat 停了：都會改走直線
        check = ok(t + "（停掉 Pi 之後改走直線，對的）");
      } else {
        check = d.usedNav2() && d.fallback().isEmpty() ? ok(t) : ng(t);
      }
      if (d.timedOut() && check.level().equals("OK  ")) {
        // 11/12：Nav2 從左邊起始框開得慢，10 s 逾時、還沒到射擊點就開始射（TEL-NAV HANDOFF「待確認」）。照樣算 PASS，但要看得到
        check = warn(check.text() + String.format(Locale.ROOT, "；**開到射擊點逾時**（%.0f s，AutoConstants.driveTimeoutSec），"
            + "從停下來的地方開始射（Nav2 太慢？）", AutoConstants.driveTimeoutSec));
      }
      checks.add(check);
    }
    checks.add(new Check("     ", "Perception/NavStatus 出現過：" + navStatuses));

    // ---- 對手（下半場） ----
    if (opponentSteps > 0) {
      double fresh = (double) opponentFreshSteps / opponentSteps;
      String t = String.format(Locale.ROOT, "下半場對手資料新的（OpponentDataFresh）%.0f%% 的迴圈；有對手的迴圈 %d 個", fresh * 100,
          opponentNonEmptySteps);
      checks.add(fresh >= 0.95 ? ok(t) : ng(t + "：/pi/opponents 停了？（opponent_tracker）"));
      if (!opponentLatency.isEmpty()) {
        checks.add(new Check("     ", String.format(Locale.ROOT, "對手資料收到時多舊 中位數 %.0f ms（OpponentGuard 會補償）",
            median(opponentLatency) * 1000)));
      }
    }

    // ---- 射擊 ----
    int autoShots = 0;
    for (SimRecorder.Shot s : rec.shots) {
      if (s.mode().equals("AUTO")) autoShots++;
    }
    checks.add(autoShots >= 1 ? ok("自動射出 " + autoShots + " 顆（視覺 Pi 沒接：不射 TEL、只用幾何目標角）")
        : ng("自動期間一顆都沒射（沒開到射擊點？）"));
    checks.add(new Check("     ", "/rio/phase 換了 " + phaseChanges + " 次（Perception/PublishedPhase）"));

    // ---- 寫出 ----
    int ngCount = 0;
    int warnCount = 0;
    StringBuilder list = new StringBuilder();
    for (Check ch : checks) {
      if (ch.level().equals("NG  ")) ngCount++;
      if (ch.level().equals("注意")) warnCount++;
      list.append("- ").append(ch.level().trim().isEmpty() ? "" : "**" + ch.level().trim() + "** ").append(ch.text())
          .append('\n');
    }
    m.put("piLink.ng", Integer.toString(ngCount));
    m.put("piLink.warnings", Integer.toString(warnCount));
    m.put("piLink.firstOfflineAutoSec", Double.isNaN(firstOfflineAuto) ? "" : SimRecorder.f2(firstOfflineAuto));
    m.put("piLink.phaseChanges", Integer.toString(phaseChanges));
    String head = ngCount == 0 ? "PASS" : "FAIL（" + ngCount + " 項 NG）";
    md.append("**").append(head).append("**").append(warnCount > 0 ? "（" + warnCount + " 項注意）" : "").append("\n\n")
        .append(list).append('\n');
    writeCsv(dir.resolve(prefix + "_lidar.csv"));
    System.out.println("對接測試：" + head);
    for (Check ch : checks) System.out.println(ch.level() + " " + ch.text());
    return md.toString();
  }

  private void writeCsv(Path file) throws IOException {
    StringBuilder sb = new StringBuilder("t,mode,phase,ageMs,errXcm,errYcm,errThetaDeg,sigmaXYcm,vx,vy\n");
    for (LidarRow r : lidar) {
      sb.append(
          String.format(
              Locale.ROOT, "%.2f,%s,%s,%.1f,%.2f,%.2f,%.3f,%.2f,%.3f,%.3f\n", r.tSec(), r.mode(), r.phase(),
              r.ageSec() * 1000.0, r.errX() * 100, r.errY() * 100, Math.toDegrees(r.errThetaRad()), r.sigmaXY() * 100,
              r.vx(), r.vy()));
    }
    Files.writeString(file, sb, StandardCharsets.UTF_8);
  }

  private static Check ok(String text) {
    return new Check("OK  ", text);
  }

  private static Check ng(String text) {
    return new Check("NG  ", text);
  }

  private static Check warn(String text) {
    return new Check("注意", text);
  }

  static double median(List<Double> values) {
    return percentile(values, 0.5);
  }

  static double percentile(List<Double> values, double q) {
    List<Double> s = new ArrayList<>(values);
    Collections.sort(s);
    if (s.isEmpty()) return Double.NaN;
    double pos = q * (s.size() - 1);
    int lo = (int) Math.floor(pos);
    int hi = Math.min(s.size() - 1, lo + 1);
    return s.get(lo) + (s.get(hi) - s.get(lo)) * (pos - lo);
  }

  private static double[] doubles(LogTable log, String key) {
    LogValue v = log.get(key);
    return v != null && v.type == LogTable.LoggableType.DoubleArray ? v.getDoubleArray() : new double[] {};
  }
}
