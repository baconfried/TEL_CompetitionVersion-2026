package frc.robot.sim;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.util.Units;
import frc.robot.FieldConstants;
import frc.robot.shooting.GridColumn;
import frc.robot.shooting.ShotTarget;
import frc.robot.util.AimHeadingTracker;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.EnumMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.LogTable.LogValue;

/**
 * 對接測試（-PrealPi）多記的：roboRIO 從真的視覺 Pi 收到什麼、怎麼用。{@link SimRecorder} 在 REAL_PI 時每個迴圈呼叫。
 *
 * <ul>
 *   <li>每一筆 /pi/vision/aim：收到時多舊（現在 − 拍照時間）、roboRIO 算的誤差（AimHeadingTracker 的「相機看到的 − 照位姿算的」）。
 *       另外照 TEL-PI 的幾何（fake_camera 就是照它畫的）和模擬的真值，算「Pi 應該量到多少偏角」：量到的減掉它＝殘差，在合成影像上
 *       應該約 0。殘差跟拍照當下的角速度成比例的話，代表時間戳差了「比例」那麼多秒（擬合出來）。
 *   <li>視覺 Pi 在不在線、指定格、相機修正有沒有用上、/rio/phase 換了幾次。
 *   <li>最後照條件（tel.pi.cell、tel.pi.yawError、tel.pi.stopAt）判斷 OK／NG，寫進 phaseN.md；aim 的每一筆寫進 phaseN_aim.csv。
 * </ul>
 */
final class PiLinkRecorder implements LinkRecorder {
  // TEL-PI 的 config/led_detector.yaml（相機位置、板子傾斜）★ 兩邊都是估計值，那邊改了這裡也要改
  static final double PI_CAMERA_X = 0.20;
  static final double PI_CAMERA_Y = 0.0;
  static final double PI_BOARD_TILT_DEG = 85.0;

  /** 角速度低於這個（rad/s）的幀拿來看殘差；高於 FIT_MIN_OMEGA 的拿來擬合時間差。 */
  static final double STILL_OMEGA = 0.1;

  static final double FIT_MIN_OMEGA = 0.2;

  /**
   * 偏角、修正量跟預測差多少算對（°）：跟 TEL-PI 的端到端測試一樣。合成影像上 FRC 模型量球的框中心，對某些洞有約 0.3° 的固定偏差
   * （10/31 實測左欄上排 +0.21～+0.36°）；要抓的是傾斜沒算（1.3°）、相機轉了（2°）、正負號錯這種。
   */
  static final double TOLERANCE_DEG = 0.5;

  record AimRow(
      double tSec,
      String mode,
      String phase,
      ShotTarget target,
      double yawRad,
      double captureSec,
      double ageSec,
      double errRad,
      double predYawRad,
      double predErrRad,
      double omegaAtCapture) {}

  record Check(String level, String text) {}

  private final SimContext c;
  private final int cell;
  private final double yawErrorDeg;
  private final double stopAtSec;

  private final TimeInterpolatableBuffer<Pose2d> truthHistory = TimeInterpolatableBuffer.createBuffer(2.0);
  final List<AimRow> aims = new ArrayList<>();
  private int badTargets = 0;

  // 每個迴圈的狀態
  final Set<Long> disabledDesignated = new LinkedHashSet<>();
  final Set<Long> autoDesignated = new LinkedHashSet<>();
  double firstOfflineAuto = Double.NaN;
  int offlineStepsBeforeStop = 0;
  double firstOfflineBeforeStop = Double.NaN;
  int shootingSteps = 0;
  int shootingStepsCameraUsed = 0;
  int cameraUsedAfterStop = 0;
  int onlineAimSteps = 0;
  int phaseChanges = 0;
  private String lastPublished = "";
  private final List<Boolean> onlineByStep = new ArrayList<>();
  private final List<Double> tByStep = new ArrayList<>();
  private final Map<ShotTarget, List<Double>> freshCorrections = new EnumMap<>(ShotTarget.class);
  private boolean shootingStarted = false;

  PiLinkRecorder(SimScenarios.Scenario scenario, SimContext c) {
    this.c = c;
    this.cell = scenario.led;
    this.yawErrorDeg = Double.parseDouble(System.getProperty("tel.pi.yawError", "0"));
    String stop = System.getProperty("tel.pi.stopAt", "");
    this.stopAtSec = stop.isEmpty() ? Double.NaN : Double.parseDouble(stop);
  }

  private boolean beforeStop(double tSec) {
    return Double.isNaN(stopAtSec) || tSec < stopAtSec;
  }

  /** 每個迴圈之後（SimRecorder.sample）。tSec = 自動開始後的秒數。 */
  @Override
  public void sample(LogTable log, String mode, double tSec, String autoPhase) {
    double now = log.getTimestamp() / 1e6;
    truthHistory.addSample(now, c.drive.getOdometryOnlyPose());

    // ---- 這個迴圈收到的 /pi/vision/aim ----
    long[] targets = longs(log, "Perception/AimTargets");
    double[] yaws = doubles(log, "Perception/AimYawRad");
    double[] stamps = doubles(log, "Perception/AimTimestamps");
    int n = Math.min(targets.length, Math.min(yaws.length, stamps.length));
    for (int i = 0; i < n; i++) {
      if (targets[i] < 0 || targets[i] >= ShotTarget.values().length) {
        badTargets++;
        continue;
      }
      ShotTarget target = ShotTarget.values()[(int) targets[i]];
      double tc = stamps[i];
      Pose2d est = c.drive.samplePoseAt(tc).orElse(c.drive.getPose());
      double err = cameraError(est, yaws[i], target);
      double pred = Double.NaN;
      double predErr = Double.NaN;
      Optional<Pose2d> truth = truthHistory.getSample(tc);
      if (truth.isPresent()) {
        pred = predictedPiYaw(truth.get(), target);
        predErr = cameraError(truth.get(), pred, target);
      }
      aims.add(new AimRow(tSec, mode, autoPhase, target, yaws[i], tc, now - tc, err, pred, predErr, yawRate(tc, now)));
    }

    // ---- 在線、指定格、相機修正 ----
    boolean online = SimRecorder.bool(log, "Perception/VisionPiOnline");
    long designated = Math.round(SimRecorder.num(log, "Perception/DesignatedCell"));
    String published = SimRecorder.str(log, "Perception/PublishedPhase");
    if (!published.equals(lastPublished)) {
      phaseChanges++;
      lastPublished = published;
    }
    if (mode.equals("DISABLED") && tSec <= 0.0) {
      disabledDesignated.add(designated);
      return;
    }
    if (!mode.equals("AUTO")) {
      return;
    }
    onlineByStep.add(online);
    tByStep.add(tSec);
    autoDesignated.add(designated);
    if (!online && Double.isNaN(firstOfflineAuto)) {
      firstOfflineAuto = tSec;
    }
    if (!online && beforeStop(tSec)) {
      offlineStepsBeforeStop++;
      if (Double.isNaN(firstOfflineBeforeStop)) firstOfflineBeforeStop = tSec;
    }

    // 射擊期間（第一次 AIM 到射完）：相機修正有沒有用上
    if (autoPhase.equals("AIM") || autoPhase.equals("SHOOT")) {
      shootingStarted = true;
      if (online && beforeStop(tSec)) onlineAimSteps++;
    }
    if (shootingStarted && !autoPhase.equals("DONE")) {
      boolean used = SimRecorder.bool(log, "Aim/CameraUsed");
      boolean held = SimRecorder.bool(log, "Aim/CameraHeld");
      if (beforeStop(tSec)) {
        shootingSteps++;
        if (used) shootingStepsCameraUsed++;
        String t = SimRecorder.str(log, "Shoot/Target");
        if (used && !held && !t.isEmpty()) {
          try {
            freshCorrections
                .computeIfAbsent(ShotTarget.valueOf(t), k -> new ArrayList<>())
                .add(SimRecorder.num(log, "Aim/CameraCorrectionDeg"));
          } catch (IllegalArgumentException e) {
            // 不是目標名稱（例如空的）
          }
        }
      } else if (tSec > stopAtSec + 2.5 && used) {
        cameraUsedAfterStop++; // 離線 0.5 s ＋ 沿用 1 s 之後還在用相機
      }
    }
  }

  /** AimHeadingTracker 的誤差：相機看到的方向 − 照這個位姿算的方向（rad）。 */
  private static double cameraError(Pose2d pose, double yawRad, ShotTarget target) {
    double measured = pose.getRotation().getRadians() + AimHeadingTracker.cameraMountYawRad + yawRad;
    return MathUtil.angleModulus(measured - AimHeadingTracker.expectedCameraBearing(pose, target));
  }

  /** TEL-PI 的洞（板子往後仰，越高越後面；aim_select.py 的 hole_centers）的水平位置。 */
  static Translation2d piHole(ShotTarget target) {
    double h = target.row.holeHeightMeters;
    return new Translation2d(
        FieldConstants.boardX + h / Math.tan(Math.toRadians(PI_BOARD_TILT_DEG)),
        FieldConstants.fieldCenterY + target.column.yOffsetMeters());
  }

  /** 照 TEL-PI 的幾何，這個位姿的 Pi 應該量到的偏角（相對相機朝向的水平方位角，往左為正；相機多轉 yawError）。 */
  private double predictedPiYaw(Pose2d pose, ShotTarget target) {
    Translation2d cam =
        pose.getTranslation().plus(new Translation2d(PI_CAMERA_X, PI_CAMERA_Y).rotateBy(pose.getRotation()));
    Translation2d to = piHole(target).minus(cam);
    return MathUtil.angleModulus(
        Math.atan2(to.getY(), to.getX())
            - pose.getRotation().getRadians()
            - Units.degreesToRadians(yawErrorDeg));
  }

  /** 拍照前後的角速度（真值，rad/s）。 */
  private double yawRate(double t, double now) {
    double t1 = t - 0.03;
    double t2 = Math.min(t + 0.03, now);
    if (t2 - t1 < 0.02) return Double.NaN;
    Optional<Pose2d> a = truthHistory.getSample(t1);
    Optional<Pose2d> b = truthHistory.getSample(t2);
    if (a.isEmpty() || b.isEmpty()) return Double.NaN;
    return MathUtil.angleModulus(b.get().getRotation().getRadians() - a.get().getRotation().getRadians()) / (t2 - t1);
  }

  // ======================= 結果 =======================

  /**
   * 判斷、寫 phaseN_aim.csv，把數字加進 m。回傳 phaseN.md 要插的段落。
   *
   * @param rec 這一段的 SimRecorder（事件、每顆球）
   */
  @Override
  public String write(Path dir, String prefix, Map<String, String> m, SimRecorder rec) throws IOException {
    List<Check> checks = new ArrayList<>();
    StringBuilder md = new StringBuilder("\n## 視覺 Pi 對接（-PrealPi）\n\n");

    // ---- 連線 ----
    if (rec.piOnlineAfterSec >= 0.0) {
      checks.add(ok(String.format(Locale.ROOT, "disable 時連上（NT 開好後 %.1f s 看到 heartbeat）", rec.piOnlineAfterSec)));
    } else {
      checks.add(ng("disable 時一直沒連上（SSH 反向通道、vision_bridge 的 nt_server:=127.0.0.1？）"));
    }
    String until = Double.isNaN(stopAtSec) ? "整個自動期間" : String.format(Locale.ROOT, "自動開始到 %.1f s（停掉 Pi）", stopAtSec);
    if (offlineStepsBeforeStop == 0) {
      checks.add(ok("Perception/VisionPiOnline " + until + "都是 true"));
    } else {
      checks.add(
          ng(String.format(
              Locale.ROOT, "%s有 %d 個迴圈離線（第一次 %.2f s）", until, offlineStepsBeforeStop, firstOfflineBeforeStop)));
    }
    if (!Double.isNaN(stopAtSec)) {
      double after = firstOfflineAuto - stopAtSec;
      String text = String.format(Locale.ROOT, "停掉 Pi（%.1f s）後 %.2f s 判斷離線", stopAtSec, after);
      if (Double.isNaN(firstOfflineAuto)) {
        checks.add(ng("停掉 Pi 之後一直沒判斷離線（Pi 有沒有真的停？）"));
      } else {
        checks.add(after >= 0.0 && after <= 2.0 ? ok(text + "（heartbeat 0.5 s 沒變）") : ng(text));
      }
    }

    // ---- 指定格 ----
    double decisionT = Double.NaN;
    String decided = "";
    for (SimRecorder.Event e : rec.events) {
      if (e.mode().equals("AUTO") && e.key().equals("Auto/Designated")) {
        decisionT = e.tSec();
        decided = e.value();
        break;
      }
    }
    boolean onlineAtDecision = !Double.isNaN(decisionT) && onlineAt(decisionT);
    String expected = cell >= 0 && cell <= 2 && onlineAtDecision ? GridColumn.values()[cell].label : "不知道";
    if (Double.isNaN(decisionT)) {
      checks.add(ng("自動期間沒有決定指定格（Auto/Designated 沒有出現：沒開到射擊點？）"));
    } else {
      String why =
          cell < 0 ? "fake_camera 都不亮"
              : onlineAtDecision ? "fake_camera 亮 " + cell
              : "決定時視覺 Pi 已經離線";
      String text =
          String.format(Locale.ROOT, "自動開始後 %.2f s 決定指定格：%s（%s，應該是 %s）", decisionT, decided, why, expected);
      checks.add(decided.equals(expected) ? ok(text) : ng(text));
    }
    Set<Long> allowed = new LinkedHashSet<>(List.of(-1L));
    if (cell >= 0 && cell <= 2) allowed.add((long) cell);
    List<Long> wrong = new ArrayList<>();
    for (long v : autoDesignated) {
      if (!allowed.contains(v)) wrong.add(v);
    }
    checks.add(
        wrong.isEmpty()
            ? ok("自動期間 Perception/DesignatedCell 只出現過 " + autoDesignated + "（沒有錯的格）")
            : ng("自動期間 Perception/DesignatedCell 出現錯的格 " + wrong + "（全部：" + autoDesignated + "）"));
    boolean staleBefore = false;
    for (long v : disabledDesignated) {
      if (v != -1) staleBefore = true;
    }
    if (staleBefore) {
      checks.add(warn("開賽前（disable）的 DesignatedCell 是 " + disabledDesignated + "：NT 上留著舊的值（每場開始 Pi 會先送 −1）"));
    } else {
      checks.add(ok("開賽前（disable）的 DesignatedCell 是 " + disabledDesignated));
    }

    // ---- TEL ----
    Map<GridColumn, Integer> tel = new EnumMap<>(GridColumn.class);
    for (SimRecorder.Shot s : rec.shots) {
      if (s.target().isTel()) tel.merge(s.target().column, 1, Integer::sum);
    }
    int telTotal = tel.values().stream().mapToInt(Integer::intValue).sum();
    if (expected.equals("不知道")) {
      checks.add(telTotal == 0 ? ok("沒射 TEL") : ng("指定格不知道，卻射了 TEL " + tel));
    } else {
      GridColumn col = GridColumn.values()[cell];
      boolean onlyLit = tel.keySet().stream().allMatch(k -> k == col);
      String text = "TEL 射了 " + telTotal + " 顆，都在" + col.label;
      checks.add(telTotal > 0 && onlyLit ? ok(text) : ng("TEL 應該只射" + col.label + "：" + tel));
    }

    // ---- 相機偏角 ----
    List<AimRow> used = new ArrayList<>();
    for (AimRow a : aims) {
      if (a.mode().equals("AUTO") && beforeStop(a.tSec())) used.add(a);
    }
    m.put("piLink.aimSamples", Integer.toString(aims.size()));
    m.put("piLink.aimBadTargets", Integer.toString(badTargets));
    if (used.isEmpty() && onlineAimSteps == 0) {
      checks.add(new Check("     ", "視覺 Pi 在線時沒有 AIM／SHOOT（停掉 Pi 時還沒開到射擊點），沒有 /pi/vision/aim 是對的"));
    } else if (used.isEmpty()) {
      checks.add(ng("自動期間（停掉 Pi 之前）一筆 /pi/vision/aim 都沒收到"));
    } else {
      List<Double> ages = new ArrayList<>();
      for (AimRow a : used) ages.add(a.ageSec() * 1000.0);
      Collections.sort(ages);
      double med = median(ages);
      String text =
          String.format(
              Locale.ROOT,
              "收到 %d 筆 /pi/vision/aim，收到時是拍照後 %.0f ms（中位數；%.0f–%.0f ms，roboRIO 只用 300 ms 內的）",
              used.size(), med, ages.get(0), ages.get(ages.size() - 1));
      boolean agesOk = ages.get(0) >= -50.0 && ages.get(ages.size() - 1) <= 500.0 && med >= 20.0 && med <= 300.0;
      checks.add(agesOk ? ok(text) : ng(text));
      m.put("piLink.ageMedianMs", SimRecorder.f1(med));
      m.put("piLink.ageMinMs", SimRecorder.f1(ages.get(0)));
      m.put("piLink.ageMaxMs", SimRecorder.f1(ages.get(ages.size() - 1)));
      if (badTargets > 0) checks.add(ng("目標編號不在 0–11 的 " + badTargets + " 筆"));

      // 殘差：量到的偏角 − 照 TEL-PI 的幾何和真值算的（車子幾乎沒在轉的幀）
      List<Double> still = new ArrayList<>();
      for (AimRow a : used) {
        if (!Double.isNaN(a.predYawRad()) && Math.abs(a.omegaAtCapture()) < STILL_OMEGA) {
          still.add(Math.toDegrees(MathUtil.angleModulus(a.yawRad() - a.predYawRad())));
        }
      }
      if (still.size() >= 5) {
        Collections.sort(still);
        double r = median(still);
        String t =
            String.format(
                Locale.ROOT,
                "偏角 − 照 TEL-PI 的幾何算的（車子沒在轉的 %d 筆）：中位數 %+.2f°（%+.2f° ~ %+.2f°）",
                still.size(), r, still.get(0), still.get(still.size() - 1));
        checks.add(Math.abs(r) <= TOLERANCE_DEG ? ok(t) : ng(t));
        m.put("piLink.residualMedianDeg", SimRecorder.f2(r));
      } else {
        checks.add(warn("車子沒在轉時的 aim 不到 5 筆，沒辦法看殘差"));
      }

      // 時間差：殘差 = a + ω × Δt（Δt > 0 = 送來的拍照時間比真的晚）
      List<double[]> fit = new ArrayList<>();
      for (AimRow a : used) {
        if (!Double.isNaN(a.predYawRad()) && Math.abs(a.omegaAtCapture()) >= FIT_MIN_OMEGA) {
          fit.add(new double[] {a.omegaAtCapture(), MathUtil.angleModulus(a.yawRad() - a.predYawRad())});
        }
      }
      if (fit.size() >= 10) {
        double dt = slope(fit);
        String t =
            String.format(
                Locale.ROOT,
                "時間戳：用車子在轉的 %d 筆擬合，送來的拍照時間比照位姿推的晚 %+.0f ms",
                fit.size(), dt * 1000.0);
        checks.add(Math.abs(dt) <= 0.02 ? ok(t) : ng(t + "（超過 ±20 ms：時間換算有問題）"));
        m.put("piLink.timeOffsetMs", SimRecorder.f1(dt * 1000.0));
      } else {
        checks.add(warn("車子在轉時的 aim 不到 10 筆，沒擬合時間差"));
      }

      // 每個目標：roboRIO 算的誤差（＝修正量的來源）跟照 TEL-PI 的幾何預測的
      md.append("| 目標 | 筆數 | roboRIO 算的誤差 中位數 | 照 TEL-PI 幾何預測 | 用上的修正（Aim/CameraCorrectionDeg）中位數 |\n");
      md.append("|---|---|---|---|---|\n");
      boolean corrOk = true;
      StringBuilder corrText = new StringBuilder();
      for (ShotTarget t : ShotTarget.values()) {
        List<Double> errs = new ArrayList<>();
        List<Double> preds = new ArrayList<>();
        for (AimRow a : used) {
          if (a.target() != t || Math.abs(a.omegaAtCapture()) >= STILL_OMEGA || Double.isNaN(a.predErrRad())) continue;
          errs.add(Math.toDegrees(a.errRad()));
          preds.add(Math.toDegrees(a.predErrRad()));
        }
        List<Double> corr = freshCorrections.getOrDefault(t, List.of());
        if (errs.isEmpty() && corr.isEmpty()) continue;
        double e = errs.isEmpty() ? Double.NaN : median(errs);
        double p = preds.isEmpty() ? Double.NaN : median(preds);
        double cc = corr.isEmpty() ? Double.NaN : median(corr);
        md.append(String.format(Locale.ROOT, "| %s | %d | %+.2f° | %+.2f° | %s |\n", t.label(), errs.size(), e, p,
            corr.isEmpty() ? "—" : String.format(Locale.ROOT, "%+.2f°（%d 個迴圈）", cc, corr.size())));
        if (!corr.isEmpty() && !Double.isNaN(p)) {
          double clampedPred = MathUtil.clamp(p, -2.5, 2.5);
          if (Math.abs(cc - clampedPred) > TOLERANCE_DEG) corrOk = false;
          if (corrText.length() > 0) corrText.append("、");
          corrText.append(String.format(Locale.ROOT, "%s %+.2f°（預測 %+.2f°）", t.label(), cc, clampedPred));
        }
      }
      md.append('\n');
      if (corrText.length() > 0) {
        String t = "用上的相機修正跟預測的一樣（±" + TOLERANCE_DEG + "°；預測＝TEL-PI 的洞 − roboRIO 的幾何 − 相機多轉的 "
            + SimRecorder.f2(yawErrorDeg) + "°，限制在 ±2.5°）：" + corrText;
        checks.add(corrOk ? ok(t) : ng(t));
      }
      double usedFrac = shootingSteps == 0 ? 0.0 : (double) shootingStepsCameraUsed / shootingSteps;
      String ut = String.format(Locale.ROOT, "射擊期間（停掉 Pi 之前）%.0f%% 的迴圈用上相機修正（Aim/CameraUsed）", 100.0 * usedFrac);
      checks.add(usedFrac >= 0.8 ? ok(ut) : warn(ut));
      m.put("piLink.cameraUsedFraction", SimRecorder.f2(usedFrac));
    }
    if (!Double.isNaN(stopAtSec)) {
      checks.add(
          cameraUsedAfterStop == 0
              ? ok("停掉 Pi 2.5 s 之後沒再用相機修正（只用幾何目標角）")
              : ng("停掉 Pi 2.5 s 之後還有 " + cameraUsedAfterStop + " 個迴圈用相機修正"));
    }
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
    m.put("piLink.designatedBeforeAuto", disabledDesignated.toString());
    m.put("piLink.designatedInAuto", autoDesignated.toString());
    m.put("piLink.firstOfflineAutoSec", Double.isNaN(firstOfflineAuto) ? "" : SimRecorder.f2(firstOfflineAuto));
    m.put("piLink.phaseChanges", Integer.toString(phaseChanges));
    String head = ngCount == 0 ? "PASS" : "FAIL（" + ngCount + " 項 NG）";
    md.insert(md.indexOf("\n\n") + 2, "**" + head + "**" + (warnCount > 0 ? "（" + warnCount + " 項注意）" : "") + "\n\n" + list + "\n");
    writeCsv(dir.resolve(prefix + "_aim.csv"));
    System.out.println("對接測試：" + head);
    for (Check ch : checks) System.out.println(ch.level() + " " + ch.text());
    return md.toString();
  }

  private boolean onlineAt(double tSec) {
    for (int i = 0; i < tByStep.size(); i++) {
      if (tByStep.get(i) >= tSec - 1e-9) return onlineByStep.get(i);
    }
    return false;
  }

  private void writeCsv(Path file) throws IOException {
    StringBuilder sb =
        new StringBuilder("t,mode,phase,target,yawDeg,captureSec,ageMs,rioErrDeg,predYawDeg,predErrDeg,residualDeg,omega\n");
    for (AimRow a : aims) {
      sb.append(
          String.format(
              Locale.ROOT,
              "%.2f,%s,%s,%s,%.3f,%.4f,%.1f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
              a.tSec(), a.mode(), a.phase(), a.target().name(), Math.toDegrees(a.yawRad()), a.captureSec(),
              a.ageSec() * 1000.0, Math.toDegrees(a.errRad()), Math.toDegrees(a.predYawRad()),
              Math.toDegrees(a.predErrRad()), Math.toDegrees(MathUtil.angleModulus(a.yawRad() - a.predYawRad())),
              a.omegaAtCapture()));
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

  private static double median(List<Double> values) {
    List<Double> s = new ArrayList<>(values);
    Collections.sort(s);
    int n = s.size();
    return n % 2 == 1 ? s.get(n / 2) : 0.5 * (s.get(n / 2 - 1) + s.get(n / 2));
  }

  /** 最小平方 y = a + b x 的 b。 */
  private static double slope(List<double[]> xy) {
    double mx = 0.0;
    double my = 0.0;
    for (double[] p : xy) {
      mx += p[0];
      my += p[1];
    }
    mx /= xy.size();
    my /= xy.size();
    double sxy = 0.0;
    double sxx = 0.0;
    for (double[] p : xy) {
      sxy += (p[0] - mx) * (p[1] - my);
      sxx += (p[0] - mx) * (p[0] - mx);
    }
    return sxx < 1e-9 ? 0.0 : sxy / sxx;
  }

  private static long[] longs(LogTable log, String key) {
    LogValue v = log.get(key);
    return v != null && v.type == LogTable.LoggableType.IntegerArray ? v.getIntegerArray() : new long[] {};
  }

  private static double[] doubles(LogTable log, String key) {
    LogValue v = log.get(key);
    return v != null && v.type == LogTable.LoggableType.DoubleArray ? v.getDoubleArray() : new double[] {};
  }
}
