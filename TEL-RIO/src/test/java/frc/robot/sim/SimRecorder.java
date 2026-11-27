package frc.robot.sim;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringArraySubscriber;
import frc.robot.FieldConstants;
import frc.robot.MatchSettings.Half;
import frc.robot.shooting.GridColumn;
import frc.robot.shooting.GridRow;
import frc.robot.shooting.ShotTarget;
import frc.robot.sim.SimScenarios.Phase;
import frc.robot.sim.SimScenarios.Scenario;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.util.LidarPoseGate;
import java.io.IOException;
import java.io.StringWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Properties;
import java.util.TreeMap;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.LogTable.LogValue;

/**
 * 每 20 ms 記一次：階段、位姿（真值＝模擬的純里程計，估測＝融合後）、射擊狀態、事件（警告、結果…）。每射出一顆就用真值估算有沒有進洞：
 *
 * <ul>
 *   <li>左右：車頭方向那條線在板子上離洞中心多遠（洞的位置有算板子往後仰），容許＝（洞在斜看方向的寬度 − 球徑 7 cm）÷ 2（計畫書「射擊幾何」）。
 *   <li>上下：用仰角表的假設（出球 9 m/s @ 3000 RPM、出球高度 0.45 m、不計空氣阻力）算到板子時的高度，容許＝（洞 − 球徑）÷ 2。
 *   <li>分數：九宮格每顆 2 分（每格上限 3／2 顆）、TEL 洞只算亮燈那一欄、開賽 60 秒內每顆 4 分；下半場加連線分。
 * </ul>
 */
final class SimRecorder {
  static final double BALL_DIAMETER = 0.07;
  static final double GRID_HOLE = 0.40;
  static final double TEL_HOLE = 0.20;
  static final double BASE_EXIT_SPEED = 9.0;
  static final double LAUNCH_HEIGHT = 0.45;
  static final double G = 9.81;

  /** 有變化就記成事件的 output。 */
  private static final String[] EVENT_KEYS = {
    "Auto/Status",
    "Auto/Warning",
    "Auto/Designated",
    "Auto/UsingBackupPoint",
    "Auto/Drive/Stage",
    "Auto/Drive/FallbackReason",
    "Auto/Step",
    "Auto/LastStepResult",
    "Auto/PlanStopReason",
    "Shoot/Warning",
    "Shoot/Result",
    "Shooter/HomingEvent"
  };

  /** 對接測試（-PrealPi）多記成事件的：視覺 Pi 在不在線、指定格。 */
  private static final String[] REAL_PI_EVENT_KEYS = {"Perception/VisionPiOnline", "Perception/DesignatedCell"};

  /** 對接測試（-PrealPi -Pwhich=nav）多記成事件的：定位避障 Pi 在不在線、Nav2 回報的狀態、有沒有用 Nav2。 */
  private static final String[] REAL_NAV_PI_EVENT_KEYS = {
    "Perception/NavPiOnline", "Perception/NavStatus", "Auto/Drive/UsedNav2"
  };

  record Event(double tSec, String mode, String key, String value) {}

  record Shot(
      double tSec,
      double matchSec,
      String mode,
      ShotTarget target,
      Pose2d truth,
      Pose2d estimate,
      double distanceMeters,
      double headingErrorDeg,
      double lateralCm,
      double lateralTolCm,
      double pivotDeg,
      double pivotIdealDeg,
      double rpm,
      double verticalCm,
      double verticalTolCm,
      boolean hit,
      double cameraCorrectionDeg) {}

  private final Scenario scenario;
  private final Phase phase;
  private final int phaseIndex;
  private final SimContext c;

  final List<Event> events = new ArrayList<>();
  final List<Shot> shots = new ArrayList<>();
  private final Map<String, String> lastValues = new HashMap<>();
  private final StringBuilder csv =
      new StringBuilder(
          "t,mode,phase,driveStage,shootState,truthX,truthY,truthDeg,estX,estY,estDeg,speed,shots,remaining,"
              + "pivotDeg,pivotGoalDeg,flywheelRpm,cameraDeg\n");

  // 上一個迴圈的值（球是在上一個迴圈進飛輪的，這個迴圈才看到掉速、記成射出）
  private int[] prevShots = null;
  private Pose2d prevTruth = null;
  private Pose2d prevEstimate = null;
  private double prevPivotRad = 0.0;
  private double prevRpm = 0.0;
  private double prevCamera = 0.0;

  private String lastPhase = "";
  private String lastShootState = "";
  private boolean lastUndershoot = false;

  // 指標
  double arrivalSec = -1.0;
  double arrivalErrorCm = Double.NaN;
  double arrivalEstimateErrorCm = Double.NaN;
  String arrivalTarget = "";
  String usedNav2 = "";
  final Map<String, Integer> shootTransitions = new TreeMap<>();
  final Map<String, Integer> phaseSteps = new LinkedHashMap<>();
  final Map<String, Integer> stageSteps = new LinkedHashMap<>();
  int undershoots = 0;
  double maxFrontX = Double.NEGATIVE_INFINITY;
  double maxDriveSpeed = 0.0;
  double maxAbsCameraDeg = 0.0;
  double minOpponentClearance = Double.POSITIVE_INFINITY;
  double maxEstimateErrorCmShooting = 0.0;

  /** 開車時「看不到對手、降速」（Auto/Drive/SlowNoOpponentData）的總時間，和連續降速 0.5 s 之後（車子來得及減速）的最快速度。 */
  double slowNoOpponentDataSec = 0.0;

  double maxDriveSpeedSlow = 0.0;
  private double slowRunSec = 0.0;

  /** 自動、手動期間儀表板有「對手資料沒更新」警示的時間。 */
  double opponentStaleAlertSec = 0.0;

  private final StringArraySubscriber alertWarnings =
      NetworkTableInstance.getDefault()
          .getStringArrayTopic("/SmartDashboard/Alerts/warnings")
          .subscribe(new String[] {});

  /** 這一段的檢查（{@link Phase#checks}）沒過幾項；{@link #write} 填。 */
  int failedChecks = 0;

  /** 對接測試：disable 後幾秒看到真的 Pi（視覺 Pi，或 -Pwhich=nav 時定位避障 Pi）的 heartbeat（−1 = 沒連上）；MatchSimulation 填。 */
  double piOnlineAfterSec = Double.NaN;

  private final LinkRecorder piLink;
  private final String[] eventKeys;

  SimRecorder(Scenario scenario, int phaseIndex, SimContext c) {
    this.scenario = scenario;
    this.phase = scenario.phases.get(phaseIndex);
    this.phaseIndex = phaseIndex;
    this.c = c;
    boolean nav = SimScenarios.realNavPi();
    piLink = !SimContext.REAL_PI ? null : nav ? new NavLinkRecorder(c) : new PiLinkRecorder(scenario, c);
    if (piLink == null) {
      eventKeys = EVENT_KEYS;
    } else {
      String[] extra = nav ? REAL_NAV_PI_EVENT_KEYS : REAL_PI_EVENT_KEYS;
      eventKeys = new String[EVENT_KEYS.length + extra.length];
      System.arraycopy(EVENT_KEYS, 0, eventKeys, 0, EVENT_KEYS.length);
      System.arraycopy(extra, 0, eventKeys, EVENT_KEYS.length, extra.length);
    }
  }

  /** 每個迴圈之後呼叫。tSec = 自動開始後的秒數（disable 期間是負的）。 */
  void sample(String mode, double tSec) {
    LogTable log = SimContext.loggerEntry();
    Pose2d truth = c.drive.getOdometryOnlyPose();
    Pose2d estimate = c.drive.getPose();
    double pivotRad = c.pivotTrueRad();
    double rpm = c.shooter.getFlywheelRpm();
    double camera = num(log, "Shoot/CameraCorrectionDeg");
    String autoPhase = str(log, "Auto/Phase");
    String stage = str(log, "Auto/Drive/Stage");
    String shootState = str(log, "Shoot/State");
    double matchSec = phase.matchTimeOffsetSec + tSec;

    // ---- 事件 ----
    for (String key : eventKeys) {
      String value = str(log, key);
      if (!value.equals(lastValues.getOrDefault(key, ""))) {
        lastValues.put(key, value);
        if (!value.isEmpty()) {
          events.add(new Event(tSec, mode, key, value));
        }
      }
    }

    if (!mode.equals("DISABLED")) {
      phaseSteps.merge(mode + ":" + autoPhase, 1, Integer::sum);
      for (String w : alertWarnings.get()) {
        if (w.contains("/pi/opponents")) {
          opponentStaleAlertSec += SimContext.DT;
          break;
        }
      }
      if (autoPhase.equals("DRIVE")) {
        stageSteps.merge(stage, 1, Integer::sum);
        maxDriveSpeed = Math.max(maxDriveSpeed, c.drive.getLinearSpeedMetersPerSec());
        if (bool(log, "Auto/Drive/SlowNoOpponentData")) {
          slowNoOpponentDataSec += SimContext.DT;
          slowRunSec += SimContext.DT;
          if (slowRunSec >= 0.5 - 1e-9) {
            maxDriveSpeedSlow = Math.max(maxDriveSpeedSlow, c.drive.getLinearSpeedMetersPerSec());
          }
        } else {
          slowRunSec = 0.0;
        }
      }
      if (!shootState.equals(lastShootState) && !lastShootState.isEmpty()) {
        shootTransitions.merge(lastShootState + "→" + shootState, 1, Integer::sum);
      }
      lastShootState = shootState;

      // 車框最前緣（紅線在 x = 5 m）
      double theta = truth.getRotation().getRadians();
      double front =
          truth.getX()
              + DriveConstants.halfFrameLength * Math.abs(Math.cos(theta))
              + DriveConstants.halfFrameWidth * Math.abs(Math.sin(theta));
      maxFrontX = Math.max(maxFrontX, front);

      if (c.pi != null) {
        for (double[] o : c.pi.opponents) {
          double d = Math.hypot(o[1] - truth.getX(), o[2] - truth.getY());
          minOpponentClearance = Math.min(minOpponentClearance, d);
        }
      }
      maxAbsCameraDeg = Math.max(maxAbsCameraDeg, Math.abs(num(log, "Aim/CameraCorrectionDeg")));
      if (autoPhase.equals("AIM") || autoPhase.equals("SHOOT")) {
        maxEstimateErrorCmShooting =
            Math.max(
                maxEstimateErrorCmShooting,
                100.0 * estimate.getTranslation().getDistance(truth.getTranslation()));
      }
    }

    boolean undershoot = bool(log, "Shooter/PivotUndershootPhase");
    if (undershoot && !lastUndershoot) {
      undershoots++;
    }
    lastUndershoot = undershoot;

    // ---- 到點 ----
    if (mode.equals("AUTO")
        && arrivalSec < 0.0
        && lastPhase.equals("DRIVE")
        && !autoPhase.equals("DRIVE")) {
      arrivalSec = tSec;
      boolean backup = SimContext.get(c.matchAuto, "usingBackup");
      Pose2d target = SimContext.get(c.matchAuto, backup ? "backupPose" : "shootingPose");
      arrivalTarget = backup ? "備用點" : "射擊點";
      arrivalErrorCm = 100.0 * truth.getTranslation().getDistance(target.getTranslation());
      arrivalEstimateErrorCm = 100.0 * estimate.getTranslation().getDistance(truth.getTranslation());
      usedNav2 = str(log, "Auto/Drive/UsedNav2");
    }
    if (!mode.equals("DISABLED")) {
      lastPhase = autoPhase;
    }

    // ---- 射出 ----
    int[] nowShots = c.shotBook.getShotsArray();
    if (prevShots != null && prevTruth != null) {
      int delta = sum(nowShots) - sum(prevShots);
      if (delta == 1) {
        for (ShotTarget t : ShotTarget.values()) {
          if (nowShots[t.ordinal()] > prevShots[t.ordinal()]) {
            shots.add(evaluate(t, tSec, matchSec, mode));
          }
        }
      } else if (delta != 0) {
        events.add(new Event(tSec, mode, "ShotBook", "射擊紀錄重設／還原（總數 " + sum(nowShots) + "）"));
      }
    }
    prevShots = nowShots;
    prevTruth = truth;
    prevEstimate = estimate;
    prevPivotRad = pivotRad;
    prevRpm = rpm;
    prevCamera = camera;

    csv.append(
        String.format(
            Locale.ROOT,
            "%.2f,%s,%s,%s,%s,%.4f,%.4f,%.3f,%.4f,%.4f,%.3f,%.3f,%d,%d,%.3f,%.3f,%.0f,%.3f\n",
            tSec,
            mode,
            autoPhase,
            stage,
            shootState,
            truth.getX(),
            truth.getY(),
            truth.getRotation().getDegrees(),
            estimate.getX(),
            estimate.getY(),
            estimate.getRotation().getDegrees(),
            c.drive.getLinearSpeedMetersPerSec(),
            sum(nowShots),
            c.shotBook.getRemainingBalls(),
            Units.radiansToDegrees(pivotRad),
            Units.radiansToDegrees(c.shooter.getPivotGoalRad()),
            rpm,
            camera));
    if (piLink != null) {
      piLink.sample(log, mode, tSec, autoPhase);
    }
  }

  /** 用上一個迴圈（球進飛輪那一刻）的真值估算這顆有沒有進。 */
  private Shot evaluate(ShotTarget target, double tSec, double matchSec, String mode) {
    // 左右：洞真正的位置（板子往後仰，越高的洞越後面）
    Translation2d toHole = FieldConstants.holeTarget(target).minus(prevTruth.getTranslation());
    double bearing = Math.atan2(toHole.getY(), toHole.getX());
    double headingError = MathUtil.angleModulus(prevTruth.getRotation().getRadians() - bearing);
    double hole = target.isTel() ? TEL_HOLE : GRID_HOLE;
    double lateral = toHole.getNorm() * Math.sin(headingError);
    double lateralTol = (hole * Math.cos(bearing) - BALL_DIAMETER) / 2.0;
    // 上下：照仰角表的定義，距離量到板子底邊那條線（傾斜造成的差由實射校正吸收）
    double distance = FieldConstants.columnTarget(target.column).getDistance(prevTruth.getTranslation());
    double v = BASE_EXIT_SPEED * prevRpm / ShooterConstants.flywheelShootRpm;
    double cos = Math.cos(prevPivotRad);
    double height =
        LAUNCH_HEIGHT
            + distance * Math.tan(prevPivotRad)
            - G * distance * distance / (2.0 * v * v * cos * cos);
    double vertical = height - target.row.holeHeightMeters;
    double verticalTol = (hole - BALL_DIAMETER) / 2.0;
    boolean hit = Math.abs(lateral) <= lateralTol && Math.abs(vertical) <= verticalTol;
    return new Shot(
        tSec,
        matchSec,
        mode,
        target,
        prevTruth,
        prevEstimate,
        distance,
        Units.radiansToDegrees(headingError),
        100.0 * lateral,
        100.0 * lateralTol,
        Units.radiansToDegrees(prevPivotRad),
        Units.radiansToDegrees(ShooterConstants.lookupPivotAngleRad(target.row, distance)),
        prevRpm,
        100.0 * vertical,
        100.0 * verticalTol,
        hit,
        prevCamera);
  }

  // ======================= 結果 =======================

  /** 九宮格每格命中幾顆（TEL 不算）。 */
  int[] gridHits() {
    int[] hits = new int[ShotTarget.values().length];
    for (Shot s : shots) {
      if (s.hit() && !s.target().isTel()) {
        hits[s.target().ordinal()]++;
      }
    }
    return hits;
  }

  /** 射進亮燈那一欄的 TEL 洞、而且在開賽 60 秒內的顆數。 */
  int telLitHits() {
    if (scenario.led < 0) {
      return 0; // 對接測試的「都不亮」
    }
    GridColumn lit = GridColumn.values()[ledToColumnIndex(scenario.led)];
    int n = 0;
    for (Shot s : shots) {
      if (s.hit() && s.target().isTel() && s.target().column == lit && s.matchSec() <= 60.0) {
        n++;
      }
    }
    return n;
  }

  /** LED 編號（0 左、1 中、2 右）→ GridColumn 的 ordinal（LEFT、CENTER、RIGHT）。 */
  static int ledToColumnIndex(int led) {
    return led;
  }

  static int score(Half half, int[] gridHits, int telLitHits) {
    int points = 0;
    for (ShotTarget t : ShotTarget.values()) {
      if (!t.isTel()) {
        points += 2 * Math.min(gridHits[t.ordinal()], half.maxBallsPerCell);
      }
    }
    points += 4 * Math.min(telLitHits, half.maxTelBalls);
    if (half == Half.SECOND) {
      points += lineBonus(gridHits);
    }
    return points;
  }

  /** 下半場連線：斜線 +8、直線（同一欄）+4、橫線（同一排）+2。 */
  static int lineBonus(int[] gridHits) {
    GridColumn[] cols = {GridColumn.LEFT, GridColumn.CENTER, GridColumn.RIGHT};
    GridRow[] rows = {GridRow.BOTTOM, GridRow.MIDDLE, GridRow.TOP};
    boolean[][] has = new boolean[3][3];
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        has[i][j] = gridHits[ShotTarget.of(cols[i], rows[j]).ordinal()] > 0;
      }
    }
    int bonus = 0;
    for (int i = 0; i < 3; i++) {
      if (has[i][0] && has[i][1] && has[i][2]) bonus += 4;
      if (has[0][i] && has[1][i] && has[2][i]) bonus += 2;
    }
    if (has[0][0] && has[1][1] && has[2][2]) bonus += 8;
    if (has[0][2] && has[1][1] && has[2][0]) bonus += 8;
    return bonus;
  }

  static int maxScore(Half half) {
    return half == Half.FIRST ? 54 + 12 : 36 + 8 + 34;
  }

  void write(Path dir) throws IOException {
    LogTable log = SimContext.loggerEntry();
    String prefix = "phase" + phaseIndex;
    Files.writeString(dir.resolve(prefix + ".csv"), csv, StandardCharsets.UTF_8);

    int autoShots = 0;
    int teleopShots = 0;
    int hits = 0;
    double firstShot = -1.0;
    double lastAutoShot = -1.0;
    double maxHeadingErr = 0.0;
    double maxLateral = 0.0;
    double maxVertical = 0.0;
    for (Shot s : shots) {
      if (s.mode().equals("AUTO")) {
        autoShots++;
        lastAutoShot = s.tSec();
        if (firstShot < 0.0) firstShot = s.tSec();
      } else {
        teleopShots++;
      }
      if (s.hit()) hits++;
      maxHeadingErr = Math.max(maxHeadingErr, Math.abs(s.headingErrorDeg()));
      maxLateral = Math.max(maxLateral, Math.abs(s.lateralCm()));
      maxVertical = Math.max(maxVertical, Math.abs(s.verticalCm()));
    }
    int warnings = 0;
    for (Event e : events) {
      if (e.key().endsWith("Warning")) warnings++;
    }
    int[] gridHits = gridHits();
    int telLit = telLitHits();

    Map<String, String> m = new LinkedHashMap<>();
    m.put("id", Integer.toString(scenario.id));
    m.put("phase", Integer.toString(phaseIndex));
    m.put("title", scenario.title);
    m.put("half", scenario.half.name());
    m.put("arrivalSec", f2(arrivalSec));
    m.put("arrivalTarget", arrivalTarget);
    m.put("arrivalErrorCm", f1(arrivalErrorCm));
    m.put("arrivalEstimateErrorCm", f1(arrivalEstimateErrorCm));
    m.put("usedNav2", usedNav2);
    m.put("fallbackReason", firstValue("Auto/Drive/FallbackReason"));
    m.put("driveStages", joinValues("Auto/Drive/Stage"));
    m.put("designated", str(log, "Auto/Designated"));
    m.put("autoShots", Integer.toString(autoShots));
    m.put("teleopShots", Integer.toString(teleopShots));
    m.put("bookTotal", Integer.toString(c.shotBook.getTotalShots()));
    m.put("bookRemaining", Integer.toString(c.shotBook.getRemainingBalls()));
    m.put("hopperBalls", Integer.toString(c.hopperBalls()));
    m.put("hits", Integer.toString(hits));
    m.put("telLitHits", Integer.toString(telLit));
    for (ShotTarget t : ShotTarget.values()) {
      if (!t.isTel()) m.put("gridHits." + t.name(), Integer.toString(gridHits[t.ordinal()]));
    }
    m.put("score", Integer.toString(score(scenario.half, gridHits, telLit)));
    m.put("firstShotSec", f2(firstShot));
    m.put("lastAutoShotSec", f2(lastAutoShot));
    m.put("planStopReason", str(log, "Auto/PlanStopReason"));
    m.put("reaims", Integer.toString(reaims()));
    m.put("jamClears", Integer.toString(count("JAM_CLEAR")));
    m.put("aimTimeouts", Integer.toString(countEvents("Auto/LastStepResult", "AIM_TIMEOUT")));
    m.put("aimRetries", Integer.toString(countEvents("Shoot/Warning", "重試一次")));
    m.put("undershoots", Integer.toString(undershoots));
    m.put("rehomes", f0(num(log, "Shooter/PivotRehomeCount")));
    m.put("warnings", Integer.toString(warnings));
    m.put("maxFrontX", f3(maxFrontX));
    m.put("redLineCrossed", Boolean.toString(maxFrontX > FieldConstants.redLineX));
    m.put("maxDriveSpeed", f2(maxDriveSpeed));
    m.put("slowNoOpponentDataSec", f2(slowNoOpponentDataSec));
    m.put("maxDriveSpeedSlow", f2(maxDriveSpeedSlow));
    m.put("opponentStaleAlertSec", f2(opponentStaleAlertSec));
    m.put("maxAbsCameraDeg", f2(maxAbsCameraDeg));
    m.put("maxHeadingErrDeg", f2(maxHeadingErr));
    m.put("maxLateralCm", f1(maxLateral));
    m.put("maxVerticalCm", f1(maxVertical));
    m.put("maxEstimateErrorCmShooting", f1(maxEstimateErrorCmShooting));
    m.put(
        "minOpponentDistance",
        Double.isInfinite(minOpponentClearance) ? "" : f2(minOpponentClearance));
    if (c.pi != null) {
      m.put("navGoals", Integer.toString(c.pi.navGoalsReceived));
      m.put("navCancels", Integer.toString(c.pi.navCancelsReceived));
    }
    for (LidarPoseGate.Result r : LidarPoseGate.Result.values()) {
      m.put("lidar." + r.name(), f0(num(log, "LidarGate/" + r.name())));
    }
    for (var e : phaseSteps.entrySet()) m.put("phaseSec." + e.getKey(), f2(e.getValue() * SimContext.DT));
    for (var e : stageSteps.entrySet()) m.put("stageSec." + e.getKey(), f2(e.getValue() * SimContext.DT));
    for (var e : shootTransitions.entrySet()) m.put("transition." + e.getKey(), e.getValue().toString());
    String piSection = piLink == null ? "" : piLink.write(dir, prefix, m, this);
    piSection += checkSection(m);

    Properties p = new Properties();
    p.putAll(m);
    try (var w = Files.newBufferedWriter(dir.resolve(prefix + ".properties"), StandardCharsets.UTF_8)) {
      p.store(w, null);
    }
    Files.writeString(dir.resolve(prefix + ".json"), toJson(m), StandardCharsets.UTF_8);
    Files.writeString(dir.resolve(prefix + ".md"), toMarkdown(m, piSection), StandardCharsets.UTF_8);
  }

  /** 這一段的檢查（沒有檢查的情境回傳空字串，報告跟以前一樣）；沒過的數量記在 failedChecks 和指標 checks.failed。 */
  private String checkSection(Map<String, String> m) {
    if (phase.checks.isEmpty()) {
      return "";
    }
    StringBuilder sb = new StringBuilder("\n## 檢查\n\n| 項目 | 結果 |\n|---|---|\n");
    failedChecks = 0;
    for (SimScenarios.Check ck : phase.checks) {
      boolean ok;
      try {
        ok = ck.ok().test(m);
      } catch (RuntimeException e) {
        ok = false;
      }
      if (!ok) failedChecks++;
      sb.append("| ").append(ck.label().replace("|", "／")).append(" | ").append(ok ? "✓" : "✗ 沒過")
          .append(" |\n");
    }
    sb.append("\n開車最快 ").append(m.get("maxDriveSpeed")).append(" m/s；看不到對手、降速 ")
        .append(m.get("slowNoOpponentDataSec")).append(" s，降速 0.5 s 之後最快 ").append(m.get("maxDriveSpeedSlow"))
        .append(" m/s；「對手資料沒更新」警示 ").append(m.get("opponentStaleAlertSec")).append(" s。\n");
    m.put("checks.total", Integer.toString(phase.checks.size()));
    m.put("checks.failed", Integer.toString(failedChecks));
    return sb.toString();
  }

  private int reaims() {
    int n = 0;
    for (var e : shootTransitions.entrySet()) {
      String k = e.getKey();
      if (k.endsWith("→PREPARE") && !k.startsWith("DONE")) n += e.getValue();
    }
    return n;
  }

  private int count(String toState) {
    int n = 0;
    for (var e : shootTransitions.entrySet()) {
      if (e.getKey().endsWith("→" + toState)) n += e.getValue();
    }
    return n;
  }

  private int countEvents(String key, String contains) {
    int n = 0;
    for (Event e : events) {
      if (e.key().equals(key) && e.value().contains(contains)) n++;
    }
    return n;
  }

  private String firstValue(String key) {
    for (Event e : events) {
      if (e.key().equals(key)) return e.value();
    }
    return "";
  }

  private String joinValues(String key) {
    StringBuilder sb = new StringBuilder();
    for (Event e : events) {
      if (e.key().equals(key) && e.mode().equals("AUTO")) {
        if (sb.length() > 0) sb.append(" → ");
        sb.append(e.value()).append('@').append(f1(e.tSec()));
      }
    }
    return sb.toString();
  }

  /** piSection：對接測試的段落（插在總表和事件中間；平常是空的）。 */
  private String toMarkdown(Map<String, String> m, String piSection) {
    StringBuilder sb = new StringBuilder();
    sb.append("# 情境 ").append(scenario.id);
    if (scenario.phases.size() > 1) sb.append("（第 ").append(phaseIndex + 1).append(" 段）");
    sb.append("：").append(scenario.title).append("\n\n");
    sb.append("| 項目 | 結果 |\n|---|---|\n");
    sb.append("| 開到").append(m.get("arrivalTarget")).append(" | ").append(m.get("arrivalSec"))
        .append(" s，真實誤差 ").append(m.get("arrivalErrorCm")).append(" cm（估測和真值差 ")
        .append(m.get("arrivalEstimateErrorCm")).append(" cm），用 Nav2：").append(m.get("usedNav2"))
        .append(" |\n");
    sb.append("| 開車階段 | ").append(m.get("driveStages")).append(" |\n");
    sb.append("| 改走保底的原因 | ").append(m.get("fallbackReason")).append(" |\n");
    sb.append("| 指定格 | ").append(m.get("designated")).append(" |\n");
    sb.append("| 自動射出 | ").append(m.get("autoShots")).append(" 顆（第一顆 ").append(m.get("firstShotSec"))
        .append(" s、最後一顆 ").append(m.get("lastAutoShotSec")).append(" s）；手動 ")
        .append(m.get("teleopShots")).append(" 顆 |\n");
    sb.append("| 估計命中 | ").append(m.get("hits")).append(" 顆，TEL 亮燈欄 ").append(m.get("telLitHits"))
        .append(" 顆，估計 ").append(m.get("score")).append(" 分（滿分 ").append(maxScore(scenario.half))
        .append("） |\n");
    sb.append("| 停止射擊的原因 | ").append(m.get("planStopReason")).append(" |\n");
    sb.append("| 重新瞄準／卡球處理／瞄準逾時跳過 | ").append(m.get("reaims")).append(" ／ ")
        .append(m.get("jamClears")).append(" ／ ").append(m.get("aimTimeouts")).append(" |\n");
    sb.append("| 仰角先降再升／重新歸零 | ").append(m.get("undershoots")).append(" ／ ").append(m.get("rehomes"))
        .append(" |\n");
    sb.append("| 車框最前緣 x（紅線 5.000） | ").append(m.get("maxFrontX")).append(" |\n");
    sb.append("| 射擊時估測位姿最大誤差 | ").append(m.get("maxEstimateErrorCmShooting")).append(" cm |\n");
    sb.append("| 射出時真實車頭誤差最大 | ").append(m.get("maxHeadingErrDeg")).append("°（左右偏最大 ")
        .append(m.get("maxLateralCm")).append(" cm、上下偏最大 ").append(m.get("maxVerticalCm")).append(" cm） |\n");
    sb.append("| 相機修正最大 | ").append(m.get("maxAbsCameraDeg")).append("° |\n");
    if (!m.get("minOpponentDistance").isEmpty()) {
      sb.append("| 離對手中心最近 | ").append(m.get("minOpponentDistance")).append(" m |\n");
    }
    sb.append(piSection);
    sb.append("\n## 事件\n\n| 時間 (s) | 模式 | 項目 | 內容 |\n|---|---|---|---|\n");
    for (Event e : events) {
      if (e.key().equals("Auto/Step")) continue;
      sb.append("| ").append(f2(e.tSec())).append(" | ").append(e.mode()).append(" | ").append(e.key())
          .append(" | ").append(e.value().replace("|", "／")).append(" |\n");
    }
    sb.append("\n## 每顆球\n\n| # | 時間 (s) | 模式 | 目標 | 距離 m | 車頭誤差 ° | 左右偏 cm（容許） | 仰角 °（表） | RPM | 上下偏 cm（容許） | 命中 | 相機修正 ° |\n");
    sb.append("|---|---|---|---|---|---|---|---|---|---|---|---|\n");
    int i = 1;
    for (Shot s : shots) {
      sb.append("| ").append(i++).append(" | ").append(f2(s.tSec())).append(" | ").append(s.mode())
          .append(" | ").append(s.target().label()).append(" | ").append(f3(s.distanceMeters()))
          .append(" | ").append(f2(s.headingErrorDeg())).append(" | ").append(f1(s.lateralCm()))
          .append("（±").append(f1(s.lateralTolCm())).append("） | ").append(f2(s.pivotDeg()))
          .append("（").append(f2(s.pivotIdealDeg())).append("） | ").append(f0(s.rpm()))
          .append(" | ").append(f1(s.verticalCm())).append("（±").append(f1(s.verticalTolCm()))
          .append("） | ").append(s.hit() ? "✓" : "✗").append(" | ").append(f2(s.cameraCorrectionDeg()))
          .append(" |\n");
    }
    return sb.toString();
  }

  private String toJson(Map<String, String> m) {
    StringBuilder sb = new StringBuilder("{\n  \"metrics\": {");
    boolean first = true;
    for (var e : m.entrySet()) {
      sb.append(first ? "\n" : ",\n").append("    ").append(q(e.getKey())).append(": ").append(q(e.getValue()));
      first = false;
    }
    sb.append("\n  },\n  \"events\": [");
    first = true;
    for (Event e : events) {
      sb.append(first ? "\n" : ",\n").append("    {\"t\": ").append(f2(e.tSec())).append(", \"mode\": ")
          .append(q(e.mode())).append(", \"key\": ").append(q(e.key())).append(", \"value\": ")
          .append(q(e.value())).append('}');
      first = false;
    }
    sb.append("\n  ],\n  \"shots\": [");
    first = true;
    for (Shot s : shots) {
      sb.append(first ? "\n" : ",\n").append("    {\"t\": ").append(f2(s.tSec())).append(", \"mode\": ")
          .append(q(s.mode())).append(", \"target\": ").append(q(s.target().name()))
          .append(", \"headingErrDeg\": ").append(f3(s.headingErrorDeg()))
          .append(", \"lateralCm\": ").append(f2(s.lateralCm()))
          .append(", \"verticalCm\": ").append(f2(s.verticalCm()))
          .append(", \"pivotDeg\": ").append(f3(s.pivotDeg()))
          .append(", \"pivotIdealDeg\": ").append(f3(s.pivotIdealDeg()))
          .append(", \"rpm\": ").append(f0(s.rpm()))
          .append(", \"hit\": ").append(s.hit()).append('}');
      first = false;
    }
    sb.append("\n  ]\n}\n");
    return sb.toString();
  }

  // ======================= 讀 AdvantageKit 紀錄 =======================

  static LogValue value(LogTable log, String key) {
    return log.get("RealOutputs/" + key);
  }

  static String str(LogTable log, String key) {
    LogValue v = value(log, key);
    if (v == null) return "";
    return switch (v.type) {
      case String -> v.getString();
      case Boolean -> Boolean.toString(v.getBoolean());
      case Integer -> Long.toString(v.getInteger());
      case Double -> f3(v.getDouble());
      case Float -> f3(v.getFloat());
      default -> v.type.name();
    };
  }

  static double num(LogTable log, String key) {
    LogValue v = value(log, key);
    if (v == null) return 0.0;
    return switch (v.type) {
      case Integer -> v.getInteger();
      case Double -> v.getDouble();
      case Float -> v.getFloat();
      case Boolean -> v.getBoolean() ? 1.0 : 0.0;
      default -> 0.0;
    };
  }

  static boolean bool(LogTable log, String key) {
    LogValue v = value(log, key);
    return v != null && v.type == LogTable.LoggableType.Boolean && v.getBoolean();
  }

  private static int sum(int[] values) {
    int s = 0;
    for (int v : values) s += v;
    return s;
  }

  private static String q(String s) {
    StringWriter w = new StringWriter();
    w.write('"');
    for (char ch : s.toCharArray()) {
      switch (ch) {
        case '"' -> w.write("\\\"");
        case '\\' -> w.write("\\\\");
        case '\n' -> w.write("\\n");
        case '\r' -> w.write("\\r");
        case '\t' -> w.write("\\t");
        default -> {
          if (ch < 0x20) w.write(String.format("\\u%04x", (int) ch));
          else w.write(ch);
        }
      }
    }
    w.write('"');
    return w.toString();
  }

  static String f0(double v) {
    return String.format(Locale.ROOT, "%.0f", v);
  }

  static String f1(double v) {
    return Double.isNaN(v) ? "" : String.format(Locale.ROOT, "%.1f", v);
  }

  static String f2(double v) {
    return String.format(Locale.ROOT, "%.2f", v);
  }

  static String f3(double v) {
    return String.format(Locale.ROOT, "%.3f", v);
  }
}
