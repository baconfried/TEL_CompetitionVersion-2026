package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.util.Units;
import frc.robot.FieldConstants;
import java.util.ArrayDeque;
import java.util.Deque;
import java.util.EnumMap;
import java.util.Map;
import java.util.Optional;

/**
 * LiDAR 位姿檢查與信任度（計畫書「融合：LidarPoseGate＋PoseEstimator」）。Orange Pi 的 AMCL 位姿每一筆都先經過這裡，通過的才交給
 * SwerveDrivePoseEstimator。
 *
 * <p>檢查（依序，任何一項沒過就不用）：資料多舊 → 數值 → 場地範圍 → AMCL 共變異數 → 車身傾斜 → 速度 → 碰撞 → 大跳動。
 *
 * <p>通過之後決定信任度：
 *
 * <ul>
 *   <li>移動中：stdDev = AMCL 的 σ ×（1 + v + 0.7ω），越快越不信。
 *   <li>靜止（&lt; 0.05 m/s）：累積平均。第 k 筆的 stdDev = 0.1 ×（k − 1），WPILib 算出的增益剛好是 1/k（第 1 筆直接取代，之後平均），
 *       最多累積 15 筆。最近 3 筆偏差的平均超過 4 個標準誤（被推了），或剛撞到，就重新開始。
 *   <li>靜止但原地轉得比 0.3 rad/s 快（瞄準轉車中）：那幾筆先不用，累積平均保留（見 {@link
 *       #averagingMaxAngularSpeedRadPerSec}）。
 * </ul>
 *
 * <p>1/k 成立的條件：估測器的 stateStdDevs 要跟 {@code estimatorStateStdDev} 一樣（WPILib 的增益 = q / (q + √(q·r))，q、r
 * 是兩邊 stdDev 的平方）。
 *
 * <p>這個類別只做判斷、不碰硬體，所以可以直接在電腦上測。
 */
public class LidarPoseGate {
  // ---------------- 參數（計畫書附錄的起始值，★ 要用實測紀錄調） ----------------
  /** 資料超過這麼舊就不用。 */
  public static final double maxAgeSec = 0.25;

  /** 時間在未來（Pi 的時間換算有誤差）超過這麼多就不用。 */
  public static final double maxFutureSec = 0.02;

  /** 超出作業區這麼多就不用。 */
  public static final double fieldMarginMeters = 0.3;

  public static final double maxSigmaXYMeters = 0.15;
  public static final double maxSigmaThetaRad = Units.degreesToRadians(8.0);
  public static final double maxTiltRad = Units.degreesToRadians(1.0);

  /** 移動中 AMCL 位姿有偏差時改成 1.0。 */
  public static final double maxLinearSpeedMps = 2.0;

  public static final double maxAngularSpeedRadPerSec = 2.5;

  /** 撞到後這段時間內的量測都不用。 */
  public static final double collisionHoldSec = 0.15;

  /** 跟估測位姿差超過這麼多算「大跳動」，先觀察。 */
  public static final double jumpTranslationMeters = 0.5;

  public static final double jumpRotationRad = Units.degreesToRadians(15.0);

  /** 大跳動要連續一致幾筆才接受：剛撞過 5 筆、沒撞過 20 筆。 */
  public static final int jumpConfirmCountAfterCollision = 5;

  public static final int jumpConfirmCountNormal = 20;

  /** 「剛撞過」：撞到後這段時間內 ★ */
  public static final double recentCollisionWindowSec = 2.0;

  /** 「連續一致」：這一筆和上一筆大跳動要求的修正量差在這個範圍內 ★ */
  public static final double jumpConsistencyMeters = 0.15;

  public static final double jumpConsistencyRad = Units.degreesToRadians(5.0);

  /** 兩筆大跳動之間隔超過這麼久就重新數 ★ */
  public static final double jumpSequenceTimeoutSec = 0.5;

  /** 平移速度低於這個值算靜止（計畫書：0.05 m/s）。 */
  public static final double stationarySpeedMps = 0.05;

  /**
   * 靜止但原地轉得比這個快（瞄準轉車中）：這一筆先不用，但累積平均不重來 ★
   *
   * <p>原地轉不會改變位置，陀螺儀的車頭角短時間又比 LiDAR 準，所以轉車時不必重新累積；但轉的時候掃描會變形（一圈 0.1 s），
   * 這時的量測不拿來平均。這樣到點後累積好的平均，瞄準轉車之後還能接著用，不會每次轉完都被第 1 筆（整筆取代）打亂車頭角。
   */
  public static final double averagingMaxAngularSpeedRadPerSec = 0.3;

  public static final int averagingMaxCount = 15;

  /** 最近幾筆偏差的平均超過幾個標準誤，就當作被推了。 */
  public static final double movedDetectSigmas = 4.0;

  public static final int movedDetectWindow = 3;

  /** 移動中 stdDev 放大倍率裡角速度的權重：1 + v + 0.7ω。 */
  public static final double movingAngularWeight = 0.7;

  /** 每一筆的判斷結果（AdvantageKit 會記錄每一種的次數，賽後找最常擋掉資料的條件）。 */
  public enum Result {
    ACCEPTED_MOVING(true),
    ACCEPTED_AVERAGING(true),
    ACCEPTED_JUMP(true),
    REJECTED_TOO_OLD(false),
    REJECTED_FUTURE(false),
    REJECTED_INVALID(false),
    REJECTED_OUT_OF_FIELD(false),
    REJECTED_COVARIANCE(false),
    REJECTED_TILT(false),
    REJECTED_SPEED(false),
    REJECTED_COLLISION(false),
    REJECTED_NO_ESTIMATE(false),
    REJECTED_JUMP_OBSERVING(false),
    REJECTED_ROTATING(false);

    public final boolean accepted;

    Result(boolean accepted) {
      this.accepted = accepted;
    }
  }

  /** 一筆 LiDAR 位姿（時間是 NT server 時間 = roboRIO 的 FPGA 時間，秒）。 */
  public record Measurement(
      double timestampSec, Pose2d pose, double sigmaX, double sigmaY, double sigmaTheta) {}

  /** 判斷時需要的車子狀態。 */
  public record RobotState(
      double nowSec,
      Optional<Pose2d> estimatedPoseAtMeasurement,
      double linearSpeedMps,
      double angularSpeedRadPerSec,
      double tiltRad) {}

  /** 判斷結果；accepted 時 stdDev 直接傳給 addVisionMeasurement。 */
  public record Decision(
      Result result,
      double stdDevX,
      double stdDevY,
      double stdDevTheta,
      int averagingCount) {
    public boolean accepted() {
      return result.accepted;
    }

    static Decision rejected(Result result, int averagingCount) {
      return new Decision(result, Double.NaN, Double.NaN, Double.NaN, averagingCount);
    }
  }

  private record Deviation(double dx, double dy, double dTheta, double sx, double sy, double sTheta) {}

  private final double estimatorStateStdDev;

  private double lastCollisionSec = Double.NEGATIVE_INFINITY;
  private double lastAcceptedSec = Double.NEGATIVE_INFINITY;

  // 大跳動觀察
  private int jumpCount = 0;
  private double jumpEpisodeStartSec = 0.0;
  private double lastJumpSec = Double.NEGATIVE_INFINITY;
  private double lastJumpDx = 0.0;
  private double lastJumpDy = 0.0;
  private double lastJumpDTheta = 0.0;

  // 靜止累積平均
  private int averagingCount = 0;
  private final Deque<Deviation> recentDeviations = new ArrayDeque<>();
  private int movedResets = 0;

  private final Map<Result, Integer> counts = new EnumMap<>(Result.class);
  private Decision lastDecision = Decision.rejected(Result.REJECTED_NO_ESTIMATE, 0);

  /**
   * @param estimatorStateStdDev 估測器建構時的 stateStdDevs（x、y、θ 都一樣，範本預設 0.1）
   */
  public LidarPoseGate(double estimatorStateStdDev) {
    this.estimatorStateStdDev = estimatorStateStdDev;
    for (Result r : Result.values()) {
      counts.put(r, 0);
    }
  }

  /** 加速度計看到突波（撞到東西）時呼叫。 */
  public void reportCollision(double timestampSec) {
    lastCollisionSec = timestampSec;
  }

  /** 位姿被重設（開賽 resetPose）時呼叫：清掉累積平均和大跳動觀察。 */
  public void reset() {
    averagingCount = 0;
    recentDeviations.clear();
    jumpCount = 0;
  }

  /** 檢查一筆量測並決定信任度。 */
  public Decision process(Measurement m, RobotState s) {
    Decision d = evaluate(m, s);
    counts.merge(d.result(), 1, Integer::sum);
    if (d.accepted()) {
      lastAcceptedSec = s.nowSec();
    }
    lastDecision = d;
    return d;
  }

  private Decision evaluate(Measurement m, RobotState s) {
    double now = s.nowSec();
    Pose2d p = m.pose();

    // 1. 資料多舊
    if (now - m.timestampSec() > maxAgeSec) {
      return Decision.rejected(Result.REJECTED_TOO_OLD, averagingCount);
    }
    if (m.timestampSec() > now + maxFutureSec) {
      return Decision.rejected(Result.REJECTED_FUTURE, averagingCount);
    }

    // 2. 數值
    if (!finite(p.getX(), p.getY(), p.getRotation().getRadians(), m.sigmaX(), m.sigmaY(), m.sigmaTheta())
        || m.sigmaX() <= 0.0
        || m.sigmaY() <= 0.0
        || m.sigmaTheta() <= 0.0) {
      return Decision.rejected(Result.REJECTED_INVALID, averagingCount);
    }

    // 3. 場地範圍（作業區 5 × 4 m 外加邊界）
    if (p.getX() < -fieldMarginMeters
        || p.getX() > FieldConstants.workAreaDepth + fieldMarginMeters
        || p.getY() < -fieldMarginMeters
        || p.getY() > FieldConstants.workAreaWidth + fieldMarginMeters) {
      return Decision.rejected(Result.REJECTED_OUT_OF_FIELD, averagingCount);
    }

    // 4. AMCL 共變異數
    if (Math.max(m.sigmaX(), m.sigmaY()) > maxSigmaXYMeters || m.sigmaTheta() > maxSigmaThetaRad) {
      return Decision.rejected(Result.REJECTED_COVARIANCE, averagingCount);
    }

    // 5. 車身傾斜（LiDAR 掃描平面歪了會打到地板）
    if (s.tiltRad() > maxTiltRad) {
      return Decision.rejected(Result.REJECTED_TILT, averagingCount);
    }

    // 6. 速度（掃描變形）
    double v = Math.abs(s.linearSpeedMps());
    double w = Math.abs(s.angularSpeedRadPerSec());
    if (v > maxLinearSpeedMps || w > maxAngularSpeedRadPerSec) {
      return Decision.rejected(Result.REJECTED_SPEED, averagingCount);
    }

    // 7. 碰撞：撞到後 0.15 s 內（看現在時間，也看拍攝時間）
    boolean nowInCollision = now >= lastCollisionSec && now - lastCollisionSec < collisionHoldSec;
    boolean captureInCollision =
        m.timestampSec() >= lastCollisionSec
            && m.timestampSec() - lastCollisionSec < collisionHoldSec;
    if (nowInCollision || captureInCollision) {
      return Decision.rejected(Result.REJECTED_COLLISION, averagingCount);
    }

    // 8. 大跳動
    if (s.estimatedPoseAtMeasurement().isEmpty()) {
      return Decision.rejected(Result.REJECTED_NO_ESTIMATE, averagingCount);
    }
    Pose2d est = s.estimatedPoseAtMeasurement().get();
    double dx = p.getX() - est.getX();
    double dy = p.getY() - est.getY();
    double dTheta = MathUtil.angleModulus(p.getRotation().getRadians() - est.getRotation().getRadians());
    boolean recentCollision = now - lastCollisionSec < recentCollisionWindowSec;

    if (Math.hypot(dx, dy) > jumpTranslationMeters || Math.abs(dTheta) > jumpRotationRad) {
      if (!isObservingJump(now)) {
        jumpEpisodeStartSec = now;
      }
      boolean consistent =
          jumpCount > 0
              && now - lastJumpSec < jumpSequenceTimeoutSec
              && Math.hypot(dx - lastJumpDx, dy - lastJumpDy) < jumpConsistencyMeters
              && Math.abs(MathUtil.angleModulus(dTheta - lastJumpDTheta)) < jumpConsistencyRad;
      jumpCount = consistent ? jumpCount + 1 : 1;
      lastJumpSec = now;
      lastJumpDx = dx;
      lastJumpDy = dy;
      lastJumpDTheta = dTheta;
      int needed = recentCollision ? jumpConfirmCountAfterCollision : jumpConfirmCountNormal;
      if (jumpCount < needed) {
        return Decision.rejected(Result.REJECTED_JUMP_OBSERVING, averagingCount);
      }
      // 連續一致夠多筆：估測位姿真的錯了，接受（用移動中的信任度），累積平均重來
      jumpCount = 0;
      resetAveraging();
      double f = 1.0 + v + movingAngularWeight * w;
      return new Decision(
          Result.ACCEPTED_JUMP, m.sigmaX() * f, m.sigmaY() * f, m.sigmaTheta() * f, 0);
    }
    jumpCount = 0;

    // ---------------- 信任度 ----------------
    boolean stationary = v < stationarySpeedMps;
    if (!stationary) {
      resetAveraging();
      double f = 1.0 + v + movingAngularWeight * w;
      return new Decision(
          Result.ACCEPTED_MOVING, m.sigmaX() * f, m.sigmaY() * f, m.sigmaTheta() * f, 0);
    }
    if (w > averagingMaxAngularSpeedRadPerSec) {
      // 原地轉車中：這一筆不用，累積平均保留
      return Decision.rejected(Result.REJECTED_ROTATING, averagingCount);
    }

    // 靜止：先看是不是被推了、或剛撞過，是的話重新開始累積
    if (lastCollisionSec > lastAcceptedSec) {
      resetAveraging();
    }
    if (averagingCount > 0) {
      recentDeviations.addLast(
          new Deviation(dx, dy, dTheta, m.sigmaX(), m.sigmaY(), m.sigmaTheta()));
      while (recentDeviations.size() > movedDetectWindow) {
        recentDeviations.removeFirst();
      }
      if (recentDeviations.size() == movedDetectWindow && movedDetected()) {
        movedResets++;
        resetAveraging();
      }
    }

    averagingCount = Math.min(averagingCount + 1, averagingMaxCount);
    double std = estimatorStateStdDev * (averagingCount - 1);
    return new Decision(Result.ACCEPTED_AVERAGING, std, std, std, averagingCount);
  }

  /** 最近 3 筆偏差的平均 > 4 個標準誤（σ／√3）：被推了。 */
  private boolean movedDetected() {
    double sumX = 0, sumY = 0, sumT = 0, sigX = 0, sigY = 0, sigT = 0;
    for (Deviation d : recentDeviations) {
      sumX += d.dx();
      sumY += d.dy();
      sumT += d.dTheta();
      sigX += d.sx();
      sigY += d.sy();
      sigT += d.sTheta();
    }
    int n = recentDeviations.size();
    double se = Math.sqrt(n);
    return Math.abs(sumX / n) > movedDetectSigmas * (sigX / n) / se
        || Math.abs(sumY / n) > movedDetectSigmas * (sigY / n) / se
        || Math.abs(sumT / n) > movedDetectSigmas * (sigT / n) / se;
  }

  private void resetAveraging() {
    averagingCount = 0;
    recentDeviations.clear();
  }

  private static boolean finite(double... values) {
    for (double v : values) {
      if (!Double.isFinite(v)) {
        return false;
      }
    }
    return true;
  }

  /** 正在觀察一個還沒確認的大跳動（位姿可能不對，射擊先等一下）。 */
  public boolean isObservingJump(double nowSec) {
    return jumpCount > 0 && nowSec - lastJumpSec < jumpSequenceTimeoutSec;
  }

  /** 這一段大跳動已經觀察多久（沒在觀察時是 0）。 */
  public double getObservingJumpSec(double nowSec) {
    return isObservingJump(nowSec) ? nowSec - jumpEpisodeStartSec : 0.0;
  }

  /** 目前靜止累積平均已經累積幾筆（0 = 沒在累積）。 */
  public int getAveragingCount() {
    return averagingCount;
  }

  public double getLastAcceptedSec() {
    return lastAcceptedSec;
  }

  public Decision getLastDecision() {
    return lastDecision;
  }

  public int getCount(Result result) {
    return counts.get(result);
  }

  /** 被判定「被推了」而重新累積的次數。 */
  public int getMovedResets() {
    return movedResets;
  }
}
