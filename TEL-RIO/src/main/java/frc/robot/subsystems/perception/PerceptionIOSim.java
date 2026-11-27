package frc.robot.subsystems.perception;

import static frc.robot.subsystems.perception.PerceptionConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.TimeInterpolatableBuffer;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.shooting.ShotTarget;
import frc.robot.util.AimHeadingTracker;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.function.Supplier;

/**
 * 電腦模擬用的「假 Orange Pi」（兩片）：照 NT 規範產生兩個 heartbeat、AMCL 位姿（加雜訊）、LED 指定格、相機偏角、簡化的 Nav2 速度指令，
 * 讓整場自動可以在電腦上跑一遍。欄位是 public 的，模擬時可以讓其中一片離線、Nav2 不送指令、對手追蹤當掉等（儀表板的 Sim/NavPiOnline、
 * Sim/VisionPiOnline 就是改這裡的開關）。
 */
public class PerceptionIOSim implements PerceptionIO {
  /** 最近建立的那一個（測試用）。 */
  public static PerceptionIOSim last;

  private final Supplier<Pose2d> truePose;
  private final Random rng = new Random(6998);

  // ---------------- 模擬開關 ----------------
  /** 定位避障 Pi 在線：/pi/heartbeat、LiDAR 位姿、Nav2、對手。 */
  public boolean navPiOnline = true;

  /** 視覺 Pi 在線：/pi/vision/heartbeat、LED 指定格、相機偏角。 */
  public boolean visionPiOnline = true;

  public boolean lidarEnabled = true;
  public boolean cameraEnabled = true;
  public boolean nav2Enabled = true;

  /** Nav2 在收到目標後這麼久就不再送指令（模擬 Nav2 當掉）。 */
  public double nav2StopsAfterSec = Double.POSITIVE_INFINITY;

  /** Nav2 在收到目標後這麼久回報失敗（模擬規劃不出路徑）。 */
  public double nav2FailsAfterSec = Double.POSITIVE_INFINITY;

  /** 亮燈的 TEL 洞：0 左、1 中、2 右（−1 = 判斷不出來）。預設隨機。 */
  public int designatedCell;

  /** 開賽後多久判斷出 LED（DesignatedCellVoter 要 6 幀中 4 幀）。 */
  public double designatedDelaySec = 1.0;

  public double lidarNoiseMeters = 0.025;
  public double lidarNoiseRad = Units.degreesToRadians(0.66);
  public double lidarSigmaMeters = 0.03;
  public double lidarSigmaRad = Units.degreesToRadians(1.0);
  public double lidarLatencySec = 0.05;

  /** LiDAR 位姿的固定偏差（模擬地圖或安裝角度沒校好）。 */
  public Translation2d lidarBias = Translation2d.kZero;

  public double aimNoiseRad = Units.degreesToRadians(0.1);
  public double aimLatencySec = 0.03;

  public double navMaxSpeed = 2.0;
  public double navMaxAccel = 2.5;
  public double navMaxOmega = 3.0;
  public double navGoalToleranceMeters = 0.1;

  /** 模擬的對手：每台 {id, x, y, vx, vy}（現在的真實位置，等速直線）。 */
  public final List<double[]> opponents = new ArrayList<>();

  /**
   * opponent_tracker 在跑：下半場（/rio/phase 的半場是 SECOND，disable 時也是）每 0.1 s 送一次 /pi/opponents，沒有對手時只有擷取時間。
   * false = 當掉（定位避障 Pi 的 heartbeat 照跳，NT 上留著最後的值）。
   */
  public boolean opponentTrackerRunning = true;

  /** /pi/opponents 的擷取時間比 roboRIO 收到早這麼久（定位避障 Pi 11/11 實測約 0.1 s，95% 0.12 s）；位置是擷取那一刻的。 */
  public double opponentLatencySec = 0.1;

  // ---------------- 記錄（測試用） ----------------
  public int navGoalsReceived = 0;
  public int navCancelsReceived = 0;
  public Pose2d lastNavGoal = null;
  public Pose2d lastInitialPose = null;
  public int odometryMessages = 0;
  public String lastHalf = "";
  public String lastPhase = "";
  public int lastAimTarget = -1;

  // ---------------- 內部狀態 ----------------
  /** 最近 1 s 的真實位姿：量測要用擷取當下的位姿算（跟真的 Pi 一樣），不然內容是「現在」、時間戳卻是延遲前，估測器會被拉偏。 */
  private final TimeInterpolatableBuffer<Pose2d> truthHistory =
      TimeInterpolatableBuffer.createBuffer(1.0);

  private long navHeartbeat = 0;
  private double nextNavHeartbeat = 0.0;
  private long visionHeartbeat = 0;
  private double nextVisionHeartbeat = 0.0;
  private double nextLidar = 0.0;
  private double nextAim = 0.0;
  private double nextNav = 0.0;
  private double nextOpponents = 0.0;
  private double lastUpdate = -1.0;
  private double enabledSince = -1.0;
  private Pose2d navGoal = null;
  private int navGoalId = 0;
  private int navStatus = navStatusIdle;
  private double navGoalTime = 0.0;
  private double cmdVx = 0.0;
  private double cmdVy = 0.0;
  private double[] navCmd = new double[] {};
  private double[] navStatusOut = new double[] {};
  private double[] opponentsOut = new double[] {};
  private long designatedOut = -1;

  /**
   * @param truePose 模擬中的真實位姿（用純里程計：模擬裡輪子不會打滑，所以就是真值）
   */
  public PerceptionIOSim(Supplier<Pose2d> truePose) {
    this.truePose = truePose;
    designatedCell = rng.nextInt(3);
    last = this;
  }

  @Override
  public void updateInputs(PerceptionIOInputs inputs) {
    double now = Timer.getTimestamp();
    double dt = lastUpdate < 0.0 ? 0.02 : now - lastUpdate;
    lastUpdate = now;
    if (DriverStation.isEnabled() && enabledSince < 0.0) {
      enabledSince = now;
    }
    for (double[] o : opponents) {
      o[1] += o[3] * dt;
      o[2] += o[4] * dt;
    }

    inputs.lidarTimestamps = new double[] {};
    inputs.lidarX = new double[] {};
    inputs.lidarY = new double[] {};
    inputs.lidarTheta = new double[] {};
    inputs.lidarSigmaX = new double[] {};
    inputs.lidarSigmaY = new double[] {};
    inputs.lidarSigmaTheta = new double[] {};
    inputs.aimTargets = new long[] {};
    inputs.aimYawRad = new double[] {};
    inputs.aimTimestamps = new double[] {};

    Pose2d truth = truePose.get();
    truthHistory.addSample(now, truth);

    // ================= 定位避障 Pi =================
    // 離線（當掉）：NT 上留著最後的值，但 heartbeat 不再變、也沒有新的量測
    if (navPiOnline) {
      if (now >= nextNavHeartbeat) {
        navHeartbeat++;
        nextNavHeartbeat = now + 0.1;
      }

      // AMCL 位姿：10 Hz，加雜訊與延遲
      if (lidarEnabled && now >= nextLidar) {
        nextLidar = now + 0.1;
        double capture = now - lidarLatencySec;
        Pose2d captured = truthHistory.getSample(capture).orElse(truth);
        inputs.lidarTimestamps = new double[] {capture};
        inputs.lidarX = new double[] {captured.getX() + lidarBias.getX() + gauss(lidarNoiseMeters)};
        inputs.lidarY = new double[] {captured.getY() + lidarBias.getY() + gauss(lidarNoiseMeters)};
        inputs.lidarTheta =
            new double[] {
              MathUtil.angleModulus(captured.getRotation().getRadians() + gauss(lidarNoiseRad))
            };
        inputs.lidarSigmaX = new double[] {lidarSigmaMeters};
        inputs.lidarSigmaY = new double[] {lidarSigmaMeters};
        inputs.lidarSigmaTheta = new double[] {lidarSigmaRad};
      }

      // 簡化的 Nav2：朝目標點走（有加減速限制），20 Hz
      if (navGoal != null && now - navGoalTime >= nav2FailsAfterSec) {
        navStatus = navStatusFailed;
      } else if (nav2Enabled && navGoal != null && now >= nextNav && now - navGoalTime < nav2StopsAfterSec) {
        nextNav = now + 0.05;
        runNav(truth, now);
      }
      navStatusOut = new double[] {navGoalId, navStatus};

      // 對手（opponent_tracker）：跟真的一樣只在下半場、每一圈掃描（10 Hz）送；位置是擷取那一刻的（現在往回推延遲）
      if (opponentTrackerRunning && lastHalf.equals("SECOND") && now >= nextOpponents) {
        nextOpponents = now + 0.1;
        double[] arr = new double[1 + 6 * opponents.size()];
        arr[0] = now - opponentLatencySec;
        int i = 1;
        for (double[] o : opponents) {
          boolean moving = Math.hypot(o[3], o[4]) > 0.25;
          arr[i++] = o[0];
          arr[i++] = o[1] - o[3] * opponentLatencySec;
          arr[i++] = o[2] - o[4] * opponentLatencySec;
          arr[i++] = o[3];
          arr[i++] = o[4];
          arr[i++] = moving ? 1.0 : 0.0;
        }
        opponentsOut = arr;
      }
    }
    inputs.heartbeat = navHeartbeat;
    inputs.navCmdVel = navCmd;
    inputs.navStatus = navStatusOut;
    inputs.opponents = opponentsOut;

    // ================= 視覺 Pi =================
    if (visionPiOnline) {
      if (now >= nextVisionHeartbeat) {
        visionHeartbeat++;
        nextVisionHeartbeat = now + 0.1;
      }

      // LED 指定格：開賽後一段時間才判斷出來
      designatedOut =
          enabledSince >= 0.0 && now - enabledSince >= designatedDelaySec ? designatedCell : -1;

      // 相機偏角：只在 AIM／SHOOT 階段、有目標時（30 Hz）
      boolean aiming = lastPhase.equals("AIM") || lastPhase.equals("SHOOT");
      if (cameraEnabled && aiming && lastAimTarget >= 0 && now >= nextAim) {
        nextAim = now + 1.0 / 30.0;
        ShotTarget target = ShotTarget.values()[lastAimTarget];
        double capture = now - aimLatencySec;
        Pose2d captured = truthHistory.getSample(capture).orElse(truth);
        double bearing = AimHeadingTracker.expectedCameraBearing(captured, target);
        double yaw =
            MathUtil.angleModulus(
                bearing - captured.getRotation().getRadians() - AimHeadingTracker.cameraMountYawRad);
        inputs.aimTargets = new long[] {lastAimTarget};
        inputs.aimYawRad = new double[] {yaw + gauss(aimNoiseRad)};
        inputs.aimTimestamps = new double[] {capture};
      }
    }
    inputs.visionHeartbeat = visionHeartbeat;
    inputs.designatedCell = designatedOut;
  }

  private void runNav(Pose2d truth, double now) {
    Translation2d error = navGoal.getTranslation().minus(truth.getTranslation());
    double dist = error.getNorm();
    double thetaError =
        MathUtil.angleModulus(navGoal.getRotation().getRadians() - truth.getRotation().getRadians());
    double desiredVx = 0.0;
    double desiredVy = 0.0;
    if (dist < navGoalToleranceMeters && Math.abs(thetaError) < Units.degreesToRadians(5.0)) {
      navStatus = navStatusArrived;
    } else {
      navStatus = navStatusNavigating;
      double speed = Math.min(navMaxSpeed, Math.sqrt(2.0 * navMaxAccel * Math.max(dist - 0.03, 0.0)));
      if (dist > 1e-6) {
        desiredVx = error.getX() / dist * speed;
        desiredVy = error.getY() / dist * speed;
      }
    }
    // 加速度限制
    double maxDv = navMaxAccel * 0.05;
    double dvx = desiredVx - cmdVx;
    double dvy = desiredVy - cmdVy;
    double dv = Math.hypot(dvx, dvy);
    if (dv > maxDv) {
      dvx *= maxDv / dv;
      dvy *= maxDv / dv;
    }
    cmdVx += dvx;
    cmdVy += dvy;
    double omega =
        navStatus == navStatusArrived ? 0.0 : MathUtil.clamp(3.0 * thetaError, -navMaxOmega, navMaxOmega);
    // 換成車身座標
    Translation2d robotRelative = new Translation2d(cmdVx, cmdVy).rotateBy(truth.getRotation().unaryMinus());
    navCmd = new double[] {robotRelative.getX(), robotRelative.getY(), omega, now, navGoalId};
  }

  private double gauss(double sigma) {
    return rng.nextGaussian() * sigma;
  }

  @Override
  public void publishOdometry(double[] odom, double timestampSec) {
    odometryMessages++;
  }

  @Override
  public void publishPhase(String half, String phase, String target) {
    lastHalf = half;
    lastPhase = phase;
  }

  @Override
  public void publishAimTarget(int targetIndex) {
    lastAimTarget = targetIndex;
  }

  @Override
  public void publishNavGoal(int goalId, Pose2d goal) {
    navGoalsReceived++;
    lastNavGoal = goal;
    navGoal = goal;
    navGoalId = goalId;
    navStatus = navStatusNavigating;
    navGoalTime = Timer.getTimestamp();
    nextNav = 0.0;
  }

  @Override
  public void cancelNavGoal(int goalId) {
    navCancelsReceived++;
    if (goalId == navGoalId) {
      navGoal = null;
      navStatus = navStatusIdle;
      cmdVx = 0.0;
      cmdVy = 0.0;
    }
  }

  @Override
  public void publishInitialPose(Pose2d pose, double timestampSec) {
    lastInitialPose = pose;
  }
}
