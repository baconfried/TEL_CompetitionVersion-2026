package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import frc.robot.FieldConstants;
import frc.robot.shooting.ShotTarget;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Deque;
import java.util.List;
import org.littletonrobotics.junction.Logger;

/**
 * 用相機修正車頭目標角（計畫書「轉車瞄準流程」第 3 步、「YOLO 瞄準修正」）。
 *
 * <ul>
 *   <li>Pi 每一幀送「目標格、偏角（往左為正）、拍照時間」。這裡用<b>拍照當下</b>的位姿算出「照我們的位姿，相機應該看到目標在哪個角度」，
 *       跟相機實際看到的角度相減，就是我們的幾何（位姿／車頭角）在那一刻偏了多少。用拍照當下的位姿比，車子在轉的時候不同幀才能比較。
 *   <li>取最近 5 筆（0.3 s 內）的中位數當修正量，限制在 ±2.5°，加到幾何目標角上。
 *   <li>角速度降到 0.5 rad/s 以下才加入修正（轉太快時相機延遲的誤差大）；沒有資料就只用幾何目標角。
 *   <li>同一格短暫沒資料（球擋住鏡頭、Pi 漏幾幀、或又開始轉車）時，沿用最近一次的修正 1 s，車頭目標才不會跳來跳去。
 * </ul>
 */
public class AimHeadingTracker {
  /** 中位數視窗：5 筆、0.3 s。 */
  public static final int windowSize = 5;

  public static final double maxSampleAgeSec = 0.3;

  /** 至少要有幾筆才用相機 ★ */
  public static final int minSamples = 3;

  /**
   * 修正量上限 ±4°（原本 ±2.5°，計畫書 ±2–3°）。常頂到上限代表位姿或相機外參有偏差。2026/11/19 放寬：不用 LiDAR 時起點車頭偏
   * 2°、幾個小誤差疊在一起要修 2.5–4°（模擬卡 2.5° 時 TEL 打不中、4° 全修好）；Pi 照左中右順序認欄後配錯欄的機會小了。不放到
   * 8°：要修那麼多時前後距離也差很多（仰角照里程計），而且萬一 Pi 退回只靠位姿、配錯一欄（約 16°），錯轉的量限在 4°。
   */
  public static final double maxCorrectionRad = Units.degreesToRadians(4.0);

  /** 角速度超過這個值時不用相機。 */
  public static final double maxYawRateRadPerSec = 0.5;

  /** 同一格沒有新資料時，最近一次的修正沿用多久 ★ */
  public static final double correctionHoldSec = 1.0;

  /** 相機光軸和車頭方向的水平偏差（往左為正）★ 用實際射擊校正（計畫書的 cameraMountYawRad）。 */
  public static final double cameraMountYawRad = 0.0;

  /**
   * 相機在車上的位置（車身座標：往前 x、往左 y，公尺）★ 跟 TEL-PI 的 led_detector.yaml（camera_x、camera_y）是同一個量，量好兩邊一起改。
   * 車頭偏離目標 δ 時，這個值錯 0.2 m 會讓修正量錯約 6%（10/31 對接測試：相機多轉 2°，原本的 0 只修 1.88°）。
   * 11/18 實量：鏡頭架轉軸在車架前緣後 83.6 mm（車中心前 0.166 m），鏡頭在軸前約 15 mm × cos26° → 0.180 m（led_detector.yaml 同時改）。
   */
  public static final Translation2d cameraPositionOnRobot = new Translation2d(0.180, 0.0);

  private record Sample(ShotTarget target, double timestampSec, double angleErrorRad) {}

  private final Deque<Sample> samples = new ArrayDeque<>();
  private int rejectedFastSamples = 0;

  // 最近一次查詢的結果（記錄用）
  private double lastCorrectionRad = 0.0;
  private int lastSampleCount = 0;
  private boolean lastUsedCamera = false;
  private boolean lastClamped = false;
  private boolean lastHeld = false;

  // 最近一次「有足夠資料」算出的修正（短暫沒資料時沿用）
  private ShotTarget heldTarget = null;
  private double heldCorrectionRad = 0.0;
  private double heldSinceSec = Double.NEGATIVE_INFINITY;

  /**
   * 加入一筆相機量測。
   *
   * @param target Pi 量的是哪一格
   * @param yawOffsetRad 目標相對相機光軸的偏角（往左為正）
   * @param captureTimestampSec 拍照時間（NT server 時間）
   * @param poseAtCapture 拍照當下的位姿（Drive.samplePoseAt）
   * @param yawRateRadPerSec 拍照前後的角速度
   */
  public void addSample(
      ShotTarget target,
      double yawOffsetRad,
      double captureTimestampSec,
      Pose2d poseAtCapture,
      double yawRateRadPerSec) {
    if (!Double.isFinite(yawOffsetRad) || !Double.isFinite(captureTimestampSec)) {
      return;
    }
    if (Math.abs(yawRateRadPerSec) > maxYawRateRadPerSec) {
      rejectedFastSamples++;
      return;
    }
    double measured = poseAtCapture.getRotation().getRadians() + cameraMountYawRad + yawOffsetRad;
    double expected = expectedCameraBearing(poseAtCapture, target);
    double error = MathUtil.angleModulus(measured - expected);
    samples.addLast(new Sample(target, captureTimestampSec, error));
    while (samples.size() > 4 * windowSize) {
      samples.removeFirst();
    }
  }

  /** 照這個位姿，相機看目標應該在哪個場地角度（洞真正的水平位置，有算板子往後仰；Pi 送的就是看到那個洞的方位角）。 */
  public static double expectedCameraBearing(Pose2d robotPose, ShotTarget target) {
    Translation2d camera =
        robotPose
            .getTranslation()
            .plus(cameraPositionOnRobot.rotateBy(robotPose.getRotation()));
    Translation2d toTarget = FieldConstants.holeTarget(target).minus(camera);
    return Math.atan2(toTarget.getY(), toTarget.getX());
  }

  /**
   * 車頭目標角要加多少修正（rad，往左為正）；沒有可用的相機資料時是 0。
   *
   * @param target 現在要射的目標
   * @param nowSec 現在時間
   * @param currentYawRateRadPerSec 現在的角速度
   */
  public double getCorrectionRad(ShotTarget target, double nowSec, double currentYawRateRadPerSec) {
    lastUsedCamera = false;
    lastClamped = false;
    lastHeld = false;
    lastCorrectionRad = 0.0;
    lastSampleCount = 0;
    if (Math.abs(currentYawRateRadPerSec) > maxYawRateRadPerSec) {
      return held(target, nowSec);
    }

    List<Double> errors = new ArrayList<>();
    var it = samples.descendingIterator(); // 新的在後面
    while (it.hasNext() && errors.size() < windowSize) {
      Sample s = it.next();
      double age = nowSec - s.timestampSec();
      if (s.target() != target || age > maxSampleAgeSec || age < -0.05) {
        continue;
      }
      errors.add(s.angleErrorRad());
    }
    lastSampleCount = errors.size();
    if (errors.size() < minSamples) {
      return held(target, nowSec);
    }

    double correction = median(errors);
    double clamped = MathUtil.clamp(correction, -maxCorrectionRad, maxCorrectionRad);
    lastClamped = clamped != correction;
    lastCorrectionRad = clamped;
    lastUsedCamera = true;
    heldTarget = target;
    heldCorrectionRad = clamped;
    heldSinceSec = nowSec;
    return clamped;
  }

  /** 沒有新資料：同一格在 1 s 內算過修正就沿用，不然是 0。 */
  private double held(ShotTarget target, double nowSec) {
    if (target == heldTarget && nowSec - heldSinceSec <= correctionHoldSec) {
      lastHeld = true;
      lastUsedCamera = true;
      lastCorrectionRad = heldCorrectionRad;
      return heldCorrectionRad;
    }
    return 0.0;
  }

  /** 幾何目標角加上相機修正。 */
  public Rotation2d blend(
      ShotTarget target, Rotation2d geometricHeading, double nowSec, double currentYawRateRadPerSec) {
    return new Rotation2d(
        geometricHeading.getRadians()
            + getCorrectionRad(target, nowSec, currentYawRateRadPerSec));
  }

  private static double median(List<Double> values) {
    List<Double> sorted = new ArrayList<>(values);
    Collections.sort(sorted);
    int n = sorted.size();
    return n % 2 == 1 ? sorted.get(n / 2) : 0.5 * (sorted.get(n / 2 - 1) + sorted.get(n / 2));
  }

  /** 換場、重設位姿時清掉舊資料。 */
  public void clear() {
    samples.clear();
    heldTarget = null;
  }

  public double getLastCorrectionRad() {
    return lastCorrectionRad;
  }

  public boolean isUsingCamera() {
    return lastUsedCamera;
  }

  public void log() {
    Logger.recordOutput("Aim/CameraCorrectionDeg", Units.radiansToDegrees(lastCorrectionRad));
    Logger.recordOutput("Aim/CameraSampleCount", lastSampleCount);
    Logger.recordOutput("Aim/CameraUsed", lastUsedCamera);
    Logger.recordOutput("Aim/CameraClamped", lastClamped);
    Logger.recordOutput("Aim/CameraHeld", lastHeld);
    Logger.recordOutput("Aim/CameraRejectedFastSamples", rejectedFastSamples);
  }
}
