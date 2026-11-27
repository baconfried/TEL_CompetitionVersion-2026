package frc.robot.util;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.subsystems.drive.DriveConstants;
import frc.robot.subsystems.perception.PerceptionConstants;
import java.util.List;

/**
 * 下半場的對手應對（計畫書「對手偵測與避障」的 roboRIO 規則）。Nav2 的 costmap 會繞開對手，這裡是最後一道限速。
 *
 * <ul>
 *   <li>安全範圍：對手中心周圍「半對角線 35 cm＋邊界 20 cm」，再加上我方車體外框的半對角線（約 35 cm）。
 *   <li>依距離限速：往對手方向的速度 v 要滿足 v × 0.2 s＋v² ／（2 × 6 m/s²）≤ 剩下的距離（3 m/s 約需 1.35 m）。
 *       只限制「靠近對手」的分量，往旁邊、往後都不受影響。
 *   <li>看 0.4 s 後的預測位置，也看現在的位置，取比較嚴的那個（不要只看 moving 旗標，判斷有約 0.6 s 延遲）。
 *   <li>延遲補償（2026/11/11）：Pi 送的位置是 LiDAR 擷取那一刻的，roboRIO 收到時已經約 0.1 s 前（定位避障 Pi 實測 95% 0.12 s）。
 *       「現在的位置」用 x ＋ vx ×（現在 − 擷取時間），「0.4 s 後」用 x ＋ vx ×（現在 − 擷取時間 ＋ 0.4）。對手 2 m/s 時不補會差約 20 cm。
 *       「現在」要跟擷取時間同一個時鐘：擷取時間是 NT server 時間，roboRIO 就是 NT server，用 {@code Timer.getTimestamp()}。
 * </ul>
 */
public final class OpponentGuard {
  private OpponentGuard() {}

  /**
   * Pi 傳來的一台對手（場地座標，擷取那一刻的位置；α-β 濾波的速度）。
   *
   * @param captureSec LiDAR 擷取時間（/pi/opponents 的第一個數，NT server 時間＝roboRIO 的 {@code Timer.getTimestamp()} 同一個時鐘）
   */
  public record Opponent(
      int id, double x, double y, double vx, double vy, boolean moving, double captureSec) {
    /** 擷取到 nowSec 過了多久（延遲補償用；限制在 0 ～ {@link #maxLatencySec}，時間怪怪的資料才不會被推到很遠的地方）。 */
    public double latencySec(double nowSec) {
      return MathUtil.clamp(nowSec - captureSec, 0.0, maxLatencySec);
    }

    /** nowSec 這一刻的位置：x ＋ vx ×（現在 − 擷取時間）。 */
    public Translation2d position(double nowSec) {
      return predicted(nowSec, 0.0);
    }

    /** nowSec 再過 dtSec 秒的預測位置：x ＋ vx ×（現在 − 擷取時間 ＋ dt）。 */
    public Translation2d predicted(double nowSec, double dtSec) {
      double t = latencySec(nowSec) + dtSec;
      return new Translation2d(x + vx * t, y + vy * t);
    }
  }

  public static final double predictionSec = 0.4;

  /** 延遲補償最多補這麼久（跟 PerceptionConstants.opponentsMaxAgeSec 一樣；平常約 0.1 s）。 */
  public static final double maxLatencySec = PerceptionConstants.opponentsMaxAgeSec;

  public static final double opponentHalfDiagonalMeters = 0.35;
  public static final double marginMeters = 0.20; // 計畫書：15–25 cm ★
  public static final double ourHalfDiagonalMeters =
      Math.hypot(DriveConstants.halfFrameLength, DriveConstants.halfFrameWidth);
  public static final double reactionTimeSec = 0.2;
  public static final double brakingDecelMps2 = 6.0;

  /** 兩台車中心至少要保持的距離。 */
  public static double safeCenterDistance() {
    return opponentHalfDiagonalMeters + marginMeters + ourHalfDiagonalMeters;
  }

  /** 還剩 remaining 公尺時，往對手方向最多可以多快（v·t + v²/2a = d 的正根）。 */
  public static double maxClosingSpeed(double remainingMeters) {
    if (remainingMeters <= 0.0) {
      return 0.0;
    }
    double t = reactionTimeSec;
    double a = brakingDecelMps2;
    return a * (-t + Math.sqrt(t * t + 2.0 * remainingMeters / a));
  }

  /**
   * 依對手距離限制場地座標速度（只限制靠近對手的分量）。
   *
   * @param nowSec 現在（{@code Timer.getTimestamp()}），用來把對手從擷取時間補到現在
   */
  public static ChassisSpeeds limit(
      ChassisSpeeds fieldSpeeds, Translation2d robot, List<Opponent> opponents, double nowSec) {
    double vx = fieldSpeeds.vxMetersPerSecond;
    double vy = fieldSpeeds.vyMetersPerSecond;
    for (Opponent o : opponents) {
      for (Translation2d p :
          new Translation2d[] {o.position(nowSec), o.predicted(nowSec, predictionSec)}) {
        Translation2d toOpp = p.minus(robot);
        double dist = toOpp.getNorm();
        if (dist < 1e-6) {
          continue;
        }
        double ux = toOpp.getX() / dist;
        double uy = toOpp.getY() / dist;
        double closing = vx * ux + vy * uy;
        double allowed = maxClosingSpeed(dist - safeCenterDistance());
        if (closing > allowed) {
          double excess = closing - allowed;
          vx -= excess * ux;
          vy -= excess * uy;
        }
      }
    }
    return new ChassisSpeeds(vx, vy, fieldSpeeds.omegaRadiansPerSecond);
  }

  /** 這個點有沒有被對手佔住（現在或 0.4 s 後在安全範圍內；都從擷取時間補到 nowSec）。 */
  public static boolean isOccupied(Translation2d point, List<Opponent> opponents, double nowSec) {
    for (Opponent o : opponents) {
      if (o.position(nowSec).getDistance(point) < safeCenterDistance()
          || o.predicted(nowSec, predictionSec).getDistance(point) < safeCenterDistance()) {
        return true;
      }
    }
    return false;
  }

  /** 離最近一台對手（nowSec 的位置）還有多遠（扣掉安全範圍）；沒有對手時是正無限大。 */
  public static double minClearance(Translation2d robot, List<Opponent> opponents, double nowSec) {
    double min = Double.POSITIVE_INFINITY;
    for (Opponent o : opponents) {
      min = Math.min(min, o.position(nowSec).getDistance(robot) - safeCenterDistance());
    }
    return min;
  }
}
