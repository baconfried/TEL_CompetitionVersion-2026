package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.util.OpponentGuard.Opponent;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * OpponentGuard 的延遲補償（2026/11/11）：Pi 送的對手位置是 LiDAR 擷取那一刻的，roboRIO 收到時約 0.1 s 前（定位避障 Pi 實測），
 * 要用 x ＋ vx ×（現在 − 擷取時間 ＋ dt）補到現在。
 */
class OpponentGuardTest {
  private static final double EPS = 1e-9;
  private static final double SAFE = OpponentGuard.safeCenterDistance();

  /** 延遲 100 ms、對手 2 m/s：現在的位置、0.4 s 後的預測都比不補償的往前 20 cm。 */
  @Test
  void latency100msAt2mpsMovesPredictionBy20cm() {
    double capture = 10.0;
    double now = capture + 0.100;
    Opponent o = new Opponent(1, 3.0, 2.0, 2.0, 0.0, true, capture);

    assertEquals(0.100, o.latencySec(now), EPS);
    Translation2d atCapture = new Translation2d(o.x(), o.y());
    Translation2d nowPos = o.position(now);
    assertEquals(3.2, nowPos.getX(), EPS);
    assertEquals(2.0, nowPos.getY(), EPS);
    assertEquals(0.20, nowPos.getDistance(atCapture), EPS);

    // 改之前的 predicted(0.4) 是 x ＋ vx × 0.4，沒算延遲
    Translation2d uncompensated = new Translation2d(o.x() + o.vx() * 0.4, o.y() + o.vy() * 0.4);
    Translation2d predicted = o.predicted(now, OpponentGuard.predictionSec);
    assertEquals(4.0, predicted.getX(), EPS);
    assertEquals(0.20, predicted.getDistance(uncompensated), EPS);
  }

  /** 斜著跑也一樣：位移 = 速度向量 × 延遲。 */
  @Test
  void compensationFollowsVelocityVector() {
    Opponent o = new Opponent(2, 1.0, 1.0, -1.2, 1.6, true, 5.0); // 2 m/s
    Translation2d p = o.position(5.1);
    assertEquals(1.0 - 0.12, p.getX(), EPS);
    assertEquals(1.0 + 0.16, p.getY(), EPS);
    assertEquals(0.20, p.getDistance(new Translation2d(1.0, 1.0)), EPS);
  }

  /** 停著的對手補不補都一樣。 */
  @Test
  void stationaryOpponentUnchanged() {
    Opponent o = new Opponent(3, 4.45, 2.80, 0.0, 0.0, false, 7.0);
    assertEquals(new Translation2d(4.45, 2.80), o.position(7.12));
    assertEquals(new Translation2d(4.45, 2.80), o.predicted(7.12, OpponentGuard.predictionSec));
  }

  /** 擷取時間在未來（時鐘有誤差）不往回推；太舊最多補 maxLatencySec，不會被推到很遠的地方。 */
  @Test
  void latencyIsClamped() {
    Opponent o = new Opponent(4, 2.0, 2.0, 2.0, 0.0, true, 10.0);
    assertEquals(0.0, o.latencySec(9.95), EPS);
    assertEquals(2.0, o.position(9.95).getX(), EPS);
    assertEquals(OpponentGuard.maxLatencySec, o.latencySec(13.0), EPS);
    assertEquals(2.0 + 2.0 * OpponentGuard.maxLatencySec, o.position(13.0).getX(), EPS);
  }

  /**
   * 對手 2 m/s 迎面開來：限速要看補到現在、再往後 0.4 s 的位置（比不補償的近 20 cm），往對手方向的速度上限跟著變小。
   */
  @Test
  void limitUsesCompensatedPrediction() {
    double capture = 20.0;
    double now = capture + 0.1;
    Translation2d robot = new Translation2d(0.0, 2.0);
    // 擷取時在安全距離外 1.5 m，往我們開 2 m/s：現在 1.3 m、0.4 s 後 0.5 m（不補償會算成 0.7 m）
    Opponent o = new Opponent(5, SAFE + 1.5, 2.0, -2.0, 0.0, true, capture);
    ChassisSpeeds limited =
        OpponentGuard.limit(new ChassisSpeeds(3.0, 0.0, 0.0), robot, List.of(o), now);

    assertEquals(OpponentGuard.maxClosingSpeed(0.5), limited.vxMetersPerSecond, 1e-9);
    assertEquals(0.0, limited.vyMetersPerSecond, EPS);
    assertTrue(limited.vxMetersPerSecond < OpponentGuard.maxClosingSpeed(0.7) - 0.1);

    // 擷取當下就判斷（延遲 0）時跟改之前一樣
    ChassisSpeeds atCapture =
        OpponentGuard.limit(new ChassisSpeeds(3.0, 0.0, 0.0), robot, List.of(o), capture);
    assertEquals(OpponentGuard.maxClosingSpeed(0.7), atCapture.vxMetersPerSecond, 1e-9);
  }

  /** 往旁邊、往後開不受影響（補償之後也一樣）。 */
  @Test
  void limitOnlyClosingComponent() {
    Translation2d robot = new Translation2d(0.0, 2.0);
    Opponent o = new Opponent(6, SAFE + 0.3, 2.0, -2.0, 0.0, true, 1.0);
    ChassisSpeeds sideways =
        OpponentGuard.limit(new ChassisSpeeds(0.0, 2.0, 1.0), robot, List.of(o), 1.1);
    assertEquals(0.0, sideways.vxMetersPerSecond, EPS);
    assertEquals(2.0, sideways.vyMetersPerSecond, EPS);
    assertEquals(1.0, sideways.omegaRadiansPerSecond, EPS);
    ChassisSpeeds backward =
        OpponentGuard.limit(new ChassisSpeeds(-1.5, 0.0, 0.0), robot, List.of(o), 1.1);
    assertEquals(-1.5, backward.vxMetersPerSecond, EPS);
  }

  /** 射擊點有沒有被佔住：不補償時 0.4 s 後還在安全範圍外 5 cm，補上 0.1 s 延遲（20 cm）就進來了。 */
  @Test
  void isOccupiedUsesCompensatedPrediction() {
    Translation2d point = new Translation2d(4.45, 2.80);
    double capture = 30.0;
    Opponent o = new Opponent(7, point.getX() + SAFE + 0.85, point.getY(), -2.0, 0.0, true, capture);
    assertFalse(OpponentGuard.isOccupied(point, List.of(o), capture));
    assertTrue(OpponentGuard.isOccupied(point, List.of(o), capture + 0.1));
  }

  /** 離對手還有多遠也用補到現在的位置。 */
  @Test
  void minClearanceUsesCompensatedPosition() {
    Translation2d robot = new Translation2d(1.0, 1.0);
    Opponent o = new Opponent(8, 1.0 + SAFE + 2.0, 1.0, -2.0, 0.0, true, 40.0);
    assertEquals(2.0, OpponentGuard.minClearance(robot, List.of(o), 40.0), 1e-9);
    assertEquals(1.8, OpponentGuard.minClearance(robot, List.of(o), 40.1), 1e-9);
    assertEquals(
        Double.POSITIVE_INFINITY, OpponentGuard.minClearance(robot, List.of(), 40.1), 0.0);
  }
}
