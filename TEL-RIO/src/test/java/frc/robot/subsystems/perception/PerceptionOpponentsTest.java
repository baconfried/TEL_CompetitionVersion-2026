package frc.robot.subsystems.perception;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import frc.robot.util.OpponentGuard.Opponent;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Perception 怎麼收 /pi/opponents（2026/11/11）：帶著擷取時間（延遲補償），以及「定位避障 Pi 在線、但對手資料停了」要當成看不到對手。
 *
 * <p>用 HAL 的模擬時鐘（{@code Timer.getTimestamp()}），一次走 20 ms，跟 roboRIO 的迴圈一樣。
 */
class PerceptionOpponentsTest {
  private static final double DT = 0.02;

  /** 假的定位避障 Pi：heartbeat 每個迴圈加一；對手陣列由測試直接設。 */
  private static final class FakeNavPi implements PerceptionIO {
    boolean heartbeatRunning = true;
    long heartbeat = 0;
    double[] opponents = new double[] {};

    @Override
    public void updateInputs(PerceptionIOInputs inputs) {
      if (heartbeatRunning) heartbeat++;
      inputs.heartbeat = heartbeat;
      inputs.opponents = opponents;
    }
  }

  private FakeNavPi pi;
  private Perception perception;

  @BeforeAll
  static void initHal() {
    assertTrue(HAL.initialize(500, 0));
  }

  @BeforeEach
  void setUp() {
    SimHooks.pauseTiming();
    SimHooks.restartTiming();
    SimHooks.stepTiming(1.0);
    pi = new FakeNavPi();
    perception = new Perception(pi);
  }

  @AfterEach
  void tearDown() {
    SimHooks.resumeTiming();
  }

  /** 走一個迴圈（20 ms）再跑 Perception.periodic()。 */
  private void step() {
    SimHooks.stepTiming(DT);
    perception.periodic();
  }

  private void steps(int n) {
    for (int i = 0; i < n; i++) step();
  }

  /** opponent_tracker 送一筆：擷取時間 = 現在 − latency，一台對手。 */
  private void sendOpponent(double latencySec, double x, double y, double vx, double vy) {
    double capture = Timer.getTimestamp() - latencySec;
    pi.opponents = new double[] {capture, 1, x, y, vx, vy, 1};
  }

  @Test
  void opponentCarriesCaptureTime() {
    steps(5);
    double capture = Timer.getTimestamp() - 0.1;
    pi.opponents = new double[] {capture, 3, 4.0, 2.5, 2.0, 0.0, 1};
    step();

    assertTrue(perception.isOpponentDataFresh());
    List<Opponent> opp = perception.getOpponents();
    assertEquals(1, opp.size());
    Opponent o = opp.get(0);
    assertEquals(3, o.id());
    assertEquals(capture, o.captureSec(), 1e-12);
    assertTrue(o.moving());
    // 這個迴圈的「現在」比擷取時間晚 0.1 s ＋ 一個迴圈（20 ms；Pi 送出後 roboRIO 下一個迴圈才讀到）
    double now = Timer.getTimestamp();
    assertEquals(0.12, o.latencySec(now), 1e-6);
    assertEquals(4.0 + 2.0 * 0.12, o.position(now).getX(), 1e-6);
  }

  /** 沒有對手時 Pi 只送擷取時間：資料是新的、清單是空的（＝真的沒有對手，不用降速）。 */
  @Test
  void emptyListWithCaptureTimeIsFresh() {
    for (int i = 0; i < 30; i++) {
      if (i % 5 == 0) pi.opponents = new double[] {Timer.getTimestamp() - 0.1};
      step();
      if (i >= 1) assertTrue(perception.isOpponentDataFresh(), "第 " + i + " 個迴圈");
    }
    assertTrue(perception.getOpponents().isEmpty());
  }

  /** 從來沒收到過（上半場 Pi 不追蹤、NT 的預設值是空陣列）：不是新的。 */
  @Test
  void neverReceivedIsNotFresh() {
    steps(50);
    assertTrue(perception.isNavPiOnline());
    assertFalse(perception.isOpponentDataFresh());
    assertTrue(perception.getOpponents().isEmpty());
  }

  /**
   * 定位避障 Pi 在線（heartbeat 照跳），opponent_tracker 當掉：最後一筆變了之後 0.5 s 內還用，超過就當成看不到對手；重開之後恢復。
   */
  @Test
  void trackerStopsWhilePiOnline() {
    // 10 Hz 正常送 1 s
    for (int i = 0; i < 50; i++) {
      if (i % 5 == 0) sendOpponent(0.1, 3.0, 2.0, 0.0, 0.0);
      step();
    }
    assertTrue(perception.isOpponentDataFresh());
    assertEquals(1, perception.getOpponents().size());

    // 當掉：NT 上留著最後的值，不再變
    double lastChangeSec = Timer.getTimestamp() - 4 * DT; // 最後一筆是第 45 個迴圈讀到的（4 個迴圈前）
    double staleAfterSec = Double.NaN;
    for (int i = 0; i < 50; i++) {
      step();
      assertTrue(perception.isNavPiOnline());
      if (Double.isNaN(staleAfterSec) && !perception.isOpponentDataFresh()) {
        staleAfterSec = Timer.getTimestamp() - lastChangeSec;
      }
    }
    assertFalse(Double.isNaN(staleAfterSec), "對手資料停了卻一直當成新的");
    assertTrue(
        staleAfterSec >= 0.5 - 1e-6 && staleAfterSec <= 0.5 + DT + 1e-6, "過期的時間 " + staleAfterSec);
    assertFalse(perception.isOpponentDataFresh());
    assertTrue(perception.getOpponents().isEmpty(), "過期的對手資料不能用");

    // 重開（launch 2 s 後 respawn）：一收到新的就恢復
    sendOpponent(0.1, 3.5, 2.0, 0.0, 0.0);
    step();
    assertTrue(perception.isOpponentDataFresh());
    assertEquals(3.5, perception.getOpponents().get(0).x(), 1e-12);
  }

  /** 定位避障 Pi 離線（heartbeat 停了）時對手資料也不是新的，即使陣列還在變。 */
  @Test
  void navPiOfflineIsNotFresh() {
    for (int i = 0; i < 20; i++) {
      if (i % 5 == 0) sendOpponent(0.1, 3.0, 2.0, 0.0, 0.0);
      step();
    }
    assertTrue(perception.isOpponentDataFresh());
    pi.heartbeatRunning = false;
    for (int i = 0; i < 40; i++) {
      if (i % 5 == 0) sendOpponent(0.1, 3.0, 2.0, 0.0, 0.0);
      step();
    }
    assertFalse(perception.isNavPiOnline());
    assertFalse(perception.isOpponentDataFresh());
    assertTrue(perception.getOpponents().isEmpty());
  }
}
