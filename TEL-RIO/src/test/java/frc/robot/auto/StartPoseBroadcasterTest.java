package frc.robot.auto;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.FieldConstants;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.Test;

/**
 * disable 時就送起點（2026/11/12）：定位避障 Pi 的 AMCL 開賽前就要在對的起始框，開賽第一段 Nav2 才規劃得出來。nav_bridge 只用 1 s 內的
 * /rio/initial_pose，所以改了要馬上送、之後每 1 s 送一次。
 */
class StartPoseBroadcasterTest {
  private static final double DT = 0.02; // roboRIO 一個迴圈
  private static final Pose2d LEFT = FieldConstants.leftStartPose;
  private static final Pose2d RIGHT = FieldConstants.rightStartPose;

  /** 照 50 Hz 跑 seconds 秒（從 startSec 開始），回傳每一次送出的時間。 */
  private static List<Double> run(
      StartPoseBroadcaster b, double startSec, double seconds, boolean allowed, Pose2d pose) {
    List<Double> sent = new ArrayList<>();
    int loops = (int) Math.round(seconds / DT);
    double t = startSec;
    for (int i = 0; i < loops; i++) {
      // 時間用累加的（跟真的迴圈一樣有浮點誤差）
      if (b.update(t, allowed, pose).isPresent()) {
        sent.add(t);
      }
      t += DT;
    }
    return sent;
  }

  @Test
  void sendsImmediatelyThenEverySecond() {
    StartPoseBroadcaster b = new StartPoseBroadcaster();
    List<Double> sent = run(b, 5.0, 3.5, true, LEFT);
    // 第一圈馬上送，之後 1、2、3 s 各一次（不會因為浮點誤差拖到下一圈）
    assertEquals(4, sent.size(), sent.toString());
    for (int k = 0; k < sent.size(); k++) {
      assertEquals(5.0 + k, sent.get(k), 1e-6);
    }
  }

  @Test
  void sentPoseIsTheSelectedStartPose() {
    StartPoseBroadcaster b = new StartPoseBroadcaster();
    Optional<Pose2d> first = b.update(1.0, true, RIGHT);
    assertTrue(first.isPresent());
    assertEquals(RIGHT, first.get());
  }

  @Test
  void changingSideSendsRightAway() {
    StartPoseBroadcaster b = new StartPoseBroadcaster();
    assertTrue(b.update(1.0, true, RIGHT).isPresent());
    assertTrue(b.update(1.02, true, RIGHT).isEmpty());
    // 儀表板換到左側：下一圈就送新的起點，1 s 從這裡重新算
    Optional<Pose2d> changed = b.update(1.30, true, LEFT);
    assertTrue(changed.isPresent());
    assertEquals(LEFT, changed.get());
    assertTrue(b.update(2.00, true, LEFT).isEmpty());
    assertTrue(b.update(2.30, true, LEFT).isPresent());
  }

  @Test
  void notAllowedSendsNothingAndResumesImmediately() {
    StartPoseBroadcaster b = new StartPoseBroadcaster();
    assertTrue(b.update(1.0, true, LEFT).isPresent());
    // 不能送（例如選了「接續」）：一筆都不送
    assertTrue(run(b, 1.02, 3.0, false, LEFT).isEmpty());
    // 改回來：馬上送（不用等到上次之後 1 s）
    assertTrue(b.update(4.10, true, LEFT).isPresent());
    assertTrue(b.update(4.12, true, LEFT).isEmpty());
  }

  @Test
  void intervalNeverLongerThanNavBridgeLimit() {
    // nav_bridge 只用 1 s 內的 /rio/initial_pose：Pi 重連時 NT 重送的那一筆最多是 1 個週期＋1 圈前的
    StartPoseBroadcaster b = new StartPoseBroadcaster();
    List<Double> sent = run(b, 1.0, 60.0, true, LEFT);
    assertEquals(60, sent.size());
    for (int k = 1; k < sent.size(); k++) {
      double gap = sent.get(k) - sent.get(k - 1);
      assertTrue(gap <= StartPoseBroadcaster.periodSec + 1e-6, "第 " + k + " 次隔了 " + gap + " s");
    }
  }

  @Test
  void allowedOnlyWhileDisabledBeforeFirstEnableAndNotResume() {
    // disable、這次開機還沒 enable 過、不是「接續」：送
    assertTrue(StartPoseBroadcaster.allowed(true, false, false));
    // enable 了（自動開始時 MatchAuto 自己送）
    assertFalse(StartPoseBroadcaster.allowed(false, false, false));
    assertFalse(StartPoseBroadcaster.allowed(false, true, false));
    // enable 過之後又 disable（比賽中斷線、自動和手動之間）：車子不在起始框，不送
    assertFalse(StartPoseBroadcaster.allowed(true, true, false));
    // 「接續」：車子還不在起始框，不送
    assertFalse(StartPoseBroadcaster.allowed(true, false, true));
    assertFalse(StartPoseBroadcaster.allowed(true, true, true));
  }
}
