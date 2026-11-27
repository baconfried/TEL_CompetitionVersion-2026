package frc.robot.auto;

import edu.wpi.first.math.geometry.Pose2d;
import java.util.Optional;

/**
 * disable 時（開賽前）就把起點送給定位避障 Pi（{@code /rio/initial_pose}），讓 AMCL 開賽前就在對的起始框（2026/11/12）。
 *
 * <p>為什麼：AMCL 開機時在 {@code amcl.yaml} 的起點（右邊起始框），車子停著不動時不會更新。原本只在自動開始時送，約 40 ms 後就送
 * 第一個目標點，而 AMCL 的 TF（transform_tolerance 0.5 s）要 0.5 s 後 Nav2 才看得到新起點：車子擺在左邊起始框時，第一段 Nav2
 * 規劃失敗、改走直線（11/12 跟真的定位避障 Pi 模擬對接時發現，見 SIMULATION_REPORT.md 最後一節）。
 *
 * <p>RobotContainer 每個迴圈呼叫 {@link #update}：
 *
 * <ul>
 *   <li>可以送（{@link #allowed}）的第一圈（開機、從「接續」改回來）、起點改了（儀表板換左右側）：馬上送；
 *   <li>之後每 {@link #periodSec} 秒送一次：定位避障 Pi 的 nav_bridge 只用 1 s 內的 {@code /rio/initial_pose}（重連時 NT 會重送最後
 *       一筆），Pi 晚開機、nav_bridge 重開、斷線重連也會在 1 s 內收到新的；
 *   <li>不能送的時候不送。自動開始時 {@link MatchAuto} 照樣再送一次（「接續」也是：那時車子已經放回起始框）。
 * </ul>
 */
public class StartPoseBroadcaster {
  /** 每隔多久送一次（s）。 */
  public static final double periodSec = 1.0;

  /** 迴圈時間的浮點誤差（不然 50 圈加起來可能是 0.9999999 s，要多等一圈）。 */
  private static final double timeEpsSec = 1e-6;

  private Pose2d lastSent = null;
  private double lastSentSec = 0.0;

  /**
   * 現在可不可以送起點：disable、這次開機還沒 enable 過、自動選單不是「接續」。
   *
   * <ul>
   *   <li>enable 過之後不送（跟 RobotContainer 的「第一次 enable 之前，位姿跟著起始框」一樣）：比賽中被 disable（Driver Station
   *       斷線、自動和手動之間）時車子不在起始框，送了會把 AMCL 拉回起點；
   *   <li>「接續」不送：重開之後車子還在場上，還沒放回起始框。
   * </ul>
   */
  public static boolean allowed(boolean disabled, boolean hasBeenEnabled, boolean resumeSelected) {
    return disabled && !hasBeenEnabled && !resumeSelected;
  }

  /**
   * 每個迴圈呼叫一次。
   *
   * @param nowSec 現在（{@code Timer.getTimestamp()}）
   * @param allowed {@link #allowed} 的結果
   * @param startPose 儀表板選的起點（{@code MatchSettings.getStartPose()}）
   * @return 這一圈要送的起點；不用送時是 empty
   */
  public Optional<Pose2d> update(double nowSec, boolean allowed, Pose2d startPose) {
    if (!allowed) {
      lastSent = null; // 下次可以送時馬上送
      return Optional.empty();
    }
    if (lastSent == null
        || !lastSent.equals(startPose)
        || nowSec - lastSentSec >= periodSec - timeEpsSec) {
      lastSent = startPose;
      lastSentSec = nowSec;
      return Optional.of(startPose);
    }
    return Optional.empty();
  }
}
