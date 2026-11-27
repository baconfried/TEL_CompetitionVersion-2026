package frc.robot.subsystems.perception;

import static frc.robot.subsystems.perception.PerceptionConstants.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.shooting.GridColumn;
import frc.robot.shooting.ShotTarget;
import frc.robot.util.LidarPoseGate;
import frc.robot.util.OpponentGuard.Opponent;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

/**
 * 兩片 Orange Pi 傳來的所有資料（計畫書的 Perception 子系統）。只負責收資料、判斷兩片 Pi 各自在不在線、整理成好用的格式；要不要用由各指令決定。
 *
 * <ul>
 *   <li>定位避障 Pi（/pi/heartbeat）：LiDAR 位姿、Nav2 指令與狀態、對手。離線時自動流程改走直線路徑、只用里程計。
 *   <li>視覺 Pi（/pi/vision/heartbeat）：指定格、相機偏角。離線時還沒鎖定指定格就不射 TEL，瞄準只用幾何目標角。
 *   <li>在線 = heartbeat 0.5 s 內有變。一片離線只退回那一片負責的功能，兩片都離線就是保底自動。
 *   <li>Nav2 速度指令「新不新」用 roboRIO 自己看到值改變的時間判斷，不靠 Pi 的時鐘。
 *   <li>對手：「新不新」一樣看值改變的時間（0.5 s）；位置用 /pi/opponents 的擷取時間補到現在（OpponentGuard.Opponent）。
 *       定位避障 Pi 在線、但對手資料停了（opponent_tracker 當掉）時 {@link #isOpponentDataFresh()} 是 false，下半場當成看不到對手。
 * </ul>
 */
public class Perception extends SubsystemBase {
  /** Nav2 回報的狀態。 */
  public enum NavStatus {
    NONE,
    IDLE,
    NAVIGATING,
    ARRIVED,
    FAILED
  }

  /** 一筆相機瞄準量測。 */
  public record AimSample(ShotTarget target, double yawRad, double timestampSec) {}

  /** 最新的 Nav2 速度指令（車身座標）。 */
  public record NavCommand(double vx, double vy, double omega, int goalId, double receivedSec) {}

  /** 一片 Pi 的 heartbeat 有沒有在跳。 */
  private static final class HeartbeatMonitor {
    private long last = 0;
    private double lastChangeSec = Double.NEGATIVE_INFINITY;
    private boolean online = false;

    void update(long value, double now) {
      if (value != last) {
        last = value;
        lastChangeSec = now;
      }
      online = now - lastChangeSec <= heartbeatTimeoutSec;
    }

    boolean isOnline() {
      return online;
    }

    double ageSec(double now) {
      return now - lastChangeSec;
    }
  }

  private final PerceptionIO io;
  private final PerceptionIOInputsAutoLogged inputs = new PerceptionIOInputsAutoLogged();

  private final HeartbeatMonitor navHeartbeat = new HeartbeatMonitor();
  private final HeartbeatMonitor visionHeartbeat = new HeartbeatMonitor();

  private double[] lastNavCmdRaw = new double[] {};
  private NavCommand navCommand = null;

  private double[] lastOpponentsRaw = new double[] {};
  private double lastOpponentsChangeSec = Double.NEGATIVE_INFINITY;
  private double opponentsCaptureSec = Double.NaN; // 最新一筆 /pi/opponents 的擷取時間（NT server 時間）
  private List<Opponent> opponents = List.of();

  private final List<LidarPoseGate.Measurement> newLidar = new ArrayList<>();
  private final List<AimSample> newAim = new ArrayList<>();

  private final Alert navPiOfflineAlert =
      new Alert(
          "定位避障 Pi 離線（/pi/heartbeat 沒在跳）：自動改走 roboRIO 直線路徑、只用里程計；下半場直線路徑降速。",
          AlertType.kWarning);
  private final Alert visionPiOfflineAlert =
      new Alert(
          "視覺 Pi 離線（/pi/vision/heartbeat 沒在跳）：還沒鎖定指定格就不射 TEL，瞄準只用幾何目標角。",
          AlertType.kWarning);

  public Perception(PerceptionIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Perception", inputs);
    double now = Timer.getTimestamp();

    // ---------- 兩片 Pi 各自在不在線 ----------
    navHeartbeat.update(inputs.heartbeat, now);
    visionHeartbeat.update(inputs.visionHeartbeat, now);

    // ---------- LiDAR 位姿（這個迴圈收到的每一筆） ----------
    newLidar.clear();
    int n =
        min(
            inputs.lidarTimestamps.length,
            inputs.lidarX.length,
            inputs.lidarY.length,
            inputs.lidarTheta.length,
            inputs.lidarSigmaX.length,
            inputs.lidarSigmaY.length,
            inputs.lidarSigmaTheta.length);
    for (int i = 0; i < n; i++) {
      newLidar.add(
          new LidarPoseGate.Measurement(
              inputs.lidarTimestamps[i],
              new Pose2d(inputs.lidarX[i], inputs.lidarY[i], new Rotation2d(inputs.lidarTheta[i])),
              inputs.lidarSigmaX[i],
              inputs.lidarSigmaY[i],
              inputs.lidarSigmaTheta[i]));
    }

    // ---------- 相機瞄準 ----------
    newAim.clear();
    int m = min(inputs.aimTargets.length, inputs.aimYawRad.length, inputs.aimTimestamps.length);
    ShotTarget[] targets = ShotTarget.values();
    for (int i = 0; i < m; i++) {
      long idx = inputs.aimTargets[i];
      if (idx >= 0 && idx < targets.length) {
        newAim.add(new AimSample(targets[(int) idx], inputs.aimYawRad[i], inputs.aimTimestamps[i]));
      }
    }

    // ---------- Nav2 速度指令：值有變才算新指令 ----------
    double[] cmd = inputs.navCmdVel;
    if (cmd.length >= 5 && !Arrays.equals(cmd, lastNavCmdRaw)) {
      navCommand = new NavCommand(cmd[0], cmd[1], cmd[2], (int) Math.round(cmd[4]), now);
    }
    lastNavCmdRaw = cmd;

    // ---------- 對手 ----------
    // 下半場 Pi 每一圈掃描都送（沒有對手時只有擷取時間），陣列有變＝新資料。第一個數是擷取時間，位置是那一刻的，
    // 用的時候由 Opponent.position(now)／predicted(now, dt) 補到現在。
    double[] opp = inputs.opponents;
    if (!Arrays.equals(opp, lastOpponentsRaw)) {
      lastOpponentsRaw = opp;
      lastOpponentsChangeSec = now;
      double capture = opp.length >= 1 ? opp[0] : Double.NaN;
      opponentsCaptureSec = capture;
      List<Opponent> list = new ArrayList<>();
      for (int i = 1; i + 5 < opp.length; i += 6) {
        list.add(
            new Opponent(
                (int) Math.round(opp[i]),
                opp[i + 1],
                opp[i + 2],
                opp[i + 3],
                opp[i + 4],
                opp[i + 5] > 0.5,
                capture));
      }
      opponents = List.copyOf(list);
    }

    boolean enabled = DriverStation.isEnabled();
    navPiOfflineAlert.set(!navHeartbeat.isOnline() && enabled);
    visionPiOfflineAlert.set(!visionHeartbeat.isOnline() && enabled);
    Logger.recordOutput("Perception/NavPiOnline", navHeartbeat.isOnline());
    Logger.recordOutput("Perception/VisionPiOnline", visionHeartbeat.isOnline());
    Logger.recordOutput("Perception/NavHeartbeatAgeSec", navHeartbeat.ageSec(now));
    Logger.recordOutput("Perception/VisionHeartbeatAgeSec", visionHeartbeat.ageSec(now));
    Logger.recordOutput("Perception/DesignatedCell", inputs.designatedCell);
    Logger.recordOutput("Perception/NavStatus", getNavStatus());
    Logger.recordOutput("Perception/NavCmdAgeSec", navCommand == null ? -1.0 : now - navCommand.receivedSec());
    Logger.recordOutput("Perception/OpponentCount", getOpponents().size());
    Logger.recordOutput("Perception/OpponentDataFresh", isOpponentDataFresh());
    Logger.recordOutput("Perception/OpponentsAgeSec", now - lastOpponentsChangeSec);
    // 擷取到現在多久（延遲補償補的就是這段；Pi 實測 roboRIO 收到時約 0.1 s）
    Logger.recordOutput(
        "Perception/OpponentsLatencySec",
        Double.isNaN(opponentsCaptureSec) ? -1.0 : now - opponentsCaptureSec);
  }

  private static int min(int... values) {
    int m = Integer.MAX_VALUE;
    for (int v : values) m = Math.min(m, v);
    return m;
  }

  // ======================= 給指令用的介面 =======================

  /** 定位避障 Pi 在線（/pi/heartbeat 0.5 s 內有變）：LiDAR 位姿、Nav2、對手資料才可信。 */
  public boolean isNavPiOnline() {
    return navHeartbeat.isOnline();
  }

  /** 視覺 Pi 在線（/pi/vision/heartbeat 0.5 s 內有變）：指定格、相機偏角才可信。 */
  public boolean isVisionPiOnline() {
    return visionHeartbeat.isOnline();
  }

  /** 這個迴圈新收到的 LiDAR 位姿。 */
  public List<LidarPoseGate.Measurement> getNewLidarMeasurements() {
    return newLidar;
  }

  /** 這個迴圈新收到的相機瞄準量測。 */
  public List<AimSample> getNewAimSamples() {
    return newAim;
  }

  /** 亮燈的 TEL 洞是哪一欄；視覺 Pi 離線或判斷不出來時是 empty（NT 上留著的舊值不採用）。 */
  public Optional<GridColumn> getDesignatedColumn() {
    if (!visionHeartbeat.isOnline()) {
      return Optional.empty();
    }
    return switch ((int) inputs.designatedCell) {
      case 0 -> Optional.of(GridColumn.LEFT);
      case 1 -> Optional.of(GridColumn.CENTER);
      case 2 -> Optional.of(GridColumn.RIGHT);
      default -> Optional.empty();
    };
  }

  /** 給某個目標點編號的 Nav2 指令，而且在 maxAgeSec 內收到的。 */
  public Optional<NavCommand> getFreshNavCommand(int goalId, double maxAgeSec) {
    if (!navHeartbeat.isOnline() || navCommand == null || navCommand.goalId() != goalId) {
      return Optional.empty();
    }
    if (Timer.getTimestamp() - navCommand.receivedSec() > maxAgeSec) {
      return Optional.empty();
    }
    return Optional.of(navCommand);
  }

  /** Nav2 目前回報的狀態（只看最新一筆）。 */
  public NavStatus getNavStatus() {
    double[] s = inputs.navStatus;
    if (s.length < 2) {
      return NavStatus.NONE;
    }
    return switch ((int) Math.round(s[1])) {
      case navStatusIdle -> NavStatus.IDLE;
      case navStatusNavigating -> NavStatus.NAVIGATING;
      case navStatusArrived -> NavStatus.ARRIVED;
      case navStatusFailed -> NavStatus.FAILED;
      default -> NavStatus.NONE;
    };
  }

  /** Nav2 對某個目標點編號回報的狀態（編號不同就是 NONE）。 */
  public NavStatus getNavStatus(int goalId) {
    double[] s = inputs.navStatus;
    if (s.length < 2 || (int) Math.round(s[0]) != goalId) {
      return NavStatus.NONE;
    }
    return getNavStatus();
  }

  /**
   * 對手資料是新的：定位避障 Pi 在線，而且 /pi/opponents 0.5 s 內有變（下半場 Pi 每一圈都送，沒有對手時只有擷取時間）。
   * false 時不知道對手在哪：Pi 離線、opponent_tracker 當掉或重開、上半場（Pi 不追蹤）。
   */
  public boolean isOpponentDataFresh() {
    return navHeartbeat.isOnline()
        && !Double.isNaN(opponentsCaptureSec)
        && Timer.getTimestamp() - lastOpponentsChangeSec <= opponentsMaxAgeSec;
  }

  /**
   * 最新的對手資料（擷取那一刻的位置，用 {@link Opponent#position(double)}、{@link Opponent#predicted(double, double)} 補到現在）。
   * 資料不新（{@link #isOpponentDataFresh()} 是 false）時是空的：空的不一定是沒有對手。
   */
  public List<Opponent> getOpponents() {
    if (!isOpponentDataFresh()) {
      return List.of();
    }
    return opponents;
  }

  // ---------------- 送給 Pi ----------------

  public void publishOdometry(double[] odom, double timestampSec) {
    io.publishOdometry(odom, timestampSec);
  }

  public void publishImu(double pitchRad, double rollRad, double timestampSec) {
    io.publishImu(pitchRad, rollRad, timestampSec);
  }

  public void publishPhase(String half, String phase, ShotTarget target) {
    io.publishPhase(half, phase, target == null ? "" : target.name());
    io.publishAimTarget(target == null ? -1 : target.ordinal());
    Logger.recordOutput("Perception/PublishedPhase", phase);
  }

  public void publishNavGoal(int goalId, Pose2d goal) {
    io.publishNavGoal(goalId, goal);
    Logger.recordOutput("Perception/NavGoal", goal);
    Logger.recordOutput("Perception/NavGoalId", goalId);
  }

  public void cancelNavGoal(int goalId) {
    io.cancelNavGoal(goalId);
    Logger.recordOutput("Perception/NavGoalId", -goalId);
  }

  public void publishInitialPose(Pose2d pose, double timestampSec) {
    io.publishInitialPose(pose, timestampSec);
    // 時間另外記：起點一樣時 AdvantageKit 不會再記一筆，看不出送了幾次（disable 時每 1 s、開賽時各一次）
    Logger.recordOutput("Perception/InitialPose", pose);
    Logger.recordOutput("Perception/InitialPoseTime", timestampSec);
  }

  public void publishFusedPose(Pose2d pose, double timestampSec) {
    io.publishFusedPose(pose, timestampSec);
  }
}
