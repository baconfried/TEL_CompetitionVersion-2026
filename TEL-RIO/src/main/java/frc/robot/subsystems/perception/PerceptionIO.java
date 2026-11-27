package frc.robot.subsystems.perception;

import edu.wpi.first.math.geometry.Pose2d;
import org.littletonrobotics.junction.AutoLog;

/**
 * 兩片 Orange Pi（定位避障 Pi、視覺 Pi）傳來的所有資料（計畫書的 LidarIO、OpponentIO、VisionIO、PiStatusIO、NavIO 都走 NT，合成一個
 * IO）。包成 IO，AdvantageKit 才會記錄下來，賽後可以在電腦上重播整場自動。
 *
 * <p>送給 Pi 的資料（/rio/...）也走這個 IO；重播時 IO 是空的，不會真的送出去。
 */
public interface PerceptionIO {
  @AutoLog
  public static class PerceptionIOInputs {
    /** /pi/heartbeat（定位避障 Pi）最新值。 */
    public long heartbeat = 0;

    /** /pi/vision/heartbeat（視覺 Pi）最新值。 */
    public long visionHeartbeat = 0;

    // /pi/lidar/pose：這個迴圈收到的每一筆
    public double[] lidarTimestamps = new double[] {};
    public double[] lidarX = new double[] {};
    public double[] lidarY = new double[] {};
    public double[] lidarTheta = new double[] {};
    public double[] lidarSigmaX = new double[] {};
    public double[] lidarSigmaY = new double[] {};
    public double[] lidarSigmaTheta = new double[] {};

    /** /pi/opponents 最新值（原始陣列）。 */
    public double[] opponents = new double[] {};

    /** /pi/vision/designated 最新值。 */
    public long designatedCell = -1;

    // /pi/vision/aim：這個迴圈收到的每一筆
    public long[] aimTargets = new long[] {};
    public double[] aimYawRad = new double[] {};
    public double[] aimTimestamps = new double[] {};

    /** /pi/nav/cmd_vel 最新值（原始陣列）。 */
    public double[] navCmdVel = new double[] {};

    /** /pi/nav/status 最新值（原始陣列）。 */
    public double[] navStatus = new double[] {};
  }

  public default void updateInputs(PerceptionIOInputs inputs) {}

  /** /rio/odom：x, y, θ, vx, vy, ω, 時間。 */
  public default void publishOdometry(double[] odom, double timestampSec) {}

  /** /rio/imu：pitch, roll, 時間。 */
  public default void publishImu(double pitchRad, double rollRad, double timestampSec) {}

  /** /rio/phase：半場、階段、目標名稱。 */
  public default void publishPhase(String half, String phase, String target) {}

  /** /rio/aim/target：目標編號（−1 = 沒有）。 */
  public default void publishAimTarget(int targetIndex) {}

  /** /rio/nav/goal：新的目標點。 */
  public default void publishNavGoal(int goalId, Pose2d goal) {}

  /** /rio/nav/goal：取消。 */
  public default void cancelNavGoal(int goalId) {}

  /** /rio/initial_pose：位姿重設了。 */
  public default void publishInitialPose(Pose2d pose, double timestampSec) {}

  /** /rio/pose：融合後的位姿。 */
  public default void publishFusedPose(Pose2d pose, double timestampSec) {}
}
