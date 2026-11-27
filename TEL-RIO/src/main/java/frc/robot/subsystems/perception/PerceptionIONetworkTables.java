package frc.robot.subsystems.perception;

import static frc.robot.subsystems.perception.PerceptionConstants.*;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.IntegerPublisher;
import edu.wpi.first.networktables.IntegerSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringArrayPublisher;
import edu.wpi.first.networktables.TimestampedDoubleArray;
import java.util.Arrays;

/** 實車：透過 NetworkTables 和兩片 Orange Pi 的 bridge 交換資料（格式見 {@link PerceptionConstants}）。 */
public class PerceptionIONetworkTables implements PerceptionIO {
  private final DoubleArraySubscriber lidarSub;
  private final DoubleArraySubscriber aimSub;
  private final DoubleArraySubscriber opponentsSub;
  private final IntegerSubscriber designatedSub;
  private final IntegerSubscriber heartbeatSub;
  private final IntegerSubscriber visionHeartbeatSub;
  private final DoubleArraySubscriber navCmdSub;
  private final DoubleArraySubscriber navStatusSub;

  private final DoubleArrayPublisher odomPub;
  private final DoubleArrayPublisher imuPub;
  private final StringArrayPublisher phasePub;
  private final IntegerPublisher aimTargetPub;
  private final DoubleArrayPublisher navGoalPub;
  private final DoubleArrayPublisher initialPosePub;
  private final DoubleArrayPublisher fusedPosePub;

  private String[] lastPhase = new String[] {};
  private long lastAimTarget = Long.MIN_VALUE;

  public PerceptionIONetworkTables() {
    NetworkTableInstance nt = NetworkTableInstance.getDefault();
    // 每一筆量測都要收到：sendAll＋readQueue
    lidarSub =
        nt.getDoubleArrayTopic(lidarPoseTopic)
            .subscribe(new double[] {}, PubSubOption.sendAll(true), PubSubOption.pollStorage(50));
    aimSub =
        nt.getDoubleArrayTopic(aimTopic)
            .subscribe(new double[] {}, PubSubOption.sendAll(true), PubSubOption.pollStorage(50));
    // 只要最新值
    opponentsSub = nt.getDoubleArrayTopic(opponentsTopic).subscribe(new double[] {});
    designatedSub = nt.getIntegerTopic(designatedTopic).subscribe(-1);
    heartbeatSub = nt.getIntegerTopic(heartbeatTopic).subscribe(0);
    visionHeartbeatSub = nt.getIntegerTopic(visionHeartbeatTopic).subscribe(0);
    navCmdSub = nt.getDoubleArrayTopic(navCmdVelTopic).subscribe(new double[] {});
    navStatusSub = nt.getDoubleArrayTopic(navStatusTopic).subscribe(new double[] {});

    odomPub =
        nt.getDoubleArrayTopic(odomTopic)
            .publish(PubSubOption.sendAll(true), PubSubOption.periodic(0.01));
    imuPub = nt.getDoubleArrayTopic(imuTopic).publish(PubSubOption.periodic(0.02));
    phasePub = nt.getStringArrayTopic(phaseTopic).publish();
    aimTargetPub = nt.getIntegerTopic(aimTargetTopic).publish();
    navGoalPub = nt.getDoubleArrayTopic(navGoalTopic).publish(PubSubOption.sendAll(true));
    initialPosePub = nt.getDoubleArrayTopic(initialPoseTopic).publish(PubSubOption.sendAll(true));
    // 視覺 Pi 要每一筆來內插（投影 LED 的 ROI），跟 /rio/odom 一樣 sendAll
    fusedPosePub =
        nt.getDoubleArrayTopic(fusedPoseTopic)
            .publish(PubSubOption.sendAll(true), PubSubOption.periodic(0.02));

    publishPhase("FIRST", "DISABLED", "");
    publishAimTarget(-1);
  }

  @Override
  public void updateInputs(PerceptionIOInputs inputs) {
    inputs.heartbeat = heartbeatSub.get();
    inputs.visionHeartbeat = visionHeartbeatSub.get();

    // LiDAR 位姿：double[7]
    TimestampedDoubleArray[] lidar = lidarSub.readQueue();
    int n = 0;
    for (TimestampedDoubleArray v : lidar) {
      if (v.value.length >= 7) n++;
    }
    inputs.lidarTimestamps = new double[n];
    inputs.lidarX = new double[n];
    inputs.lidarY = new double[n];
    inputs.lidarTheta = new double[n];
    inputs.lidarSigmaX = new double[n];
    inputs.lidarSigmaY = new double[n];
    inputs.lidarSigmaTheta = new double[n];
    int i = 0;
    for (TimestampedDoubleArray v : lidar) {
      double[] a = v.value;
      if (a.length < 7) continue;
      inputs.lidarX[i] = a[0];
      inputs.lidarY[i] = a[1];
      inputs.lidarTheta[i] = a[2];
      inputs.lidarSigmaX[i] = a[3];
      inputs.lidarSigmaY[i] = a[4];
      inputs.lidarSigmaTheta[i] = a[5];
      inputs.lidarTimestamps[i] = a[6];
      i++;
    }

    // 相機瞄準：double[3]
    TimestampedDoubleArray[] aim = aimSub.readQueue();
    int m = 0;
    for (TimestampedDoubleArray v : aim) {
      if (v.value.length >= 3) m++;
    }
    inputs.aimTargets = new long[m];
    inputs.aimYawRad = new double[m];
    inputs.aimTimestamps = new double[m];
    int j = 0;
    for (TimestampedDoubleArray v : aim) {
      double[] a = v.value;
      if (a.length < 3) continue;
      inputs.aimTargets[j] = Math.round(a[0]);
      inputs.aimYawRad[j] = a[1];
      inputs.aimTimestamps[j] = a[2];
      j++;
    }

    inputs.opponents = opponentsSub.get();
    inputs.designatedCell = designatedSub.get();
    inputs.navCmdVel = navCmdSub.get();
    inputs.navStatus = navStatusSub.get();
  }

  @Override
  public void publishOdometry(double[] odom, double timestampSec) {
    odomPub.set(odom, (long) (timestampSec * 1e6));
  }

  @Override
  public void publishImu(double pitchRad, double rollRad, double timestampSec) {
    imuPub.set(new double[] {pitchRad, rollRad, timestampSec}, (long) (timestampSec * 1e6));
  }

  @Override
  public void publishPhase(String half, String phase, String target) {
    String[] value = new String[] {half, phase, target};
    if (!Arrays.equals(value, lastPhase)) {
      phasePub.set(value);
      lastPhase = value;
    }
  }

  @Override
  public void publishAimTarget(int targetIndex) {
    if (targetIndex != lastAimTarget) {
      aimTargetPub.set(targetIndex);
      lastAimTarget = targetIndex;
    }
  }

  @Override
  public void publishNavGoal(int goalId, Pose2d goal) {
    navGoalPub.set(
        new double[] {goalId, goal.getX(), goal.getY(), goal.getRotation().getRadians()});
  }

  @Override
  public void cancelNavGoal(int goalId) {
    navGoalPub.set(new double[] {goalId});
  }

  @Override
  public void publishInitialPose(Pose2d pose, double timestampSec) {
    initialPosePub.set(
        new double[] {pose.getX(), pose.getY(), pose.getRotation().getRadians(), timestampSec});
  }

  @Override
  public void publishFusedPose(Pose2d pose, double timestampSec) {
    fusedPosePub.set(
        new double[] {pose.getX(), pose.getY(), pose.getRotation().getRadians(), timestampSec});
  }
}
