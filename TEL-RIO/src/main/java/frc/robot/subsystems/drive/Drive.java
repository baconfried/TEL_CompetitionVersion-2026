// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.
//
// 改自 AdvantageKit Spark Swerve 範本（v26）：拿掉 PathPlanner（自動路徑改由 Orange Pi 的 Nav2 負責），
// 加上瞄準需要的查詢函式。

package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.*;
import static frc.robot.subsystems.drive.DriveConstants.*;

import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants;
import frc.robot.Constants.Mode;
import frc.robot.util.LidarPoseGate;
import frc.robot.util.LoggedTunableNumber;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/**
 * Swerve 底盤：100 Hz 里程計＋陀螺儀，SwerveDrivePoseEstimator 是整台車唯一融合位姿的地方（計畫書「定位」一節）。 之後
 * LidarPoseGate 通過的 LiDAR 位姿用 {@link #addVisionMeasurement} 加進來。
 */
public class Drive extends SubsystemBase {
  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR

  // 調參（Constants.tuningMode 時可在 /Tuning/ 底下即時改，四個模組一起；調好抄回 DriveConstants）
  private final LoggedTunableNumber driveKpTunable = new LoggedTunableNumber("Drive/kP", driveKp);
  private final LoggedTunableNumber driveKdTunable = new LoggedTunableNumber("Drive/kD", driveKd);
  private final LoggedTunableNumber driveKsTunable = new LoggedTunableNumber("Drive/kS", driveKs);
  private final LoggedTunableNumber driveKvTunable = new LoggedTunableNumber("Drive/kV", driveKv);
  private final LoggedTunableNumber turnKpTunable = new LoggedTunableNumber("Turn/kP", turnKp);
  private final LoggedTunableNumber turnKdTunable = new LoggedTunableNumber("Turn/kD", turnKd);
  private final SysIdRoutine sysId;
  private final Alert gyroDisconnectedAlert =
      new Alert("陀螺儀斷線：改用輪子運動學估車頭角，瞄準會變差。", AlertType.kError);

  private SwerveDriveKinematics kinematics = new SwerveDriveKinematics(moduleTranslations);
  private Rotation2d rawGyroRotation = Rotation2d.kZero;
  private SwerveModulePosition[] lastModulePositions = // 用來算位移量
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  // stateStdDevs 要跟 LidarPoseGate 用的一樣（靜止累積平均的增益才會剛好是 1/k）
  private SwerveDrivePoseEstimator poseEstimator =
      new SwerveDrivePoseEstimator(
          kinematics,
          rawGyroRotation,
          lastModulePositions,
          Pose2d.kZero,
          VecBuilder.fill(estimatorStateStdDev, estimatorStateStdDev, estimatorStateStdDev),
          VecBuilder.fill(0.9, 0.9, 0.9));

  /** 純里程計＋陀螺儀、開機後從不重設：送給 Orange Pi 的 /rio/odom（AMCL 要連續的里程計）。 */
  private final SwerveDriveOdometry rawOdometry =
      new SwerveDriveOdometry(kinematics, rawGyroRotation, lastModulePositions);

  /** 純里程計、跟著 setPose 重設：拿來跟融合後的位姿比較（模擬時就是真值）。 */
  private final SwerveDriveOdometry odometryOnly =
      new SwerveDriveOdometry(kinematics, rawGyroRotation, lastModulePositions);

  /** 這個迴圈的里程計樣本（時間、純里程計位姿），送給 Pi。 */
  public record OdometrySample(double timestampSec, Pose2d pose) {}

  private final List<OdometrySample> rawOdometrySamples = new ArrayList<>();

  // LiDAR 位姿檢查（計畫書：Drive 負責 LidarPoseGate）
  private final LidarPoseGate lidarGate = new LidarPoseGate(estimatorStateStdDev);

  // 車身傾斜：disable 時記下「水平」的讀數當基準
  private boolean tiltBaselineSet = false;
  private double pitchBaseline = 0.0;
  private double rollBaseline = 0.0;
  private double accelXBaseline = 0.0;
  private double accelYBaseline = 0.0;
  private double tiltRad = 0.0;
  private double lastCollisionSec = Double.NEGATIVE_INFINITY;
  private int collisionCount = 0;

  public Drive(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {
    this.gyroIO = gyroIO;
    modules[0] = new Module(flModuleIO, 0);
    modules[1] = new Module(frModuleIO, 1);
    modules[2] = new Module(blModuleIO, 2);
    modules[3] = new Module(brModuleIO, 3);

    // 範本的使用回報
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_AdvantageKit);

    // 啟動里程計執行緒
    SparkOdometryThread.getInstance().start();

    // SysId（底盤特性量測）
    sysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null, // 準靜態：預設每秒加 1 V
                Volts.of(4.0), // 動態：11/17 從預設 7 V 降到 4 V（7 V 起步時車子差點往後翻）
                null,
                (state) -> Logger.recordOutput("Drive/SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (voltage) -> runCharacterization(voltage.in(Volts)), null, this));
  }

  @Override
  public void periodic() {
    // 調參模式：/Tuning/Drive、/Tuning/Turn 改了就套用到四個模組
    LoggedTunableNumber.ifChanged(
        hashCode(),
        (values) -> {
          for (var module : modules) {
            module.setDriveGains(values[0], values[1], values[2], values[3]);
          }
        },
        driveKpTunable,
        driveKdTunable,
        driveKsTunable,
        driveKvTunable);
    LoggedTunableNumber.ifChanged(
        hashCode(),
        (values) -> {
          for (var module : modules) {
            module.setTurnGains(values[0], values[1]);
          }
        },
        turnKpTunable,
        turnKdTunable);

    odometryLock.lock(); // 讀資料時暫停里程計更新
    gyroIO.updateInputs(gyroInputs);
    Logger.processInputs("Drive/Gyro", gyroInputs);
    for (var module : modules) {
      module.periodic();
    }
    odometryLock.unlock();

    // disable 時停止
    if (DriverStation.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
    }

    // disable 時記錄空的設定值
    if (DriverStation.isDisabled()) {
      Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleState[] {});
      Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleState[] {});
    }

    // 更新里程計
    rawOdometrySamples.clear();
    double[] sampleTimestamps =
        modules[0].getOdometryTimestamps(); // 所有訊號同時取樣
    int sampleCount = sampleTimestamps.length;
    for (int i = 0; i < sampleCount; i++) {
      // 讀每個模組的位置與位移量
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
        moduleDeltas[moduleIndex] =
            new SwerveModulePosition(
                modulePositions[moduleIndex].distanceMeters
                    - lastModulePositions[moduleIndex].distanceMeters,
                modulePositions[moduleIndex].angle);
        lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
      }

      // 更新車頭角
      if (gyroInputs.connected) {
        rawGyroRotation = gyroInputs.odometryYawPositions[i];
      } else {
        // 陀螺儀斷線：用運動學算角度變化
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      }

      poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);
      odometryOnly.update(rawGyroRotation, modulePositions);
      rawOdometrySamples.add(
          new OdometrySample(
              sampleTimestamps[i], rawOdometry.update(rawGyroRotation, modulePositions)));
    }

    updateTiltAndCollision();

    gyroDisconnectedAlert.set(!gyroInputs.connected && Constants.currentMode != Mode.SIM);
    Logger.recordOutput("Odometry/OdometryOnly", odometryOnly.getPoseMeters());
    Logger.recordOutput("LidarGate/AveragingCount", lidarGate.getAveragingCount());
  }

  /** 傾斜：跟 disable 時的「水平」讀數比；碰撞：水平加速度突波。 */
  private void updateTiltAndCollision() {
    if (!gyroInputs.connected) {
      tiltRad = 0.0;
      return;
    }
    if (DriverStation.isDisabled() || !tiltBaselineSet) {
      double a = tiltBaselineSet ? 0.05 : 1.0;
      pitchBaseline += a * (gyroInputs.pitchRad - pitchBaseline);
      rollBaseline += a * (gyroInputs.rollRad - rollBaseline);
      accelXBaseline += a * (gyroInputs.accelXGs - accelXBaseline);
      accelYBaseline += a * (gyroInputs.accelYGs - accelYBaseline);
      tiltBaselineSet = true;
    }
    tiltRad = Math.hypot(gyroInputs.pitchRad - pitchBaseline, gyroInputs.rollRad - rollBaseline);
    double accel =
        Math.hypot(gyroInputs.accelXGs - accelXBaseline, gyroInputs.accelYGs - accelYBaseline);
    if (DriverStation.isEnabled() && accel > collisionAccelThresholdGs) {
      double now = Timer.getTimestamp();
      if (now - lastCollisionSec > 0.3) {
        collisionCount++;
      }
      lastCollisionSec = now;
      lidarGate.reportCollision(now);
    }
    Logger.recordOutput("Drive/TiltDeg", Math.toDegrees(tiltRad));
    Logger.recordOutput("Drive/HorizontalAccelGs", accel);
    Logger.recordOutput("Drive/CollisionCount", collisionCount);
  }

  /**
   * 以指定速度行駛。
   *
   * @param speeds 車身座標的速度（m/s、rad/s）
   */
  public void runVelocity(ChassisSpeeds speeds) {
    ChassisSpeeds discreteSpeeds = ChassisSpeeds.discretize(speeds, 0.02);
    SwerveModuleState[] setpointStates = kinematics.toSwerveModuleStates(discreteSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(setpointStates, maxSpeedMetersPerSec);

    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisSpeeds/Setpoints", discreteSpeeds);

    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    // runSetpoint 會改寫 state，這裡記錄的是最佳化後的設定值
    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
  }

  /** 以固定輸出直線行駛（特性量測用）。 */
  public void runCharacterization(double output) {
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  /** 停車。 */
  public void stop() {
    runVelocity(new ChassisSpeeds());
  }

  /**
   * 停車並把四個模組轉成 X 字（X 鎖死），被推也不容易動。下一次給非零速度時模組會自動轉回來。射擊時一定要先鎖死（計畫書「轉車瞄準流程」第 4 步）。
   */
  public void stopWithX() {
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = moduleTranslations[i].getAngle();
    }
    kinematics.resetHeadings(headings);
    stop();
  }

  /** SysId 準靜態測試。 */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0))
        .withTimeout(1.0)
        .andThen(sysId.quasistatic(direction));
  }

  /** SysId 動態測試。 */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    return run(() -> runCharacterization(0.0)).withTimeout(1.0).andThen(sysId.dynamic(direction));
  }

  /** 四個模組的實際狀態（轉向角、輪速）。 */
  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleState[] getModuleStates() {
    SwerveModuleState[] states = new SwerveModuleState[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  /** 四個模組的位置（轉向角、累積距離）。 */
  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] states = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getPosition();
    }
    return states;
  }

  /** 量測到的車身座標速度。 */
  @AutoLogOutput(key = "SwerveChassisSpeeds/Measured")
  public ChassisSpeeds getChassisSpeeds() {
    return kinematics.toChassisSpeeds(getModuleStates());
  }

  /** 平移速度大小 (m/s)，用來判斷車子停穩了沒。 */
  public double getLinearSpeedMetersPerSec() {
    ChassisSpeeds speeds = getChassisSpeeds();
    return Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
  }

  /** 陀螺儀量到的轉速 (rad/s)；陀螺儀斷線時改用運動學。 */
  public double getYawRateRadPerSec() {
    return gyroInputs.connected
        ? gyroInputs.yawVelocityRadPerSec
        : getChassisSpeeds().omegaRadiansPerSecond;
  }

  public boolean isGyroConnected() {
    return gyroInputs.connected;
  }

  /** 每個模組的輪子角度 (rad)，輪徑校正用。 */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /** 四個模組平均輪速 (rad/s)，前饋量測用。 */
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  /** 目前融合後的位姿。 */
  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /** 目前車頭角（陀螺儀為主）。 */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /** 重設位姿（開賽時設成起點，或手動對位）。送給 Pi 的純里程計不會跟著重設。 */
  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), pose);
    odometryOnly.resetPosition(rawGyroRotation, getModulePositions(), pose);
    lidarGate.reset();
  }

  /** 加入帶時間戳的外部位姿量測。 */
  public void addVisionMeasurement(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    poseEstimator.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  /**
   * 一筆 LiDAR（AMCL）位姿：先過 LidarPoseGate，通過的才用它給的信任度加進估測器。
   *
   * @return 判斷結果（記錄用）
   */
  public LidarPoseGate.Decision addLidarMeasurement(LidarPoseGate.Measurement measurement) {
    double now = Timer.getTimestamp();
    LidarPoseGate.Decision decision =
        lidarGate.process(
            measurement,
            new LidarPoseGate.RobotState(
                now,
                samplePoseAt(measurement.timestampSec()),
                getLinearSpeedMetersPerSec(),
                getYawRateRadPerSec(),
                tiltRad));
    if (decision.accepted()) {
      addVisionMeasurement(
          measurement.pose(),
          measurement.timestampSec(),
          VecBuilder.fill(decision.stdDevX(), decision.stdDevY(), decision.stdDevTheta()));
    }
    Logger.recordOutput("LidarGate/LastResult", decision.result());
    Logger.recordOutput("LidarGate/LastMeasurement", measurement.pose());
    Logger.recordOutput(
        "LidarGate/" + decision.result().name(), lidarGate.getCount(decision.result()));
    Logger.recordOutput("LidarGate/MovedResets", lidarGate.getMovedResets());
    return decision;
  }

  /** 某個時間點的估測位姿（估測器保留最近 1.5 s）。 */
  public Optional<Pose2d> samplePoseAt(double timestampSec) {
    return poseEstimator.sampleAt(timestampSec);
  }

  /**
   * 位姿可不可以拿來射擊：LidarPoseGate 正在觀察一個還沒確認的大跳動時先不要射；但最多等 {@link
   * DriveConstants#maxPoseInvalidSec}，LiDAR 一直亂跳就當它不可信，只用里程計照樣射（計畫書的備援）。
   */
  public boolean isPoseValid() {
    double now = Timer.getTimestamp();
    return !lidarGate.isObservingJump(now) || lidarGate.getObservingJumpSec(now) > maxPoseInvalidSec;
  }

  /** 靜止累積平均已經累積幾筆 LiDAR 位姿（開賽到點後等它收斂）。 */
  public int getLidarAveragingCount() {
    return lidarGate.getAveragingCount();
  }

  /** 最近一次接受 LiDAR 位姿的時間。 */
  public double getLastLidarAcceptedSec() {
    return lidarGate.getLastAcceptedSec();
  }

  /** 這個迴圈的純里程計樣本（送給 Pi 的 /rio/odom）。 */
  public List<OdometrySample> getRawOdometrySamples() {
    return rawOdometrySamples;
  }

  /** 純里程計（跟著 setPose 重設、不含 LiDAR）的位姿。 */
  public Pose2d getOdometryOnlyPose() {
    return odometryOnly.getPoseMeters();
  }

  public double getPitchRad() {
    return gyroInputs.pitchRad - pitchBaseline;
  }

  public double getRollRad() {
    return gyroInputs.rollRad - rollBaseline;
  }

  /** 車身傾斜角（相對 disable 時的水平讀數）。 */
  public double getTiltRad() {
    return tiltRad;
  }

  /** 場地座標的速度（量測值）。 */
  public ChassisSpeeds getFieldVelocity() {
    return ChassisSpeeds.fromRobotRelativeSpeeds(getChassisSpeeds(), getRotation());
  }

  /** 物理最高平移速度 (m/s)。 */
  public double getMaxLinearSpeedMetersPerSec() {
    return maxSpeedMetersPerSec;
  }

  /** 物理最高旋轉速度 (rad/s)。 */
  public double getMaxAngularSpeedRadPerSec() {
    return maxSpeedMetersPerSec / driveBaseRadius;
  }
}
