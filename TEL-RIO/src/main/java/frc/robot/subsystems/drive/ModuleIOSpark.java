// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.
//
// 改自 AdvantageKit Spark Swerve 範本（v26），配合 TEL 2026 自製 swerve：
// 驅動、轉向都是 NEO Vortex＋SPARK Flex（轉向也可切回 NEO 550＋SPARK MAX），轉向絕對角度用 CTRE CANcoder。
// 做法依 AdvantageKit 文件建議：用 CANcoder 校正轉向馬達的內建編碼器，PID 用內建編碼器在 SPARK 上跑。

package frc.robot.subsystems.drive;

import static frc.robot.subsystems.drive.DriveConstants.*;
import static frc.robot.util.SparkUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import frc.robot.util.PhoenixUtil;
import java.util.Queue;
import java.util.function.DoubleSupplier;

/**
 * 單一 swerve 模組的硬體 IO。
 *
 * <ul>
 *   <li>驅動：SPARK Flex（NEO Vortex），速度閉迴路在 SPARK 上跑。
 *   <li>轉向：SPARK Flex（NEO Vortex），位置閉迴路在 SPARK 上跑，回授用馬達內建編碼器（單位換算成模組弧度）。
 *   <li>CTRE CANcoder：模組的絕對角度。開機時把馬達編碼器設成 CANcoder 的角度；之後只要模組沒在轉、兩者差超過 2°， 或轉向 SPARK
 *       中途重開（位置會從 0 重算），就自動重新對齊。
 * </ul>
 */
public class ModuleIOSpark implements ModuleIO {
  private final Rotation2d zeroRotation;

  // 硬體
  private final SparkBase driveSpark;
  private final SparkBase turnSpark;
  private final RelativeEncoder driveEncoder;
  private final RelativeEncoder turnEncoder;
  private final CANcoder cancoder;
  private final StatusSignal<Angle> cancoderPosition;
  private final StatusSignal<Angle> cancoderContinuousPosition; // 不會繞回的累計角度，拿來和馬達編碼器比轉的量

  // 閉迴路控制器
  private final SparkClosedLoopController driveController;
  private final SparkClosedLoopController turnController;

  // 里程計執行緒的佇列
  private final Queue<Double> timestampQueue;
  private final Queue<Double> drivePositionQueue;
  private final Queue<Double> turnPositionQueue;

  // 連線狀態去抖動
  private final Debouncer driveConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer turnConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer turnEncoderConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  // 驅動前饋（調參模式可即時改）
  private double driveKsNow = driveKs;
  private double driveKvNow = driveKv;

  // 馬達編碼器 ↔ CANcoder 對齊狀態
  private boolean turnEncoderSeeded = false;
  private boolean lastTurnHasReset = false;
  private int turnStationaryCycles = 0;
  private int turnResyncCount = 0;

  // 方向／減速比自我檢查：上次對齊時兩個編碼器的位置（弧度，不繞回）
  private double turnEncoderRawRad = 0.0;
  private double turnEncoderRefRad = 0.0;
  private double cancoderRefRad = 0.0;
  private double turnEncoderRatio = 0.0;
  private boolean turnResyncDisabled = false;

  public ModuleIOSpark(int module) {
    zeroRotation =
        switch (module) {
          case 0 -> frontLeftZeroRotation;
          case 1 -> frontRightZeroRotation;
          case 2 -> backLeftZeroRotation;
          case 3 -> backRightZeroRotation;
          default -> Rotation2d.kZero;
        };
    driveSpark =
        new SparkFlex(
            switch (module) {
              case 0 -> frontLeftDriveCanId;
              case 1 -> frontRightDriveCanId;
              case 2 -> backLeftDriveCanId;
              case 3 -> backRightDriveCanId;
              default -> 0;
            },
            MotorType.kBrushless);
    int turnCanId =
        switch (module) {
          case 0 -> frontLeftTurnCanId;
          case 1 -> frontRightTurnCanId;
          case 2 -> backLeftTurnCanId;
          case 3 -> backRightTurnCanId;
          default -> 0;
        };
    // 用 if 而不是 ? : —— VS Code 對 ? : 裡 new 出來的馬達控制器會誤報「Resource leak」警告
    if (turnMotorIsVortex) {
      turnSpark = new SparkFlex(turnCanId, MotorType.kBrushless);
    } else {
      turnSpark = new SparkMax(turnCanId, MotorType.kBrushless);
    }
    cancoder =
        new CANcoder(
            switch (module) {
              case 0 -> frontLeftTurnEncoderCanId;
              case 1 -> frontRightTurnEncoderCanId;
              case 2 -> backLeftTurnEncoderCanId;
              case 3 -> backRightTurnEncoderCanId;
              default -> 0;
            });
    driveEncoder = driveSpark.getEncoder();
    turnEncoder = turnSpark.getEncoder();
    driveController = driveSpark.getClosedLoopController();
    turnController = turnSpark.getClosedLoopController();

    // ---- 驅動馬達 ----
    var driveConfig = new SparkFlexConfig();
    driveConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(driveMotorCurrentLimit)
        .voltageCompensation(12.0);
    driveConfig
        .encoder
        .positionConversionFactor(driveEncoderPositionFactor)
        .velocityConversionFactor(driveEncoderVelocityFactor)
        .uvwMeasurementPeriod(10)
        .uvwAverageDepth(2);
    driveConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(driveKp, 0.0, driveKd);
    driveConfig
        .signals
        .primaryEncoderPositionAlwaysOn(true)
        .primaryEncoderPositionPeriodMs((int) (1000.0 / odometryFrequency))
        .primaryEncoderVelocityAlwaysOn(true)
        .primaryEncoderVelocityPeriodMs(20)
        .appliedOutputPeriodMs(20)
        .busVoltagePeriodMs(20)
        .outputCurrentPeriodMs(20);
    tryUntilOk(
        driveSpark,
        5,
        () ->
            driveSpark.configure(
                driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
    tryUntilOk(driveSpark, 5, () -> driveEncoder.setPosition(0.0));

    // ---- 轉向馬達：回授改用馬達內建編碼器（換算成模組弧度） ----
    SparkBaseConfig turnConfig = turnMotorIsVortex ? new SparkFlexConfig() : new SparkMaxConfig();
    turnConfig
        .inverted(turnInverted[module])
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(turnMotorCurrentLimit)
        .voltageCompensation(12.0);
    turnConfig
        .encoder
        .positionConversionFactor(turnEncoderPositionFactor)
        .velocityConversionFactor(turnEncoderVelocityFactor)
        .uvwMeasurementPeriod(10)
        .uvwAverageDepth(2);
    turnConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .positionWrappingEnabled(true)
        .positionWrappingInputRange(turnPIDMinInput, turnPIDMaxInput)
        .pid(turnKp, 0.0, turnKd);
    turnConfig
        .signals
        .primaryEncoderPositionAlwaysOn(true)
        .primaryEncoderPositionPeriodMs((int) (1000.0 / odometryFrequency))
        .primaryEncoderVelocityAlwaysOn(true)
        .primaryEncoderVelocityPeriodMs(20)
        .appliedOutputPeriodMs(20)
        .busVoltagePeriodMs(20)
        .outputCurrentPeriodMs(20);
    tryUntilOk(
        turnSpark,
        5,
        () ->
            turnSpark.configure(
                turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

    // ---- CANcoder：零點放在程式裡（xxxZeroRotation），所以 Magnet Offset 設成 0 ----
    var cancoderConfig = new CANcoderConfiguration();
    cancoderConfig.MagnetSensor.MagnetOffset = 0.0;
    cancoderConfig.MagnetSensor.SensorDirection =
        turnCancoderClockwisePositive[module]
            ? SensorDirectionValue.Clockwise_Positive
            : SensorDirectionValue.CounterClockwise_Positive;
    PhoenixUtil.tryUntilOk(5, () -> cancoder.getConfigurator().apply(cancoderConfig, 0.25));
    cancoderPosition = cancoder.getAbsolutePosition();
    cancoderContinuousPosition = cancoder.getPosition();
    BaseStatusSignal.setUpdateFrequencyForAll(50.0, cancoderPosition, cancoderContinuousPosition);
    cancoder.optimizeBusUtilization();

    // ---- 里程計佇列（轉向用馬達編碼器，和驅動編碼器同時取樣） ----
    timestampQueue = SparkOdometryThread.getInstance().makeTimestampQueue();
    drivePositionQueue =
        SparkOdometryThread.getInstance().registerSignal(driveSpark, driveEncoder::getPosition);
    turnPositionQueue =
        SparkOdometryThread.getInstance().registerSignal(turnSpark, turnEncoder::getPosition);
  }

  @Override
  public void updateInputs(ModuleIOInputs inputs) {
    // ---- 驅動 ----
    sparkStickyFault = false;
    ifOk(driveSpark, driveEncoder::getPosition, (value) -> inputs.drivePositionRad = value);
    ifOk(driveSpark, driveEncoder::getVelocity, (value) -> inputs.driveVelocityRadPerSec = value);
    ifOk(
        driveSpark,
        new DoubleSupplier[] {driveSpark::getAppliedOutput, driveSpark::getBusVoltage},
        (values) -> inputs.driveAppliedVolts = values[0] * values[1]);
    ifOk(driveSpark, driveSpark::getOutputCurrent, (value) -> inputs.driveCurrentAmps = value);
    inputs.driveConnected = driveConnectedDebounce.calculate(!sparkStickyFault);

    // ---- 轉向（馬達編碼器，已經是模組角度） ----
    sparkStickyFault = false;
    ifOk(
        turnSpark,
        turnEncoder::getPosition,
        (value) -> {
          turnEncoderRawRad = value;
          inputs.turnPosition = new Rotation2d(value);
        });
    ifOk(turnSpark, turnEncoder::getVelocity, (value) -> inputs.turnVelocityRadPerSec = value);
    ifOk(
        turnSpark,
        new DoubleSupplier[] {turnSpark::getAppliedOutput, turnSpark::getBusVoltage},
        (values) -> inputs.turnAppliedVolts = values[0] * values[1]);
    ifOk(turnSpark, turnSpark::getOutputCurrent, (value) -> inputs.turnCurrentAmps = value);
    inputs.turnConnected = turnConnectedDebounce.calculate(!sparkStickyFault);

    // ---- CANcoder ----
    boolean cancoderOk =
        BaseStatusSignal.refreshAll(cancoderPosition, cancoderContinuousPosition).isOK();
    inputs.turnEncoderConnected = turnEncoderConnectedDebounce.calculate(cancoderOk);
    Rotation2d absolute =
        Rotation2d.fromRotations(cancoderPosition.getValueAsDouble()).minus(zeroRotation);
    inputs.turnAbsolutePosition = absolute;

    syncTurnEncoderToCancoder(inputs, cancoderOk, absolute);
    inputs.turnEncoderResyncCount = turnResyncCount;
    inputs.turnEncoderRatio = turnEncoderRatio;
    inputs.turnResyncDisabled = turnResyncDisabled;

    // ---- 里程計 ----
    inputs.odometryTimestamps =
        timestampQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryDrivePositionsRad =
        drivePositionQueue.stream().mapToDouble((Double value) -> value).toArray();
    inputs.odometryTurnPositions =
        turnPositionQueue.stream()
            .map((Double value) -> new Rotation2d(value))
            .toArray(Rotation2d[]::new);
    timestampQueue.clear();
    drivePositionQueue.clear();
    turnPositionQueue.clear();
  }

  /**
   * 把轉向馬達編碼器對齊到 CANcoder：開機第一次、轉向 SPARK 重開過（hasReset）、或模組靜止 0.25 s 以上且兩者差超過 2° 時執行。
   *
   * <p>靜止時重新對齊有個陷阱：馬達編碼器和 CANcoder 方向相反（turnInverted／turnCancoderClockwisePositive 其中一個設錯），
   * 或減速比填得比實際大兩倍以上時，每次對齊後 PID 把模組轉回目標，CANcoder 卻往反方向（或轉太多），誤差越來越大，
   * 模組就會在沒推搖桿時自己一直轉。所以每次靜止時先比較「兩個編碼器從上次對齊後各轉了多少」，比值在會發散的範圍就停用靜止對齊。
   */
  private void syncTurnEncoderToCancoder(
      ModuleIOInputs inputs, boolean cancoderOk, Rotation2d absolute) {
    var warnings = turnSpark.getStickyWarnings();
    boolean hasReset = warnings != null && warnings.hasReset;
    boolean resetRisingEdge = hasReset && !lastTurnHasReset;
    lastTurnHasReset = hasReset;

    boolean stationary = Math.abs(inputs.turnVelocityRadPerSec) < turnResyncMaxVelocityRadPerSec;
    turnStationaryCycles = stationary ? turnStationaryCycles + 1 : 0;

    if (!cancoderOk) {
      return; // CANcoder 沒資料就先用馬達編碼器，等它恢復再對齊
    }

    double cancoderRad = Units.rotationsToRadians(cancoderContinuousPosition.getValueAsDouble());
    boolean stillLongEnough = turnStationaryCycles >= turnResyncStationaryCycles;
    if (turnEncoderSeeded && stillLongEnough && !resetRisingEdge) { // SPARK 剛重開時位置歸 0，不能拿來比
      double encoderDelta = turnEncoderRawRad - turnEncoderRefRad;
      if (Math.abs(encoderDelta) >= turnRatioCheckMinRad) {
        turnEncoderRatio = (cancoderRad - cancoderRefRad) / encoderDelta;
        if (turnEncoderRatio < 0.0 || turnEncoderRatio > turnRatioMaxForResync) {
          turnResyncDisabled = true; // 一旦發現就鎖住，修好設定重新開機才會恢復
        }
      }
    }

    double errorRad = MathUtil.angleModulus(absolute.getRadians() - inputs.turnPosition.getRadians());
    boolean driftedWhileStill =
        !turnResyncDisabled && stillLongEnough && Math.abs(errorRad) > turnResyncThresholdRad;
    if (turnEncoderSeeded && !resetRisingEdge && !driftedWhileStill) {
      return;
    }

    tryUntilOk(turnSpark, 3, () -> turnEncoder.setPosition(absolute.getRadians()));
    if (hasReset) {
      turnSpark.clearFaults();
    }
    turnEncoderSeeded = true;
    turnResyncCount++;
    turnStationaryCycles = 0;
    turnEncoderRawRad = absolute.getRadians();
    turnEncoderRefRad = turnEncoderRawRad;
    cancoderRefRad = cancoderRad;
    inputs.turnPosition = absolute; // 這個迴圈先用 CANcoder 的角度
  }

  @Override
  public void setDriveOpenLoop(double output) {
    driveSpark.setVoltage(output);
  }

  @Override
  public void setTurnOpenLoop(double output) {
    turnSpark.setVoltage(output);
  }

  @Override
  public void setDriveVelocity(double velocityRadPerSec) {
    double ffVolts =
        driveKsNow * Math.signum(velocityRadPerSec) + driveKvNow * velocityRadPerSec;
    driveController.setSetpoint(
        velocityRadPerSec,
        ControlType.kVelocity,
        ClosedLoopSlot.kSlot0,
        ffVolts,
        ArbFFUnits.kVoltage);
  }

  @Override
  public void setTurnPosition(Rotation2d rotation) {
    // 馬達編碼器已經對齊成模組角度（零點已扣），直接送目標角度
    double setpoint =
        MathUtil.inputModulus(rotation.getRadians(), turnPIDMinInput, turnPIDMaxInput);
    turnController.setSetpoint(setpoint, ControlType.kPosition);
  }

  @Override
  public void setDriveGains(double kP, double kD, double kS, double kV) {
    driveKsNow = kS;
    driveKvNow = kV;
    var config = new SparkFlexConfig();
    config.closedLoop.pid(kP, 0.0, kD);
    driveSpark.configure(
        config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  @Override
  public void setTurnGains(double kP, double kD) {
    SparkBaseConfig config = turnMotorIsVortex ? new SparkFlexConfig() : new SparkMaxConfig();
    config.closedLoop.pid(kP, 0.0, kD);
    turnSpark.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }
}
