package frc.robot.subsystems.feeder;

import static frc.robot.subsystems.feeder.FeederConstants.*;
import static frc.robot.util.SparkUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.signals.UpdateModeValue;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.Distance;
import frc.robot.util.PhoenixUtil;
import java.util.function.DoubleSupplier;

/** 送球硬體：藍輪、星形輪都是 NEO＋SPARK MAX（brake），兩輪之間一個 CANrange。 */
public class FeederIOReal implements FeederIO {
  private final SparkMax blueSpark = new SparkMax(blueWheelCanId, MotorType.kBrushless);
  private final RelativeEncoder blueEncoder = blueSpark.getEncoder();
  private final SparkClosedLoopController blueController = blueSpark.getClosedLoopController();

  private final SparkMax starSpark = new SparkMax(starWheelCanId, MotorType.kBrushless);
  private final RelativeEncoder starEncoder = starSpark.getEncoder();
  private final SparkClosedLoopController starController = starSpark.getClosedLoopController();

  // 前饋（調參模式可即時改）
  private double blueKsNow = blueKs;
  private double blueKvNow = blueKv;
  private double starKsNow = starKs;
  private double starKvNow = starKv;

  private final CANrange canrange = new CANrange(canrangeCanId);
  private final StatusSignal<Boolean> isDetected = canrange.getIsDetected();
  private final StatusSignal<Distance> distance = canrange.getDistance();
  private final StatusSignal<Double> signalStrength = canrange.getSignalStrength();

  private final Debouncer blueConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer starConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final Debouncer sensorConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public FeederIOReal() {
    // ---- 藍輪 ----
    var blueConfig = new SparkMaxConfig();
    blueConfig
        .inverted(blueInverted)
        .idleMode(IdleMode.kBrake) // 藍輪停著就擋住儲球道，急加速、急煞時球也不會往前擠
        .smartCurrentLimit(blueCurrentLimit)
        .voltageCompensation(12.0);
    blueConfig
        .encoder
        .positionConversionFactor(1.0 / blueGearRatio) // 馬達圈數 -> 輪子圈數
        .velocityConversionFactor(1.0 / blueGearRatio) // 馬達 RPM -> 輪子 RPM
        // 11/13：藍輪只跑約 90 RPM，原本 10 ms／平均 2 次的解析度只有約 71 RPM（實車讀數在 71、142 之間跳）。
        // 改 32 ms／平均 8 次 → 解析度約 6 RPM、延遲約 130 ms。放球判斷都用位置，轉速只用於紀錄（VelocityKp = 0 時）
        .uvwMeasurementPeriod(32)
        .uvwAverageDepth(8);
    blueConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(blueVelocityKp, 0.0, 0.0, ClosedLoopSlot.kSlot0) // 速度
        .pid(bluePositionKp, 0.0, 0.0, ClosedLoopSlot.kSlot1) // 位置（固定角度放球）
        .outputRange(-1.0, 1.0);
    blueConfig
        .signals
        .primaryEncoderPositionAlwaysOn(true)
        .primaryEncoderPositionPeriodMs(20)
        .primaryEncoderVelocityAlwaysOn(true)
        .primaryEncoderVelocityPeriodMs(20)
        .appliedOutputPeriodMs(20)
        .busVoltagePeriodMs(20)
        .outputCurrentPeriodMs(20);
    tryUntilOk(
        blueSpark,
        5,
        () ->
            blueSpark.configure(
                blueConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

    // ---- 星形輪 ----
    var starConfig = new SparkMaxConfig();
    starConfig
        .inverted(starInverted)
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(starCurrentLimit)
        .voltageCompensation(12.0);
    starConfig
        .encoder
        .positionConversionFactor(1.0 / starGearRatio)
        .velocityConversionFactor(1.0 / starGearRatio)
        // 11/20：跟藍輪一樣改 32 ms／平均 8 次（解析度約 71 → 約 6 RPM），到速判定才不會一直在 2357／2429 間跳
        .uvwMeasurementPeriod(32)
        .uvwAverageDepth(8);
    starConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(starVelocityKp, 0.0, 0.0)
        .outputRange(-1.0, 1.0);
    starConfig
        .signals
        .primaryEncoderPositionAlwaysOn(true)
        .primaryEncoderPositionPeriodMs(20)
        .primaryEncoderVelocityAlwaysOn(true)
        .primaryEncoderVelocityPeriodMs(20)
        .appliedOutputPeriodMs(20)
        .busVoltagePeriodMs(20)
        .outputCurrentPeriodMs(20);
    tryUntilOk(
        starSpark,
        5,
        () ->
            starSpark.configure(
                starConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

    // ---- CANrange ----
    var rangeConfig = new CANrangeConfiguration();
    rangeConfig.ToFParams.UpdateMode = UpdateModeValue.ShortRange100Hz; // 每秒 100 次
    rangeConfig.ProximityParams.ProximityThreshold = canrangeProximityThresholdMeters;
    rangeConfig.ProximityParams.ProximityHysteresis = canrangeProximityHysteresisMeters;
    rangeConfig.ProximityParams.MinSignalStrengthForValidMeasurement = canrangeMinSignalStrength;
    rangeConfig.FovParams.FOVRangeX = canrangeFovRangeDeg; // FOV 縮到最小，避免掃到星形輪葉片
    rangeConfig.FovParams.FOVRangeY = canrangeFovRangeDeg;
    PhoenixUtil.tryUntilOk(5, () -> canrange.getConfigurator().apply(rangeConfig, 0.25));
    BaseStatusSignal.setUpdateFrequencyForAll(100.0, isDetected, distance, signalStrength);
    canrange.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(FeederIOInputs inputs) {
    // 藍輪
    sparkStickyFault = false;
    ifOk(blueSpark, blueEncoder::getPosition, (value) -> inputs.bluePositionRot = value);
    ifOk(blueSpark, blueEncoder::getVelocity, (value) -> inputs.blueVelocityRpm = value);
    ifOk(
        blueSpark,
        new DoubleSupplier[] {blueSpark::getAppliedOutput, blueSpark::getBusVoltage},
        (values) -> inputs.blueAppliedVolts = values[0] * values[1]);
    ifOk(blueSpark, blueSpark::getOutputCurrent, (value) -> inputs.blueCurrentAmps = value);
    inputs.blueConnected = blueConnectedDebounce.calculate(!sparkStickyFault);

    // 星形輪
    sparkStickyFault = false;
    ifOk(starSpark, starEncoder::getPosition, (value) -> inputs.starPositionRot = value);
    ifOk(starSpark, starEncoder::getVelocity, (value) -> inputs.starVelocityRpm = value);
    ifOk(
        starSpark,
        new DoubleSupplier[] {starSpark::getAppliedOutput, starSpark::getBusVoltage},
        (values) -> inputs.starAppliedVolts = values[0] * values[1]);
    ifOk(starSpark, starSpark::getOutputCurrent, (value) -> inputs.starCurrentAmps = value);
    inputs.starConnected = starConnectedDebounce.calculate(!sparkStickyFault);

    // CANrange
    var status = BaseStatusSignal.refreshAll(isDetected, distance, signalStrength);
    inputs.sensorConnected = sensorConnectedDebounce.calculate(status.isOK());
    inputs.ballDetected = status.isOK() && Boolean.TRUE.equals(isDetected.getValue());
    inputs.sensorDistanceMeters = distance.getValueAsDouble();
    inputs.sensorSignalStrength = signalStrength.getValueAsDouble();
  }

  @Override
  public void setBlueVelocity(double rpm) {
    double ffVolts = blueKsNow * Math.signum(rpm) + blueKvNow * rpm;
    blueController.setSetpoint(
        rpm, ControlType.kVelocity, ClosedLoopSlot.kSlot0, ffVolts, ArbFFUnits.kVoltage);
  }

  @Override
  public void setBluePosition(double rotations) {
    blueController.setSetpoint(rotations, ControlType.kPosition, ClosedLoopSlot.kSlot1);
  }

  @Override
  public void setBlueVoltage(double volts) {
    blueSpark.setVoltage(volts);
  }

  @Override
  public void stopBlue() {
    blueSpark.setVoltage(0.0);
  }

  @Override
  public void setStarVelocity(double rpm) {
    double ffVolts = starKsNow * Math.signum(rpm) + starKvNow * rpm;
    starController.setSetpoint(
        rpm, ControlType.kVelocity, ClosedLoopSlot.kSlot0, ffVolts, ArbFFUnits.kVoltage);
  }

  @Override
  public void setStarVoltage(double volts) {
    starSpark.setVoltage(volts);
  }

  @Override
  public void stopStar() {
    starSpark.setVoltage(0.0);
  }

  @Override
  public void setBlueGains(double velocityKp, double kS, double kV, double positionKp) {
    blueKsNow = kS;
    blueKvNow = kV;
    var config = new SparkMaxConfig();
    config
        .closedLoop
        .pid(velocityKp, 0.0, 0.0, ClosedLoopSlot.kSlot0)
        .pid(positionKp, 0.0, 0.0, ClosedLoopSlot.kSlot1);
    blueSpark.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  @Override
  public void setStarGains(double velocityKp, double kS, double kV) {
    starKsNow = kS;
    starKvNow = kV;
    var config = new SparkMaxConfig();
    config.closedLoop.pid(velocityKp, 0.0, 0.0);
    starSpark.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }
}
