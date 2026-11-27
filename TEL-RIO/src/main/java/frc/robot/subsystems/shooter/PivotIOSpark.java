package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.*;
import static frc.robot.util.SparkUtil.*;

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
import java.util.function.DoubleSupplier;

/** 仰角：NEO＋SPARK MAX，只用馬達內建編碼器（每轉 42 count）。 */
public class PivotIOSpark implements PivotIO {
  private final SparkMax spark = new SparkMax(pivotCanId, MotorType.kBrushless);
  private final RelativeEncoder encoder = spark.getEncoder();
  private final SparkClosedLoopController controller = spark.getClosedLoopController();
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public PivotIOSpark() {
    var config = new SparkMaxConfig();
    config
        .inverted(pivotInverted)
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(pivotCurrentLimit)
        .voltageCompensation(12.0);
    config
        .encoder
        .positionConversionFactor(2.0 * Math.PI / pivotGearRatio) // 馬達圈數 -> 仰角弧度
        .velocityConversionFactor(2.0 * Math.PI / pivotGearRatio / 60.0) // 馬達 RPM -> rad/s
        .uvwMeasurementPeriod(10)
        .uvwAverageDepth(2);
    // 注意：不使用 SPARK 的硬體軟限位。SPARK 中途重開後位置會從 0 重算，硬體軟限位反而會擋住「往止點靠」的重新歸零；
    // 軟體限位改在 Shooter 裡做（歸零之後才打開）。
    config
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(pivotKp, 0.0, pivotKd)
        .outputRange(-pivotMaxDutyCycle, pivotMaxDutyCycle);
    config
        .signals
        .primaryEncoderPositionAlwaysOn(true)
        .primaryEncoderPositionPeriodMs(20)
        .primaryEncoderVelocityAlwaysOn(true)
        .primaryEncoderVelocityPeriodMs(20)
        .appliedOutputPeriodMs(20)
        .busVoltagePeriodMs(20)
        .outputCurrentPeriodMs(20);
    tryUntilOk(
        spark,
        5,
        () -> spark.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));
  }

  @Override
  public void updateInputs(PivotIOInputs inputs) {
    sparkStickyFault = false;
    ifOk(spark, encoder::getPosition, (value) -> inputs.positionRad = value);
    ifOk(spark, encoder::getVelocity, (value) -> inputs.velocityRadPerSec = value);
    ifOk(
        spark,
        new DoubleSupplier[] {spark::getAppliedOutput, spark::getBusVoltage},
        (values) -> inputs.appliedVolts = values[0] * values[1]);
    ifOk(spark, spark::getOutputCurrent, (value) -> inputs.currentAmps = value);
    ifOk(spark, spark::getMotorTemperature, (value) -> inputs.tempCelsius = value);
    inputs.connected = connectedDebounce.calculate(!sparkStickyFault);

    // 計畫書：每個迴圈檢查 getStickyWarnings().hasReset
    var warnings = spark.getStickyWarnings();
    inputs.hasReset = warnings != null && warnings.hasReset;
  }

  @Override
  public void setVoltage(double volts) {
    spark.setVoltage(volts);
  }

  @Override
  public void setPosition(double positionRad, double feedforwardVolts) {
    controller.setSetpoint(
        positionRad,
        ControlType.kPosition,
        ClosedLoopSlot.kSlot0,
        feedforwardVolts,
        ArbFFUnits.kVoltage);
  }

  @Override
  public void resetEncoder(double positionRad) {
    tryUntilOk(spark, 5, () -> encoder.setPosition(positionRad));
  }

  @Override
  public void clearStickyFaults() {
    spark.clearFaults();
  }

  @Override
  public void stop() {
    spark.setVoltage(0.0);
  }

  @Override
  public void setGains(double kP, double kD) {
    // 只改 PID，不重設其他參數、不寫進快閃記憶體（調好後抄回 ShooterConstants）
    var config = new SparkMaxConfig();
    config.closedLoop.pid(kP, 0.0, kD);
    spark.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }
}
