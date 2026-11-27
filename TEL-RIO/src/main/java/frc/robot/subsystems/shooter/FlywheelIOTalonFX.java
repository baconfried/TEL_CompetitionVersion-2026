package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.*;
import static frc.robot.util.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Temperature;
import edu.wpi.first.units.measure.Voltage;

/** 飛輪：Kraken X60（TalonFX，Phoenix 6），VelocityVoltage 速度閉迴路。 */
public class FlywheelIOTalonFX implements FlywheelIO {
  private final TalonFX talon = new TalonFX(flywheelCanId);

  private final VelocityVoltage velocityRequest =
      new VelocityVoltage(0.0).withSlot(0).withEnableFOC(flywheelUseFoc);
  private final VoltageOut voltageRequest = new VoltageOut(0.0).withEnableFOC(flywheelUseFoc);
  private final NeutralOut neutralRequest = new NeutralOut();

  private final StatusSignal<Angle> position = talon.getPosition();
  private final StatusSignal<AngularVelocity> velocity = talon.getVelocity();
  private final StatusSignal<Voltage> appliedVolts = talon.getMotorVoltage();
  private final StatusSignal<Current> statorCurrent = talon.getStatorCurrent();
  private final StatusSignal<Current> supplyCurrent = talon.getSupplyCurrent();
  private final StatusSignal<Temperature> temp = talon.getDeviceTemp();

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  public FlywheelIOTalonFX() {
    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast; // 飛輪停的時候讓它自己滑行
    config.MotorOutput.Inverted =
        flywheelInverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.CurrentLimits.StatorCurrentLimit = flywheelStatorCurrentLimit;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = flywheelSupplyCurrentLimit;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.Feedback.SensorToMechanismRatio = flywheelGearRatio;
    config.Slot0.kS = flywheelKs;
    config.Slot0.kV = flywheelKv;
    config.Slot0.kP = flywheelKp;
    tryUntilOk(5, () -> talon.getConfigurator().apply(config, 0.25));

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, position, velocity, appliedVolts, statorCurrent, supplyCurrent);
    BaseStatusSignal.setUpdateFrequencyForAll(4.0, temp);
    talon.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    var status =
        BaseStatusSignal.refreshAll(position, velocity, appliedVolts, statorCurrent, supplyCurrent);
    BaseStatusSignal.refreshAll(temp);
    inputs.connected = connectedDebounce.calculate(status.isOK());
    inputs.positionRot = position.getValueAsDouble();
    inputs.velocityRpm = velocity.getValueAsDouble() * 60.0; // 轉/秒 -> RPM
    inputs.appliedVolts = appliedVolts.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.tempCelsius = temp.getValueAsDouble();
  }

  @Override
  public void setVelocity(double velocityRpm) {
    talon.setControl(velocityRequest.withVelocity(velocityRpm / 60.0));
  }

  @Override
  public void setVoltage(double volts) {
    talon.setControl(voltageRequest.withOutput(volts));
  }

  @Override
  public void stop() {
    talon.setControl(neutralRequest);
  }

  @Override
  public void setGains(double kP, double kS, double kV) {
    // 只改 Slot0，其他設定不動；timeout 0 不等回應，不會卡住主迴圈
    talon.getConfigurator().apply(new Slot0Configs().withKP(kP).withKS(kS).withKV(kV), 0.0);
  }
}
