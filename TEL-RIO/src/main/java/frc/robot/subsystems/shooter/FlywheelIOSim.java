package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.FlywheelSim;

/** 飛輪物理模擬：用軟體模仿 TalonFX 的 VelocityVoltage（kS、kV、kP），球進飛輪時轉速會掉。 */
public class FlywheelIOSim implements FlywheelIO {
  private static final DCMotor gearbox = DCMotor.getKrakenX60(1);

  /** 模擬每顆球帶走的轉速比例（讓「飛輪掉速 → 射出 +1」在模擬裡也會發生）。 */
  private static final double ballSpeedLossFraction = 0.10;

  private final FlywheelSim sim =
      new FlywheelSim(
          LinearSystemId.createFlywheelSystem(gearbox, flywheelSimMoi, flywheelGearRatio),
          gearbox);

  private double kP = flywheelKp;
  private double kS = flywheelKs;
  private double kV = flywheelKv;
  private double positionRot = 0.0;

  private boolean closedLoop = false;
  private double goalRps = 0.0;
  private double appliedVolts = 0.0;

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    double velocityRps = sim.getAngularVelocityRPM() / 60.0;
    if (closedLoop) {
      // TalonFX 設了 SensorToMechanismRatio 之後，增益的單位就是「機構端」的轉/秒
      appliedVolts =
          kS * Math.signum(goalRps) + kV * goalRps + kP * (goalRps - velocityRps);
    }
    appliedVolts = MathUtil.clamp(appliedVolts, -12.0, 12.0);
    // 真的飛輪有摩擦，kS 就是補它的；模擬的飛輪沒有摩擦，不扣的話會穩定在目標的 +1%（遠距離 TEL 洞會因此打高）
    double frictionVolts = Math.abs(velocityRps) > 0.1 ? flywheelKs * Math.signum(velocityRps) : 0.0;
    sim.setInputVoltage(appliedVolts - frictionVolts);
    sim.update(0.02);

    inputs.connected = true;
    positionRot += sim.getAngularVelocityRPM() / 60.0 * 0.02;
    inputs.positionRot = positionRot;
    inputs.velocityRpm = sim.getAngularVelocityRPM();
    inputs.appliedVolts = appliedVolts;
    inputs.statorCurrentAmps = Math.abs(sim.getCurrentDrawAmps());
    inputs.supplyCurrentAmps = Math.abs(sim.getCurrentDrawAmps()) * Math.abs(appliedVolts) / 12.0;
    inputs.tempCelsius = 25.0;
  }

  @Override
  public void setVelocity(double velocityRpm) {
    closedLoop = true;
    goalRps = velocityRpm / 60.0;
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    appliedVolts = volts;
  }

  @Override
  public void stop() {
    setVoltage(0.0);
  }

  /** 模擬一顆球進入飛輪：轉速瞬間下降。由 FeederIOSim 呼叫。 */
  public void applyBallLoad() {
    sim.setAngularVelocity(sim.getAngularVelocityRadPerSec() * (1.0 - ballSpeedLossFraction));
  }

  @Override
  public void setGains(double kP, double kS, double kV) {
    this.kP = kP;
    this.kS = kS;
    this.kV = kV;
  }
}
