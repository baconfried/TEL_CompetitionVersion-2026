package frc.robot.subsystems.shooter;

import static frc.robot.subsystems.shooter.ShooterConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;

/**
 * 仰角物理模擬。最低角度就是收起止點；編碼器和真的 SPARK 一樣是相對式：開機讀 0，要歸零後才對。 {@link
 * #simulateControllerReset()} 可以模擬 SPARK 中途重開，用來測重新歸零流程。
 */
public class PivotIOSim implements PivotIO {
  private static final DCMotor gearbox = DCMotor.getNEO(1);

  private final SingleJointedArmSim sim =
      new SingleJointedArmSim(
          gearbox,
          pivotGearRatio,
          pivotSimMoi,
          pivotSimArmLengthMeters,
          pivotLowestPhysicalAngleRad, // 最低會撞到導桿（11/20 起開機放在 30° 記號，不是靠在止點）
          pivotMaxAngleRad + Units.degreesToRadians(10.0),
          false, // 重力改用 pivotSimGravityVolts（見 updateInputs）
          pivotStowAngleRad);

  /** 編碼器讀數 = 真實角度 − offset。開機時讀 0，模仿真的 SPARK。 */
  private double encoderOffsetRad = pivotStowAngleRad;

  private boolean hasReset = true; // 開機時 SPARK 本來就會帶著 hasReset
  private double kP = pivotKp;
  private double kD = pivotKd;
  private boolean closedLoop = false;
  private double setpointRad = 0.0;
  private double feedforwardVolts = 0.0;
  private double appliedVolts = 0.0;
  private double lastErrorRad = 0.0;

  @Override
  public void updateInputs(PivotIOInputs inputs) {
    double measuredRad = sim.getAngleRads() - encoderOffsetRad;
    if (closedLoop) {
      // 模仿 SPARK 板上 PID：輸出是 duty cycle，乘 12 V（電壓補償）再加 arbFF
      double error = setpointRad - measuredRad;
      double duty = kP * error + kD * (error - lastErrorRad) / 0.02;
      lastErrorRad = error;
      duty = MathUtil.clamp(duty, -pivotMaxDutyCycle, pivotMaxDutyCycle);
      appliedVolts = duty * 12.0 + feedforwardVolts;
    }
    appliedVolts = MathUtil.clamp(appliedVolts, -12.0, 12.0);
    // 重力：等效成往下的電壓（11/13 實車量到重力很小，機構自己撐得住，見 ShooterConstants.pivotSimGravityVolts）
    sim.setInputVoltage(appliedVolts - pivotSimGravityVolts * Math.cos(sim.getAngleRads()));
    sim.update(0.02);

    inputs.connected = true;
    inputs.positionRad = sim.getAngleRads() - encoderOffsetRad;
    inputs.velocityRadPerSec = sim.getVelocityRadPerSec();
    inputs.appliedVolts = appliedVolts;
    inputs.currentAmps = Math.min(Math.abs(sim.getCurrentDrawAmps()), pivotCurrentLimit);
    inputs.tempCelsius = 25.0;
    inputs.hasReset = hasReset;
  }

  @Override
  public void setVoltage(double volts) {
    closedLoop = false;
    appliedVolts = volts;
  }

  @Override
  public void setPosition(double positionRad, double feedforwardVolts) {
    if (!closedLoop) {
      lastErrorRad = positionRad - (sim.getAngleRads() - encoderOffsetRad);
    }
    closedLoop = true;
    setpointRad = positionRad;
    this.feedforwardVolts = feedforwardVolts;
  }

  @Override
  public void resetEncoder(double positionRad) {
    encoderOffsetRad = sim.getAngleRads() - positionRad;
  }

  @Override
  public void clearStickyFaults() {
    hasReset = false;
  }

  @Override
  public void stop() {
    setVoltage(0.0);
  }

  /** 模擬 SPARK 中途重開：輸出歸零、編碼器從 0 重算、hasReset 亮起。 */
  public void simulateControllerReset() {
    encoderOffsetRad = sim.getAngleRads();
    hasReset = true;
    setVoltage(0.0);
  }

  @Override
  public void setGains(double kP, double kD) {
    this.kP = kP;
    this.kD = kD;
  }
}
