package frc.robot.subsystems.feeder;

import static frc.robot.subsystems.feeder.FeederConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import java.util.HashSet;
import java.util.Set;

/**
 * 送球模擬，含一個簡單的球路模型：藍輪往前轉一顆球的角度 → 球到 CANrange → 星形輪在轉就把球帶走 → 球進飛輪（呼叫 callback
 * 讓飛輪模擬掉速）。可以在電腦上把整個「放球 → 確認射出 → 回穩」流程跑一遍。
 */
public class FeederIOSim implements FeederIO {
  private static final DCMotor neo = DCMotor.getNEO(1);
  private static final double dt = 0.02;

  private enum ControlMode {
    VOLTAGE,
    VELOCITY,
    POSITION
  }

  private final DCMotorSim blueSim =
      new DCMotorSim(LinearSystemId.createDCMotorSystem(neo, 0.0005, blueGearRatio), neo);
  private final DCMotorSim starSim =
      new DCMotorSim(LinearSystemId.createDCMotorSystem(neo, 0.001, starGearRatio), neo);
  private final Runnable onBallEnterShooter;

  private double blueVelocityKpNow = blueVelocityKp;
  private double blueKsNow = blueKs;
  private double blueKvNow = blueKv;
  private double bluePositionKpNow = bluePositionKp;
  private double starVelocityKpNow = starVelocityKp;
  private double starKsNow = starKs;
  private double starKvNow = starKv;

  private ControlMode blueMode = ControlMode.VOLTAGE;
  private double blueSetpoint = 0.0;
  private double blueVolts = 0.0;
  private ControlMode starMode = ControlMode.VOLTAGE;
  private double starSetpoint = 0.0;
  private double starVolts = 0.0;

  /**
   * 模擬卡球（測試用）：第幾顆送到 CANrange 的球會卡在藍輪和星形輪之間，星形輪正轉帶不走，要反轉才會退回儲球道。每個編號只卡一次。
   */
  public final Set<Integer> jamOnBall = new HashSet<>();

  // ---- 球路模型 ----
  private int ballsInHopper = 27;
  private int ballsDelivered = 0;
  private boolean ballStuck = false;
  private double rotationsUntilNextBall = 0.5 * blueRotationsPerBall;
  private boolean ballAtSensor = false;
  private double ballAtSensorTime = 0.0;
  private double ballInTransitTime = -1.0;
  private double lastBluePositionRot = 0.0;

  /**
   * @param onBallEnterShooter 球進飛輪時呼叫（接到 FlywheelIOSim::applyBallLoad）
   */
  public FeederIOSim(Runnable onBallEnterShooter) {
    this.onBallEnterShooter = onBallEnterShooter;
  }

  @Override
  public void updateInputs(FeederIOInputs inputs) {
    // ---- 模仿 SPARK 閉迴路 ----
    double blueRpm = blueSim.getAngularVelocityRPM();
    double bluePos = blueSim.getAngularPositionRotations();
    blueVolts =
        switch (blueMode) {
          case VELOCITY ->
              blueKsNow * Math.signum(blueSetpoint)
                  + blueKvNow * blueSetpoint
                  + blueVelocityKpNow * (blueSetpoint - blueRpm) * 12.0;
          case POSITION ->
              MathUtil.clamp(bluePositionKpNow * (blueSetpoint - bluePos), -1.0, 1.0) * 12.0;
          case VOLTAGE -> blueVolts;
        };
    double starRpm = starSim.getAngularVelocityRPM();
    starVolts =
        switch (starMode) {
          case VELOCITY ->
              starKsNow * Math.signum(starSetpoint)
                  + starKvNow * starSetpoint
                  + starVelocityKpNow * (starSetpoint - starRpm) * 12.0;
          case POSITION, VOLTAGE -> starVolts;
        };
    blueSim.setInputVoltage(MathUtil.clamp(blueVolts, -12.0, 12.0));
    starSim.setInputVoltage(MathUtil.clamp(starVolts, -12.0, 12.0));
    blueSim.update(dt);
    starSim.update(dt);

    // ---- 球路模型 ----
    bluePos = blueSim.getAngularPositionRotations();
    starRpm = starSim.getAngularVelocityRPM();
    double blueDelta = bluePos - lastBluePositionRot;
    lastBluePositionRot = bluePos;

    if (blueDelta > 0.0) {
      rotationsUntilNextBall -= blueDelta;
    } else if (blueDelta < 0.0) {
      rotationsUntilNextBall = Math.min(rotationsUntilNextBall - blueDelta, blueRotationsPerBall);
    }

    if (!ballAtSensor) {
      if (rotationsUntilNextBall <= 0.0 && ballsInHopper > 0) {
        ballAtSensor = true;
        ballsInHopper--;
        ballAtSensorTime = 0.0;
        rotationsUntilNextBall += blueRotationsPerBall;
        ballsDelivered++;
        ballStuck = jamOnBall.remove(ballsDelivered);
      }
    } else if (starRpm > 0.5 * starShootRpm && !ballStuck) {
      // 星形輪在轉：把球帶過感測器
      ballAtSensorTime += dt;
      if (ballAtSensorTime >= 0.06 * starShootRpm / starRpm) {
        ballAtSensor = false;
        ballInTransitTime = 0.0;
      }
    } else if (starRpm < -100.0) {
      // 星形輪反轉：球被推回藍輪前
      ballAtSensor = false;
      ballStuck = false;
      ballsInHopper++;
      rotationsUntilNextBall = 0.05;
    }

    if (ballInTransitTime >= 0.0) {
      ballInTransitTime += dt;
      if (ballInTransitTime >= 0.04) {
        ballInTransitTime = -1.0;
        onBallEnterShooter.run();
      }
    }

    // ---- 輸出 ----
    inputs.blueConnected = true;
    inputs.bluePositionRot = bluePos;
    inputs.blueVelocityRpm = blueSim.getAngularVelocityRPM();
    inputs.blueAppliedVolts = blueVolts;
    inputs.blueCurrentAmps = Math.abs(blueSim.getCurrentDrawAmps());

    inputs.starConnected = true;
    inputs.starPositionRot = starSim.getAngularPositionRotations();
    inputs.starVelocityRpm = starRpm;
    inputs.starAppliedVolts = starVolts;
    inputs.starCurrentAmps = Math.abs(starSim.getCurrentDrawAmps());

    inputs.sensorConnected = true;
    inputs.ballDetected = ballAtSensor;
    inputs.sensorDistanceMeters = ballAtSensor ? 0.04 : 0.20;
    inputs.sensorSignalStrength = 8000.0;
  }

  @Override
  public void setBlueVelocity(double rpm) {
    blueMode = ControlMode.VELOCITY;
    blueSetpoint = rpm;
  }

  @Override
  public void setBluePosition(double rotations) {
    blueMode = ControlMode.POSITION;
    blueSetpoint = rotations;
  }

  @Override
  public void setBlueVoltage(double volts) {
    blueMode = ControlMode.VOLTAGE;
    blueVolts = volts;
  }

  @Override
  public void stopBlue() {
    setBlueVoltage(0.0);
  }

  @Override
  public void setStarVelocity(double rpm) {
    starMode = ControlMode.VELOCITY;
    starSetpoint = rpm;
  }

  @Override
  public void setStarVoltage(double volts) {
    starMode = ControlMode.VOLTAGE;
    starVolts = volts;
  }

  @Override
  public void stopStar() {
    setStarVoltage(0.0);
  }

  /** 模擬補球（救援卡回起始框裝球）。 */
  public void refill(int balls) {
    ballsInHopper = balls;
  }

  @Override
  public void setBlueGains(double velocityKp, double kS, double kV, double positionKp) {
    blueVelocityKpNow = velocityKp;
    blueKsNow = kS;
    blueKvNow = kV;
    bluePositionKpNow = positionKp;
  }

  @Override
  public void setStarGains(double velocityKp, double kS, double kV) {
    starVelocityKpNow = velocityKp;
    starKsNow = kS;
    starKvNow = kV;
  }
}
