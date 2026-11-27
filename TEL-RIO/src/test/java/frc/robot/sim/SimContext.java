package frc.robot.sim;

import edu.wpi.first.hal.simulation.SimulatorJNI;
import edu.wpi.first.networktables.BooleanPublisher;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import frc.robot.Constants;
import frc.robot.MatchSettings;
import frc.robot.MatchSettings.Half;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.auto.MatchAuto;
import frc.robot.shooting.ShotBook;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.feeder.FeederIOSim;
import frc.robot.subsystems.perception.PerceptionIOSim;
import frc.robot.subsystems.shooter.PivotIOSim;
import frc.robot.subsystems.shooter.Shooter;
import java.lang.reflect.Field;
import java.util.concurrent.locks.LockSupport;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;

/**
 * 模擬中的機器人：子系統、假的 Pi、儀表板開關、搖桿。欄位都是 RobotContainer 的 private 欄位，用反射拿（只在測試裡這樣做）。
 *
 * <p>只在兩個 {@link #step()} 之間動它們：stepTiming 會等機器人執行緒跑完這個迴圈、停在下一次等待，這時讀寫不會跟機器人搶。
 */
final class SimContext {
  static final double DT = 0.02;

  /**
   * 對接測試（-PrealPi，{@link Constants#simUseRealPi}）：接真的視覺 Pi，照真實時間跑。模擬裡 NT server 時間就是 HAL 的模擬時鐘
   * （暫停時也停），Pi 用真的時鐘對時，所以模擬時鐘要跟著牆上的時鐘走。這時 pi（假的 Pi）是 null。
   */
  static final boolean REAL_PI = Constants.simUseRealPi;

  private static final long DT_MICROS = Math.round(DT * 1e6);

  /** 照真實時間跑時，每一小步至少走多久（µs）：NT server 時間一次跳這麼多，Pi 量到的時差就差不到這麼多。 */
  private static final long MIN_REAL_TIME_STEP_MICROS = 1000;

  private long wallStartNanos = -1;
  private long steppedMicros = 0;
  private long maxLagMicros = 0;

  final Robot robot;
  final RobotContainer container;
  final Drive drive;
  final Shooter shooter;
  final Feeder feeder;
  final ShotBook shotBook;
  final MatchSettings settings;
  final MatchAuto matchAuto;
  final PerceptionIOSim pi;
  final FeederIOSim feederSim;
  final SingleJointedArmSim pivotArm;
  final XboxControllerSim xbox = new XboxControllerSim(0);

  private final BooleanPublisher navOnlinePub;
  private final BooleanPublisher visionOnlinePub;
  private final BooleanPublisher pivotResetPub;
  private final StringPublisher halfPub;
  private final StringPublisher sidePub;
  private final StringPublisher autoPub;

  SimContext(Robot robot) {
    this.robot = robot;
    container = get(robot, "robotContainer");
    drive = get(container, "drive");
    shooter = get(container, "shooter");
    feeder = get(container, "feeder");
    shotBook = get(container, "shotBook");
    settings = get(container, "matchSettings");
    matchAuto = get(container, "matchAuto");
    pi = get(container, "perceptionSim");
    feederSim = get(feeder, "io");
    PivotIOSim pivotSim = get(container, "pivotSim");
    pivotArm = get(pivotSim, "sim");

    NetworkTableInstance nt = NetworkTableInstance.getDefault();
    navOnlinePub = nt.getBooleanTopic("/SmartDashboard/Sim/NavPiOnline").publish();
    visionOnlinePub = nt.getBooleanTopic("/SmartDashboard/Sim/VisionPiOnline").publish();
    pivotResetPub = nt.getBooleanTopic("/SmartDashboard/Sim/PivotSparkReset").publish();
    halfPub = nt.getStringTopic("/SmartDashboard/Match/Half/selected").publish();
    sidePub = nt.getStringTopic("/SmartDashboard/Match/Side/selected").publish();
    autoPub = nt.getStringTopic("/SmartDashboard/Auto Choices/selected").publish();

    // XboxControllerSim 的十字鍵預設是 0（＝按著「上」），真的搖桿沒按是 −1：不設的話一接上就會選到上一排
    xbox.setPOV(-1);
    xbox.notifyNewData();
  }

  /** 射擊狀態機目前的狀態（AdvantageKit 紀錄的 Shoot/State）。 */
  String shootState() {
    return SimRecorder.str(loggerEntry(), "Shoot/State");
  }

  /** 儲球道裡實際還有幾顆（含停在 CANrange 前的那顆）：斷電重開時接到下一段。 */
  int hopperBalls() {
    int hopper = get(feederSim, "ballsInHopper");
    boolean atSensor = get(feederSim, "ballAtSensor");
    return hopper + (atSensor ? 1 : 0);
  }

  /**
   * 對接測試：時鐘本來照真實時間在走（MatchSimulation 開機器人前 resumeTiming），這裡停住，之後由 {@link #step()} 跟著牆上的時鐘
   * 走。停住和開始計牆上時間在同一刻，NT server 時間接得上。
   */
  void beginRealTime() {
    SimHooks.pauseTiming();
    wallStartNanos = System.nanoTime();
  }

  /** 對接測試：模擬時鐘最多比牆上的時鐘慢多少（µs，每一小步之前量）。 */
  long maxRealTimeLagMicros() {
    return maxLagMicros;
  }

  /** 讓機器人跑一個迴圈（20 ms）。對接測試時照真實時間：分成約 1 ms 的小步，跟著牆上的時鐘走。 */
  void step() {
    if (!REAL_PI) {
      SimHooks.stepTiming(DT);
      return;
    }
    if (wallStartNanos < 0) {
      beginRealTime();
    }
    long target = steppedMicros + DT_MICROS;
    while (steppedMicros < target) {
      long wallMicros = (System.nanoTime() - wallStartNanos) / 1000;
      maxLagMicros = Math.max(maxLagMicros, wallMicros - steppedMicros);
      long due = Math.min(wallMicros, target) - steppedMicros;
      // 落後（機器人的迴圈比較慢、剛開始）時一次補上，最多補到這個迴圈的終點
      if (due >= MIN_REAL_TIME_STEP_MICROS || (due > 0 && wallMicros >= target)) {
        SimulatorJNI.stepTiming(due); // µs（SimHooks.stepTiming 是秒，換算可能少 1 µs）
        steppedMicros += due;
      } else {
        LockSupport.parkNanos(200_000);
      }
    }
  }

  /** 儀表板：上／下半場、左右側、自動選單。 */
  void selectMatch(Half half, boolean leftSide, String autoChoice) {
    halfPub.set(half == Half.FIRST ? "上半場（27 顆，站中間點）" : "下半場（18 顆，站我方那一欄）");
    sidePub.set(leftSide ? "左側" : "右側");
    autoPub.set(autoChoice);
  }

  void setNavPiOnline(boolean online) {
    navOnlinePub.set(online);
  }

  void setVisionPiOnline(boolean online) {
    visionOnlinePub.set(online);
  }

  void pressPivotReset() {
    pivotResetPub.set(true);
  }

  static void setMode(boolean enabled, boolean autonomous) {
    DriverStationSim.setAutonomous(autonomous);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  void setRightTrigger(double value) {
    xbox.setRightTriggerAxis(value);
    xbox.notifyNewData();
  }

  void setBButton(boolean pressed) {
    xbox.setBButton(pressed);
    xbox.notifyNewData();
  }

  /** 仰角真正的角度（模擬的機構，不是編碼器讀數）。 */
  double pivotTrueRad() {
    return pivotArm.getAngleRads();
  }

  /** AdvantageKit 這個迴圈的紀錄表（所有 input／output 的最新值）。 */
  static LogTable loggerEntry() {
    try {
      Field f = Logger.class.getDeclaredField("entry");
      f.setAccessible(true);
      return (LogTable) f.get(null);
    } catch (ReflectiveOperationException e) {
      throw new IllegalStateException(e);
    }
  }

  @SuppressWarnings("unchecked")
  static <T> T get(Object obj, String name) {
    Class<?> c = obj.getClass();
    while (c != null) {
      try {
        Field f = c.getDeclaredField(name);
        f.setAccessible(true);
        return (T) f.get(obj);
      } catch (NoSuchFieldException e) {
        c = c.getSuperclass();
      } catch (IllegalAccessException e) {
        throw new IllegalStateException(e);
      }
    }
    throw new IllegalStateException(obj.getClass().getSimpleName() + " 沒有欄位 " + name);
  }
}
