package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.GenericHID.RumbleType;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.MatchSettings.Half;
import frc.robot.auto.AutoConstants;
import frc.robot.auto.MatchAuto;
import frc.robot.auto.MatchProgress;
import frc.robot.auto.PhaseReporter;
import frc.robot.auto.ProgressIO;
import frc.robot.auto.ProgressIOFile;
import frc.robot.auto.ProgressIOInputsAutoLogged;
import frc.robot.auto.StartPoseBroadcaster;
import frc.robot.commands.AimAndShootCommand;
import frc.robot.commands.DriveCommands;
import frc.robot.shooting.ShotBook;
import frc.robot.shooting.ShotCalculator;
import frc.robot.shooting.ShotCalculator.ShotParameters;
import frc.robot.shooting.TargetSelector;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOSpark;
import frc.robot.subsystems.feeder.Feeder;
import frc.robot.subsystems.feeder.FeederConstants;
import frc.robot.subsystems.feeder.FeederIO;
import frc.robot.subsystems.feeder.FeederIOReal;
import frc.robot.subsystems.feeder.FeederIOSim;
import frc.robot.subsystems.perception.Perception;
import frc.robot.subsystems.perception.PerceptionIO;
import frc.robot.subsystems.perception.PerceptionIONetworkTables;
import frc.robot.subsystems.perception.PerceptionIOSim;
import frc.robot.subsystems.shooter.FlywheelIO;
import frc.robot.subsystems.shooter.FlywheelIOSim;
import frc.robot.subsystems.shooter.FlywheelIOTalonFX;
import frc.robot.subsystems.shooter.PivotIO;
import frc.robot.subsystems.shooter.PivotIOSim;
import frc.robot.subsystems.shooter.PivotIOSpark;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.ShooterConstants;
import frc.robot.util.AimHeadingTracker;
import frc.robot.util.LidarPoseGate;
import frc.robot.util.OpponentGuard;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * 子系統、指令與 Xbox 搖桿對應。
 *
 * <p>手動期間（第 61 秒起）的操作流程（計畫書「失效時的備援」：開到射擊點，按鍵選格，自動瞄準射擊）：
 *
 * <pre>
 * 左搖桿        平移（場地座標：往上推 = 朝九宮格板）
 * 右搖桿 左右    旋轉
 * LT（按住）    慢速模式
 * RB（按住）    改用車身座標（推前 = 車頭方向）
 * 十字鍵 左／右  選欄（左欄、中欄、右欄）
 * 十字鍵 上／下  選排（下排、中排、上排）
 * RT（按住）    自動瞄準＋連發：轉車 → X 鎖死 → 一顆一顆射，放開就停；這一格射滿會自動停並震動
 * A            自動瞄準＋單發（不管這格滿了沒；開始時藍輪、星形輪先反轉 0.3 s）
 * Y            預轉開關：飛輪、星形輪先轉起來，仰角先調到選的那一格（開往射擊點的路上用）
 * B            全部停：飛輪、星形輪停，仰角收回，中斷射擊
 * X（按住）     X 鎖死
 * LB（按住）    手動退球：藍輪、星形輪反轉
 * Start        車頭歸零（車頭朝九宮格板時按）
 * Back         位姿對位：車子停在射擊點時按，把位置設成射擊點（車頭角保留陀螺儀的值）
 * 按右搖桿 R3   仰角重新歸零（往收起止點靠）
 * </pre>
 *
 * <p>搖桿震動：這一格射滿＝短震；沒球、連續卡球、仰角沒歸零＝長震。
 *
 * <p>測試用第二支搖桿 test1_controller（USB 1 號，比賽前拔掉）：
 *
 * <pre>
 * 左搖桿        平移（場地座標；主搖桿有推的時候以主搖桿為準）
 * 右搖桿 左右    旋轉
 * A            shooting_state：飛輪、星形輪轉定值（飛輪用 LT 選的那一段）
 * LT           飛輪轉速換下一段：level1 → level2 → level3 → TEL → level1（shooting_state 中按下立刻換）
 * B            藍輪定速連續送球（飛輪、星形輪都到 90% 才會轉），一直轉到 RT
 * Y（按住）     手動退球：星形輪、藍輪（蛛網輪）反轉，放開就停（跟主搖桿的 LB 一樣）
 * 十字鍵下（按住）只有藍輪反轉（卡球時把球退回儲球道），星形輪照常；放開就停
 * RB／LB        仰角上升／下降：按住就連續動（預設 30°/s），按一下至少走一格（預設 1°）
 * RT           stop_state：飛輪、星形輪、藍輪停（仰角留在原位）
 * Start        field-centric 車頭歸零（車頭現在朝的方向變成「前」）
 * </pre>
 *
 * <p>定值都在 SmartDashboard 的 Test1/ 底下，現場可以改（重開機回到預設值）。
 *
 * <p>調 PID 用的第三支搖桿 testPID（USB 2 號，比賽前拔掉；做法見 TUNING.md）：
 *
 * <pre>
 * LB／RB        選機構：Drive → Flywheel → Pivot → Star → Blue（看 TestPID/Mechanism）
 * A（按住）     SysId Quasistatic Forward
 * B（按住）     SysId Quasistatic Reverse
 * X（按住）     SysId Dynamic Forward
 * Y（按住）     SysId Dynamic Reverse
 * </pre>
 *
 * <p>放開就停；在 teleop 跑（自動期間沒作用）。
 *
 * <p>自動期間（第 1–60 秒）：auto 選單的「比賽自動」＝ {@link MatchAuto}（開到射擊點 → 等 LiDAR 收斂、確認 LED → 照順序射完）。
 */
public class RobotContainer {
  // 子系統
  private final Drive drive;
  private final Shooter shooter;
  private final Feeder feeder;
  private final Perception perception;

  // 自動期間
  private final PhaseReporter phaseReporter = new PhaseReporter();
  private final AimHeadingTracker aimTracker = new AimHeadingTracker();
  private final ProgressIO progressIO;
  private final ProgressIOInputsAutoLogged progressInputs = new ProgressIOInputsAutoLogged();
  private long progressSequence = 0;
  private String lastProgressContent = null;
  private String progressSummary = "沒有存檔";
  private final MatchAuto matchAuto;
  /** 自動選單的「接續」（disable 時選它就不送起點：車子還不在起始框）。 */
  private final Command resumeAuto;
  /** disable 時把起點送給定位避障 Pi（/rio/initial_pose），開賽前 AMCL 就在對的起始框。 */
  private final StartPoseBroadcaster startPoseBroadcaster = new StartPoseBroadcaster();
  private final Alert lidarRejectedAlert =
      new Alert(
          "定位避障 Pi 在線但 LiDAR 位姿 3 秒以上都沒被採用：只用里程計（看 LidarGate/LastResult 找原因）。",
          AlertType.kWarning);
  private final Alert opponentDataStaleAlert =
      new Alert(
          String.format(
              "下半場：定位避障 Pi 在線，但對手資料（/pi/opponents）超過 0.5 s 沒更新（opponent_tracker 當掉或重開？）："
                  + "看不到對手，自動開往射擊點的速度上限降到 %.1f m/s；手動不會自動依對手限速。",
              AutoConstants.noOpponentDataMaxSpeed),
          AlertType.kWarning);

  // 模擬用（只有 SIM 模式才有）
  private PivotIOSim pivotSim = null;
  private LoggedNetworkBoolean simPivotResetButton = null;
  private PerceptionIOSim perceptionSim = null;
  private LoggedNetworkBoolean simNavPiOnline = null;
  private LoggedNetworkBoolean simVisionPiOnline = null;

  // 搖桿
  private final CommandXboxController controller =
      new CommandXboxController(Constants.driverControllerPort);

  /** 測試用第二支搖桿（對應見 {@link #configureTest1Bindings()}）。 */
  private final CommandXboxController test1_controller =
      new CommandXboxController(Constants.test1ControllerPort);

  /** 調 PID 用的第三支搖桿（對應見 {@link #configureTestPidBindings()}）。 */
  private final CommandXboxController testPid_controller =
      new CommandXboxController(Constants.testPidControllerPort);

  /** testPID 搖桿要跑 SysId 的機構（LB／RB 切換）。 */
  private enum PidMechanism {
    DRIVE("Drive"), // 11/17 打開（11/13 曾暫時拿掉，先測上部機構）
    FLYWHEEL("Flywheel"),
    PIVOT("Pivot"),
    STAR("Star"),
    BLUE("Blue");

    final String label;

    PidMechanism(String label) {
      this.label = label;
    }
  }

  private PidMechanism pidMechanism = PidMechanism.DRIVE;

  /** 主搖桿的搖桿推超過這個量，就以主搖桿開車（跟 DriveCommands 的死區一樣）。 */
  private static final double STICK_ACTIVE_THRESHOLD = 0.1;

  // 射擊相關
  private final MatchSettings matchSettings = new MatchSettings();
  private final ShotCalculator shotCalculator = new ShotCalculator();
  // 手動期間能不能選到 TEL 洞（測試用，比賽前關掉；重開機回到 Constants.teleopAllowTel）
  private final LoggedNetworkBoolean teleopAllowTel =
      new LoggedNetworkBoolean("/SmartDashboard/Teleop/AllowTel", Constants.teleopAllowTel);
  private final TargetSelector targetSelector = new TargetSelector(teleopAllowTel::get);
  private final ShotBook shotBook;
  private Half lastHalf;

  // 儀表板輸入（SmartDashboard/...）
  private final LoggedDashboardChooser<Command> autoChooser;
  private final LoggedNetworkBoolean redLineGuardEnabled =
      new LoggedNetworkBoolean("/SmartDashboard/Teleop/RedLineGuard", true);
  private final LoggedNetworkBoolean stopWhenCellFull =
      new LoggedNetworkBoolean("/SmartDashboard/Teleop/StopWhenCellFull", true);
  private final LoggedNetworkBoolean shotBookResetButton =
      new LoggedNetworkBoolean("/SmartDashboard/ShotBook/ResetAll", false);
  private final LoggedNetworkBoolean shotBookReloadButton =
      new LoggedNetworkBoolean("/SmartDashboard/ShotBook/Reload", false);
  private final LoggedNetworkBoolean opponentGuardEnabled =
      new LoggedNetworkBoolean("/SmartDashboard/Teleop/OpponentGuard", true);

  // 手動期間的狀態
  private boolean spinUpEnabled = false;
  private double holdSpinUntil = 0.0;
  private boolean hasBeenEnabled = false;

  /** 射擊指令結束後，飛輪和星形輪多轉這麼久，讓卡在星形輪與飛輪之間的球射出去。 */
  private static final double SPIN_HOLD_AFTER_SHOT_SEC = 0.5;

  // ---------------- test1 搖桿 ----------------
  /** A → SHOOTING_STATE（飛輪、星形輪轉定值）；RT、主搖桿 B、disable → STOP_STATE。 */
  private enum Test1State {
    STOP_STATE,
    SHOOTING_STATE
  }

  private Test1State test1State = Test1State.STOP_STATE;

  /** test1 飛輪的四段固定轉速（LT 輪流切換）；轉速在 ShooterConstants 的 test1FlywheelRpmXxx。 */
  private enum Test1FlywheelLevel {
    LEVEL1("level1", ShooterConstants.test1FlywheelRpmLevel1),
    LEVEL2("level2", ShooterConstants.test1FlywheelRpmLevel2),
    LEVEL3("level3", ShooterConstants.test1FlywheelRpmLevel3),
    TEL("TEL", ShooterConstants.test1FlywheelRpmTel);

    final String label;
    final double rpm;

    Test1FlywheelLevel(String label, double rpm) {
      this.label = label;
      this.rpm = rpm;
    }
  }

  private Test1FlywheelLevel test1FlywheelLevel = Test1FlywheelLevel.LEVEL1;

  // test1 的定值（SmartDashboard/Test1/...，現場可以改；重開機回到這裡寫的預設值）
  private final LoggedNetworkNumber test1StarRpm =
      new LoggedNetworkNumber("/SmartDashboard/Test1/StarRpm", FeederConstants.starShootRpm);
  private final LoggedNetworkNumber test1BlueRpm =
      new LoggedNetworkNumber("/SmartDashboard/Test1/BlueRpm", FeederConstants.blueReleaseRpm);
  private final LoggedNetworkNumber test1PivotStepDeg =
      new LoggedNetworkNumber("/SmartDashboard/Test1/PivotStepDeg", 1.0);
  private final LoggedNetworkNumber test1PivotRateDegPerSec =
      new LoggedNetworkNumber("/SmartDashboard/Test1/PivotRateDegPerSec", 30.0); // 11/14 從 10 改 30（10 太慢）

  public RobotContainer() {
    // test1 搖桿平常沒接：不要每秒印一次「搖桿沒接」的警告（接上 FMS 時 WPILib 還是會印）
    DriverStation.silenceJoystickConnectionWarning(true);

    switch (Constants.currentMode) {
      case REAL -> {
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOSpark(0),
                new ModuleIOSpark(1),
                new ModuleIOSpark(2),
                new ModuleIOSpark(3));
        shooter = new Shooter(new FlywheelIOTalonFX(), new PivotIOSpark());
        feeder = new Feeder(new FeederIOReal(), shooter::isFlywheelInterlockOk);
        perception = new Perception(new PerceptionIONetworkTables());
        progressIO =
            new ProgressIOFile(Filesystem.getOperatingDirectory().toPath().resolve("tel_progress.txt"));
      }
      case SIM -> {
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim());
        FlywheelIOSim flywheelSim = new FlywheelIOSim();
        pivotSim = new PivotIOSim();
        shooter = new Shooter(flywheelSim, pivotSim);
        feeder = new Feeder(new FeederIOSim(flywheelSim::applyBallLoad), shooter::isFlywheelInterlockOk);
        simPivotResetButton = new LoggedNetworkBoolean("/SmartDashboard/Sim/PivotSparkReset", false);
        if (Constants.simUseRealPi) {
          // 對接測試：真的 Pi 經 NT 連進來（見 Constants.simUseRealPi）
          perception = new Perception(new PerceptionIONetworkTables());
        } else {
          // 假的 Orange Pi（兩片）：模擬裡純里程計就是真值。儀表板 Sim/NavPiOnline、Sim/VisionPiOnline 取消勾選＝那一片離線
          perceptionSim = new PerceptionIOSim(drive::getOdometryOnlyPose);
          perception = new Perception(perceptionSim);
          simNavPiOnline = new LoggedNetworkBoolean("/SmartDashboard/Sim/NavPiOnline", true);
          simVisionPiOnline = new LoggedNetworkBoolean("/SmartDashboard/Sim/VisionPiOnline", true);
        }
        progressIO =
            new ProgressIOFile(
                Filesystem.getOperatingDirectory().toPath().resolve("build").resolve("tel_progress_sim.txt"));
      }
      default -> {
        // 重播：IO 全部留空，資料從紀錄檔來
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        shooter = new Shooter(new FlywheelIO() {}, new PivotIO() {});
        feeder = new Feeder(new FeederIO() {}, shooter::isFlywheelInterlockOk);
        perception = new Perception(new PerceptionIO() {});
        progressIO = new ProgressIO() {};
      }
    }

    lastHalf = matchSettings.getHalf();
    shotBook = new ShotBook(lastHalf);
    progressIO.updateInputs(progressInputs); // 開機時讀一次存檔（「接續」用）
    shotBook.setOnChange(this::saveProgress);

    matchAuto =
        new MatchAuto(
            drive,
            shooter,
            feeder,
            perception,
            shotCalculator,
            shotBook,
            matchSettings,
            aimTracker,
            phaseReporter,
            () -> progressInputs.content);

    // 自動選單：預設是比賽自動（上／下半場、左右側照儀表板 Match/Half、Match/Side）
    autoChooser = new LoggedDashboardChooser<>("Auto Choices");
    autoChooser.addDefaultOption("比賽自動", matchAuto.build(MatchAuto.Mode.NORMAL));
    resumeAuto = matchAuto.build(MatchAuto.Mode.RESUME);
    autoChooser.addOption("比賽自動（接續上次進度，機器要放回起始框）", resumeAuto);
    autoChooser.addOption(
        "保底自動（不用 Nav2，roboRIO 直線路徑）", matchAuto.build(MatchAuto.Mode.FALLBACK_ONLY));
    autoChooser.addOption("不動", Commands.none());
    autoChooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

    configureButtonBindings();
  }

  /**
   * 自動期間（前 60 秒）規則只能自主控制：搖桿的按鍵、搖桿推量一律不理（十字鍵選格除外，它只是選格子、不會動到車）。
   */
  private final Trigger notInAuto = new Trigger(() -> !DriverStation.isAutonomousEnabled());

  /** 搖桿推量：自動期間一律當成 0。 */
  private static double stick(double value) {
    return DriverStation.isAutonomousEnabled() ? 0.0 : value;
  }

  private void configureButtonBindings() {
    // ---------------- 預設指令 ----------------
    // 開車：主搖桿有推就用主搖桿，不然用 test1 搖桿（LT 慢速、RB 車身座標只有主搖桿有）
    drive.setDefaultCommand(
        DriveCommands.teleopDrive(
            drive,
            () -> stick(useMainSticks() ? -controller.getLeftY() : -test1_controller.getLeftY()),
            () -> stick(useMainSticks() ? -controller.getLeftX() : -test1_controller.getLeftX()),
            () -> stick(useMainSticks() ? -controller.getRightX() : -test1_controller.getRightX()),
            () -> controller.getLeftTriggerAxis() > 0.3,
            () -> controller.getHID().getRightBumperButton(),
            redLineGuardEnabled::get,
            this::teleopOpponents));

    // 發射機構待命（見 updateShooterIdle）
    shooter.setDefaultCommand(Commands.run(this::updateShooterIdle, shooter).withName("ShooterIdle"));

    // 送球待命：藍輪停著擋住儲球道；星形輪見 updateStarIdle
    feeder.setDefaultCommand(
        Commands.run(
                () -> {
                  feeder.cancelRelease();
                  updateStarIdle();
                },
                feeder)
            .withName("FeederIdle"));

    // ---------------- 射擊 ----------------
    // RT 按住：自動瞄準＋連發
    controller
        .rightTrigger(0.5)
        .and(notInAuto)
        .whileTrue(shootCommand(AimAndShootCommand.Mode.CONTINUOUS).withName("AimAndShoot(連發)"));

    // A：自動瞄準＋單發
    controller.a().and(notInAuto).onTrue(shootCommand(AimAndShootCommand.Mode.SINGLE).withName("AimAndShoot(單發)"));

    // Y：預轉開關
    controller.y().and(notInAuto).onTrue(Commands.runOnce(() -> spinUpEnabled = !spinUpEnabled));

    // B：全部停（需要 shooter、feeder，所以會中斷正在跑的射擊指令）
    controller
        .b()
        .and(notInAuto)
        .onTrue(
            Commands.runOnce(
                    () -> {
                      spinUpEnabled = false;
                      holdSpinUntil = 0.0;
                      test1State = Test1State.STOP_STATE;
                      shooter.stopFlywheel();
                      shooter.stowPivot();
                      feeder.stopAll();
                    },
                    shooter,
                    feeder)
                .withName("StopAll"));

    // LB 按住：手動退球
    controller
        .leftBumper()
        .and(notInAuto)
        .whileTrue(
            Commands.startEnd(
                    () -> feeder.setManualReverse(true),
                    () -> feeder.setManualReverse(false),
                    feeder)
                .withName("ManualReverse"));

    // 按右搖桿 R3：仰角重新歸零
    controller
        .rightStick()
        .and(notInAuto)
        .onTrue(Commands.runOnce(shooter::requestHoming, shooter).ignoringDisable(true));

    // ---------------- 選格（十字鍵，disable 時也能先選好） ----------------
    controller.povLeft().onTrue(Commands.runOnce(targetSelector::moveLeft).ignoringDisable(true));
    controller.povRight().onTrue(Commands.runOnce(targetSelector::moveRight).ignoringDisable(true));
    controller.povUp().onTrue(Commands.runOnce(targetSelector::moveUp).ignoringDisable(true));
    controller.povDown().onTrue(Commands.runOnce(targetSelector::moveDown).ignoringDisable(true));

    // ---------------- 底盤 ----------------
    // X 按住：X 鎖死
    controller.x().and(notInAuto).whileTrue(Commands.run(drive::stopWithX, drive).withName("XLock"));

    // Start：車頭歸零（車頭朝九宮格板時按）
    controller.start().and(notInAuto).onTrue(resetHeadingCommand());

    // Back：位姿對位到射擊點（車子停在射擊點時按）
    controller
        .back()
        .and(notInAuto)
        .onTrue(
            Commands.runOnce(
                    () -> {
                      drive.setPose(
                          new Pose2d(
                              matchSettings.getShootingPose().getTranslation(),
                              drive.getRotation()));
                      Logger.recordOutput("Teleop/LastRelocalizeTimestamp", Timer.getTimestamp());
                    },
                    drive)
                .ignoringDisable(true));

    configureTest1Bindings();
    configureTestPidBindings();
  }

  /**
   * test1 搖桿（測試用第二支搖桿）的按鍵。開車在 drive 的預設指令裡（左搖桿平移、右搖桿左右旋轉）。
   *
   * <p>A／RT 只切換狀態，實際的轉速由 shooter、feeder 的預設指令每個迴圈設定，所以主搖桿的射擊（RT／A）結束後會回到 test1 的狀態。
   */
  /**
   * testPID 搖桿：LB／RB 選機構，按住 A／B／X／Y 跑 SysId 的四個測試（放開就停，換機構也會停）。資料寫進 USB 隨身碟的紀錄檔，用 WPILib
   * SysId 工具分析（步驟見 TUNING.md）。同一個機構的四個測試要在同一次開機內跑完。
   */
  private void configureTestPidBindings() {
    testPid_controller.leftBumper().onTrue(cyclePidMechanism(-1));
    testPid_controller.rightBumper().onTrue(cyclePidMechanism(1));

    for (PidMechanism mechanism : PidMechanism.values()) {
      Trigger selected = new Trigger(() -> pidMechanism == mechanism).and(notInAuto);
      testPid_controller
          .a()
          .and(selected)
          .whileTrue(pidSysIdCommand(mechanism, true, SysIdRoutine.Direction.kForward));
      testPid_controller
          .b()
          .and(selected)
          .whileTrue(pidSysIdCommand(mechanism, true, SysIdRoutine.Direction.kReverse));
      testPid_controller
          .x()
          .and(selected)
          .whileTrue(pidSysIdCommand(mechanism, false, SysIdRoutine.Direction.kForward));
      testPid_controller
          .y()
          .and(selected)
          .whileTrue(pidSysIdCommand(mechanism, false, SysIdRoutine.Direction.kReverse));
    }
  }

  /** testPID LB／RB：換上一個／下一個機構（disable 時也能先選好）。 */
  private Command cyclePidMechanism(int step) {
    return Commands.runOnce(
            () -> {
              PidMechanism[] all = PidMechanism.values();
              pidMechanism = all[Math.floorMod(pidMechanism.ordinal() + step, all.length)];
            })
        .ignoringDisable(true)
        .withName("TestPidSelectMechanism");
  }

  /** 某個機構的一個 SysId 測試。 */
  private Command pidSysIdCommand(
      PidMechanism mechanism, boolean quasistatic, SysIdRoutine.Direction direction) {
    Command command =
        switch (mechanism) {
          case DRIVE ->
              quasistatic ? drive.sysIdQuasistatic(direction) : drive.sysIdDynamic(direction);
          case FLYWHEEL ->
              quasistatic
                  ? shooter.flywheelSysIdQuasistatic(direction)
                  : shooter.flywheelSysIdDynamic(direction);
          case PIVOT ->
              quasistatic
                  ? shooter.pivotSysIdQuasistatic(direction)
                  : shooter.pivotSysIdDynamic(direction);
          case STAR ->
              quasistatic
                  ? feeder.starSysIdQuasistatic(direction)
                  : feeder.starSysIdDynamic(direction);
          case BLUE ->
              quasistatic
                  ? feeder.blueSysIdQuasistatic(direction)
                  : feeder.blueSysIdDynamic(direction);
        };
    return command.withName(
        "TestPid_"
            + mechanism.label
            + (quasistatic ? "_Quasistatic_" : "_Dynamic_")
            + (direction == SysIdRoutine.Direction.kForward ? "Forward" : "Reverse"));
  }

  private void configureTest1Bindings() {
    // A：shooting_state，飛輪、星形輪轉定值（仰角不動，交給 RB／LB）
    test1_controller
        .a()
        .and(notInAuto)
        .onTrue(
            Commands.runOnce(() -> test1State = Test1State.SHOOTING_STATE)
                .withName("Test1ShootingState"));

    // B：藍輪定速連續送球。需要 feeder，所以 RT、主搖桿的 B／LB／射擊都會中斷它（中斷時藍輪停）。
    // 互鎖在 Feeder 裡：飛輪、星形輪都到目標的 90% 才會轉，所以先按 A 再按 B（先按 B 會等 A）。
    test1_controller
        .b()
        .and(notInAuto)
        .onTrue(
            Commands.run(
                    () -> {
                      updateStarIdle(); // 這個指令佔著 feeder，星形輪改由這裡設定
                      feeder.setBlueTestRpm(test1BlueRpm.get());
                    },
                    feeder)
                .finallyDo(feeder::stopBlueTest)
                .withName("Test1BlueFeed"));

    // RB／LB：仰角上升／下降。按住就連續動，放開就停在那裡；按一下至少走一格
    test1_controller
        .rightBumper()
        .and(notInAuto)
        .whileTrue(pivotJogCommand(1.0).withName("Test1PivotUp"));
    test1_controller
        .leftBumper()
        .and(notInAuto)
        .whileTrue(pivotJogCommand(-1.0).withName("Test1PivotDown"));

    // RT：stop_state，飛輪、星形輪停；藍輪也一起停（不然球會被推進停著的星形輪卡住）。
    // 主搖桿的預轉（Y）也一起關，不然飛輪會被預轉又轉起來；仰角留在原位。
    test1_controller
        .rightTrigger(0.5)
        .and(notInAuto)
        .onTrue(
            Commands.runOnce(
                    () -> {
                      test1State = Test1State.STOP_STATE;
                      spinUpEnabled = false;
                      holdSpinUntil = 0.0;
                      shooter.stopFlywheel();
                      feeder.stopAll();
                    },
                    shooter,
                    feeder)
                .withName("Test1StopState"));

    // Y（按住）：手動退球，星形輪、藍輪（蛛網輪）反轉（跟主搖桿 LB 一樣）。需要 feeder，所以會中斷 B 的送球
    test1_controller
        .y()
        .and(notInAuto)
        .whileTrue(
            Commands.startEnd(
                    () -> feeder.setManualReverse(true),
                    () -> feeder.setManualReverse(false),
                    feeder)
                .withName("Test1ManualReverse"));

    // 十字鍵下（按住）：只有藍輪反轉，星形輪照常（卡球時用）。需要 feeder，所以會中斷 B 的送球
    test1_controller
        .povDown()
        .and(notInAuto)
        .whileTrue(
            Commands.runEnd(
                    () -> {
                      updateStarIdle(); // 這個指令佔著 feeder，星形輪改由這裡設定
                      feeder.setBlueReverse(true);
                    },
                    () -> feeder.setBlueReverse(false),
                    feeder)
                .withName("Test1BlueReverse"));

    // LT：飛輪轉速換下一段（只換目標轉速；shooting_state 中由 updateShooterIdle 每個迴圈套用，所以立刻生效）
    test1_controller.leftTrigger(0.5).onTrue(nextTest1FlywheelLevel());

    // Start：field-centric 車頭歸零
    test1_controller.start().and(notInAuto).onTrue(resetHeadingCommand());

    // X：按住時輪子擺成 X 字鎖死（跟主搖桿的 X 一樣）
    test1_controller.x().and(notInAuto).whileTrue(Commands.run(drive::stopWithX, drive).withName("XLock"));
  }

  /**
   * test1 RB／LB 按住時的指令：一按下就以 PivotRateDegPerSec 連續動；放開時如果還走不到一格（PivotStepDeg），補到一格（按一下 =
   * 走一格）。11/13 原本「先走一格、等 0.3 s 再連續動」，實車上中間會停頓一下。
   */
  private Command pivotJogCommand(double direction) {
    // 自己累計目標：每個迴圈的增量可能小於 setPivotGoal 的死區（0.05°），直接用 getPivotGoalRad() 加會一直被忽略
    double[] startGoal = {0.0};
    double[] jogGoal = {0.0};
    return Commands.runOnce(
            () -> {
              startGoal[0] = shooter.getPivotGoalRad();
              jogGoal[0] = startGoal[0];
            },
            shooter)
        .andThen(
            Commands.run(
                () -> {
                  double rateRad =
                      Units.degreesToRadians(Math.abs(test1PivotRateDegPerSec.get()));
                  jogGoal[0] =
                      MathUtil.clamp(
                          jogGoal[0] + direction * rateRad * 0.02,
                          ShooterConstants.pivotMinAngleRad,
                          ShooterConstants.pivotMaxAngleRad);
                  shooter.setPivotGoal(jogGoal[0]);
                },
                shooter))
        .finallyDo(
            () -> {
              double stepRad = Units.degreesToRadians(Math.abs(test1PivotStepDeg.get()));
              if (Math.abs(jogGoal[0] - startGoal[0]) < stepRad) {
                shooter.setPivotGoal(startGoal[0] + direction * stepRad);
              }
            });
  }

  /** test1 LT：飛輪轉速換下一段，TEL 之後回到 level1（disable 時也能先選好）。 */
  private Command nextTest1FlywheelLevel() {
    return Commands.runOnce(
            () -> {
              Test1FlywheelLevel[] levels = Test1FlywheelLevel.values();
              test1FlywheelLevel = levels[(test1FlywheelLevel.ordinal() + 1) % levels.length];
            })
        .ignoringDisable(true)
        .withName("Test1FlywheelNextLevel");
  }

  /** 主搖桿的搖桿有推（超過死區）就用主搖桿開車，不然用 test1 搖桿；兩支同時推時以主搖桿為準。 */
  private boolean useMainSticks() {
    return Math.hypot(controller.getLeftX(), controller.getLeftY()) > STICK_ACTIVE_THRESHOLD
        || Math.abs(controller.getRightX()) > STICK_ACTIVE_THRESHOLD;
  }

  /**
   * 發射機構待命（預設指令，每個迴圈）：
   *
   * <ul>
   *   <li>test1 的 shooting_state：飛輪轉定值，仰角不動（交給 test1 的 RB／LB）。
   *   <li>預轉開著（主搖桿 Y，或射擊後多轉 0.5 s）：飛輪轉到目標轉速，仰角跟著選的格子。
   *   <li>其他：飛輪停，仰角維持在原位。
   * </ul>
   */
  private void updateShooterIdle() {
    if (test1State == Test1State.SHOOTING_STATE) {
      shooter.setFlywheelRpm(test1FlywheelLevel.rpm);
    } else if (isSpinUpActive()) {
      ShotParameters params = shotCalculator.calculate(drive.getPose(), targetSelector.getTarget());
      shooter.setFlywheelRpm(params.flywheelRpm());
      shooter.setPivotGoal(params.pivotAngleRad());
    } else {
      shooter.stopFlywheel();
    }
  }

  /** 星形輪待命轉速：test1 的 shooting_state → 定值；預轉開著 → 射擊轉速；其他 → 停。 */
  private void updateStarIdle() {
    if (test1State == Test1State.SHOOTING_STATE) {
      feeder.setStarGoal(test1StarRpm.get());
    } else if (isSpinUpActive()) {
      feeder.setStarGoal(FeederConstants.starShootRpm);
    } else {
      feeder.stopStar();
    }
  }

  /** 車頭歸零（field-centric）：車頭現在朝的方向當成「朝九宮格板」（場地座標的前方）。 */
  private Command resetHeadingCommand() {
    return Commands.runOnce(
            () -> drive.setPose(new Pose2d(drive.getPose().getTranslation(), Rotation2d.kZero)),
            drive)
        .ignoringDisable(true)
        .withName("ResetHeading");
  }

  private Command shootCommand(AimAndShootCommand.Mode mode) {
    return new AimAndShootCommand(
        drive,
        shooter,
        feeder,
        shotCalculator,
        targetSelector::getTarget,
        shotBook,
        mode,
        stopWhenCellFull::get,
        drive::isPoseValid,
        aimTracker,
        phaseReporter,
        this::onShootFinished);
  }

  /** 手動駕駛要避開的對手：只有下半場、儀表板開著、Pi 有傳對手時。 */
  private List<OpponentGuard.Opponent> teleopOpponents() {
    if (matchSettings.getHalf() != Half.SECOND || !opponentGuardEnabled.get()) {
      return List.of();
    }
    return perception.getOpponents();
  }

  /** 每射一顆（或紀錄有變）就把進度寫進檔案。 */
  private void saveProgress() {
    if (matchAuto == null) {
      return;
    }
    progressIO.save(
        MatchProgress.serialize(shotBook, matchAuto.getDesignatedForProgress(), ++progressSequence));
  }

  private void onShootFinished(AimAndShootCommand.Result result) {
    holdSpinUntil = Timer.getTimestamp() + SPIN_HOLD_AFTER_SHOT_SEC;
    switch (result) {
      case CELL_FULL -> rumble(0.4, 0.3);
      case EMPTY, JAMMED, PIVOT_NOT_HOMED -> rumble(1.0, 0.8);
      default -> {}
    }
  }

  /** 搖桿震動提示。 */
  private void rumble(double strength, double seconds) {
    CommandScheduler.getInstance()
        .schedule(
            Commands.startEnd(
                    () -> controller.getHID().setRumble(RumbleType.kBothRumble, strength),
                    () -> controller.getHID().setRumble(RumbleType.kBothRumble, 0.0))
                .withTimeout(seconds)
                .ignoringDisable(true)
                .withName("Rumble"));
  }

  private boolean isSpinUpActive() {
    return spinUpEnabled || Timer.getTimestamp() < holdSpinUntil;
  }

  /** 每個迴圈呼叫（Robot.robotPeriodic）。 */
  public void periodic() {
    double now = Timer.getTimestamp();
    progressIO.updateInputs(progressInputs);
    Logger.processInputs("Progress", progressInputs);

    // ---------- Orange Pi 的資料 → 位姿融合、相機修正 ----------
    for (LidarPoseGate.Measurement m : perception.getNewLidarMeasurements()) {
      drive.addLidarMeasurement(m);
    }
    for (Perception.AimSample s : perception.getNewAimSamples()) {
      aimTracker.addSample(
          s.target(),
          s.yawRad(),
          s.timestampSec(),
          drive.samplePoseAt(s.timestampSec()).orElse(drive.getPose()),
          drive.getYawRateRadPerSec());
    }
    aimTracker.log();

    // ---------- 送給 Orange Pi ----------
    ChassisSpeeds speeds = drive.getChassisSpeeds();
    for (Drive.OdometrySample sample : drive.getRawOdometrySamples()) {
      Pose2d p = sample.pose();
      perception.publishOdometry(
          new double[] {
            p.getX(),
            p.getY(),
            p.getRotation().getRadians(),
            speeds.vxMetersPerSecond,
            speeds.vyMetersPerSecond,
            speeds.omegaRadiansPerSecond,
            sample.timestampSec()
          },
          sample.timestampSec());
    }
    perception.publishImu(drive.getPitchRad(), drive.getRollRad(), now);
    perception.publishFusedPose(drive.getPose(), now);
    PhaseReporter.Snapshot phase = phaseReporter.consume();
    perception.publishPhase(
        matchSettings.getHalf() == Half.FIRST ? "FIRST" : "SECOND",
        DriverStation.isDisabled() ? "DISABLED" : phase.phase().name(),
        phase.target());
    Logger.recordOutput("Auto/Phase", phase.phase());
    if (!progressInputs.content.equals(lastProgressContent)) {
      lastProgressContent = progressInputs.content;
      progressSummary =
          MatchProgress.parse(lastProgressContent).map(MatchProgress.Saved::summary).orElse("沒有存檔");
    }
    Logger.recordOutput("Progress/Summary", progressSummary);
    lidarRejectedAlert.set(
        DriverStation.isEnabled()
            && perception.isNavPiOnline()
            && now - drive.getLastLidarAcceptedSec() > 3.0);
    // 下半場 Pi 連 disable 時也每圈送對手（沒有對手時只有擷取時間），所以開賽前就看得出 opponent_tracker 有沒有在跑
    opponentDataStaleAlert.set(
        matchSettings.getHalf() == Half.SECOND
            && perception.isNavPiOnline()
            && !perception.isOpponentDataFresh());

    // 換上／下半場，或按了儀表板上的按鈕 → 重設射擊紀錄
    Half half = matchSettings.getHalf();
    if (half != lastHalf) {
      shotBook.reset(half);
      lastHalf = half;
    }
    if (shotBookResetButton.get()) {
      shotBook.reset(half);
      shotBookResetButton.set(false);
    }
    if (shotBookReloadButton.get()) {
      shotBook.reload();
      shotBookReloadButton.set(false);
    }

    // 第一次 enable 之前，位姿跟著儀表板選的起始框（自動程式開始時也會再設一次起點）
    if (DriverStation.isEnabled()) {
      hasBeenEnabled = true;
    } else if (!hasBeenEnabled) {
      drive.setPose(matchSettings.getStartPose());
    }
    // 同一段時間也把起點送給定位避障 Pi（/rio/initial_pose：改了就送、之後每 1 s），開賽前 AMCL 就在對的起始框，開賽第一段 Nav2
    // 才規劃得出來；「接續」不送（車子還不在起始框）。自動開始時 MatchAuto 照樣再送一次。見 StartPoseBroadcaster
    boolean sendStartPose =
        StartPoseBroadcaster.allowed(
            DriverStation.isDisabled(), hasBeenEnabled, autoChooser.get() == resumeAuto);
    startPoseBroadcaster
        .update(now, sendStartPose, matchSettings.getStartPose())
        .ifPresent(pose -> perception.publishInitialPose(pose, now));
    Logger.recordOutput("Auto/SendingStartPose", sendStartPose);

    // disable 時 test1 回到 stop_state：再 enable 時飛輪、星形輪不會自己轉起來
    if (DriverStation.isDisabled()) {
      test1State = Test1State.STOP_STATE;
    }

    targetSelector.log();
    shotBook.log();
    Logger.recordOutput("Teleop/SpinUpEnabled", spinUpEnabled);
    Logger.recordOutput("Teleop/SpinUpActive", isSpinUpActive());
    Logger.recordOutput("Teleop/ShootingPose", matchSettings.getShootingPose());
    Logger.recordOutput("Teleop/CalibrationMode", shotCalculator.isCalibrationMode());
    Logger.recordOutput("Test1/State", test1State);
    Logger.recordOutput("Test1/FlywheelLevel", test1FlywheelLevel.label);
    Logger.recordOutput("Test1/FlywheelLevelRpm", test1FlywheelLevel.rpm);
    Logger.recordOutput("Test1/Connected", test1_controller.isConnected());
    Logger.recordOutput("TestPID/Connected", testPid_controller.isConnected());
    Logger.recordOutput("TestPID/Mechanism", pidMechanism.label);
  }

  /**
   * 模擬時每個迴圈呼叫：儀表板上的 Sim/PivotSparkReset 可以模擬仰角 SPARK 中途重開；Sim/NavPiOnline、Sim/VisionPiOnline
   * 取消勾選可以模擬那一片 Pi 離線。
   */
  public void simulationPeriodic() {
    if (pivotSim != null && simPivotResetButton != null && simPivotResetButton.get()) {
      pivotSim.simulateControllerReset();
      simPivotResetButton.set(false);
    }
    if (perceptionSim != null) {
      perceptionSim.navPiOnline = simNavPiOnline.get();
      perceptionSim.visionPiOnline = simVisionPiOnline.get();
    }
  }

  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
