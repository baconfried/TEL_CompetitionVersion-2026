// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.
//
// 改自 AdvantageKit 範本（v26）：拿掉 BuildConstants（gversion）與 URCL，專案沒有裝這兩個。

package frc.robot;

import com.revrobotics.util.StatusLogger;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/**
 * 主程式。AdvantageKit 規定 Robot 要繼承 LoggedRobot，而且紀錄器要在建立其他東西之前設定好。
 *
 * <p>實車上紀錄檔寫到 roboRIO USB 隨身碟（/U/logs，要 FAT32），賽後可以用 AdvantageScope 看、或重播。
 */
public class Robot extends LoggedRobot {
  private Command autonomousCommand;
  private final RobotContainer robotContainer;

  public Robot() {
    Logger.recordMetadata("ProjectName", "TEL-RIO");
    Logger.recordMetadata("Event", "TEL Robot Combat 2026");

    switch (Constants.currentMode) {
      case REAL:
        // 實車：寫 USB 隨身碟＋發布到 NetworkTables
        Logger.addDataReceiver(new WPILOGWriter());
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case SIM:
        // 物理模擬：發布到 NetworkTables
        Logger.addDataReceiver(new NT4Publisher());
        break;

      case REPLAY:
        // 重播：讀紀錄檔，盡快跑完，輸出寫到新檔（檔名加 _sim）
        setUseTiming(false);
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        break;
    }

    StatusLogger.disableAutoLogging(); // 關掉 REVLib 內建紀錄，避免和 AdvantageKit 重複

    Logger.start();

    robotContainer = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    // 執行指令排程器：讀按鍵、跑指令、呼叫每個子系統的 periodic()
    CommandScheduler.getInstance().run();
    robotContainer.periodic();
  }

  @Override
  public void disabledInit() {}

  @Override
  public void disabledPeriodic() {}

  @Override
  public void autonomousInit() {
    autonomousCommand = robotContainer.getAutonomousCommand();
    if (autonomousCommand != null) {
      CommandScheduler.getInstance().schedule(autonomousCommand);
    }
  }

  @Override
  public void autonomousPeriodic() {}

  @Override
  public void teleopInit() {
    // 第 61 秒起改遙控：停掉自動程式，交給搖桿
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
  }

  @Override
  public void teleopPeriodic() {}

  @Override
  public void testInit() {
    CommandScheduler.getInstance().cancelAll();
  }

  @Override
  public void testPeriodic() {}

  @Override
  public void simulationInit() {}

  @Override
  public void simulationPeriodic() {
    robotContainer.simulationPeriodic();
  }
}
