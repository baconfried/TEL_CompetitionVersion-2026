// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.RobotBase;

/**
 * AdvantageKit 執行模式＋全域常數。在 roboRIO 上一定是 REAL；在電腦上跑時由 simMode 決定是物理模擬（SIM）還是重播紀錄檔（REPLAY）。
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Mode {
    /** 在實車上。 */
    REAL,

    /** 物理模擬。 */
    SIM,

    /** 重播紀錄檔（AdvantageKit replay）。 */
    REPLAY
  }

  /**
   * 模擬時接真的 Orange Pi（對接測試）：Perception 改用 PerceptionIONetworkTables，/rio/phase、/rio/aim/target、/rio/pose 真的送到
   * NT（筆電的模擬就是 NT server），Pi 的 heartbeat、指定格、偏角從 NT 收；底盤、發射、送球照舊模擬。沒接的那一片 Pi 照離線的備援走。
   * 開法：系統屬性 -Dtel.realPi=true（./gradlew simulateMatch -PrealPi 會設），或環境變數 TEL_REAL_PI=1。實車一定走 NT，不看這個。
   */
  public static final boolean simUseRealPi =
      Boolean.getBoolean("tel.realPi") || "1".equals(System.getenv("TEL_REAL_PI"));

  /**
   * 調參模式：true 時 PID／前饋可以在 AdvantageScope（Tuning 模式）或 Elastic 的 /Tuning/ 底下即時修改（見 LoggedTunableNumber）。
   * ★ 比賽前改成 false：一律用 Constants 裡寫的值，避免現場有人誤改。
   */
  public static final boolean tuningMode = true;

  /** Xbox 搖桿接在 Driver Station 的哪個 USB 位置（規則：只能用 1 個遙控器）。 */
  public static final int driverControllerPort = 0;

  /**
   * 測試用第二支 Xbox 搖桿（test1_controller）接在 Driver Station 的哪個 USB 位置。比賽只能用 1 個遙控器，上場前要拔掉；沒接的時候程式當成它的搖桿、按鍵都沒動。
   */
  public static final int test1ControllerPort = 1;

  /**
   * 調 PID 用的第三支 Xbox 搖桿（testPID）：選機構、按住跑 SysId 的四個測試。接在 Driver Station 的 USB 2 號，比賽前拔掉。
   */
  public static final int testPidControllerPort = 2;

  /**
   * 手動期間能不能選 TEL 洞。TEL 洞的燈只在開賽後亮 60 秒，第 61 秒起改遙控時已經熄燈、沒有加分，所以預設關掉。
   */
  public static final boolean teleopAllowTel = false;
}
