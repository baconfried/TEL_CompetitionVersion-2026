package frc.robot.auto;

import edu.wpi.first.math.util.Units;

/** 自動期間（第 1–60 秒）的參數。標 ★ 的都是起始值，要用實測紀錄調。 */
public final class AutoConstants {
  private AutoConstants() {}

  // ---------------- 開到射擊點（計畫書「自動路徑（Nav2）」） ----------------
  /** 送給 Nav2 的目標點在射擊點後方這麼遠（高速時才不會衝過頭越過紅線）。 */
  public static final double navGoalSetbackMeters = 0.2;

  /** 離射擊點這麼近（或 Nav2 回報到達），roboRIO 接手最後一段定位。 */
  public static final double handoverDistanceMeters = 0.3;

  /** 超過這麼久沒有新的 cmd_vel 就停車，改走保底路徑。 */
  public static final double navCommandTimeoutSec = 0.2;

  /** 送出目標點後，等 Nav2 第一個指令最多這麼久（Nav2 要先規劃路徑）★ */
  public static final double navFirstCommandTimeoutSec = 0.5;

  /** 執行 Nav2 指令時的速度上限（跟 MPPI 的 vx_max 一致，分段往上調）★ */
  public static final double navMaxLinearSpeed = 3.0;

  public static final double navMaxAngularSpeed = 3.0;

  /** 保底直線路徑（只靠里程計，ProfiledPIDController）★ */
  public static final double fallbackMaxSpeed = 2.0;

  public static final double fallbackMaxAccel = 2.5;

  /**
   * 下半場看不到對手時（定位避障 Pi 離線，或在線但 /pi/opponents 超過 0.5 s 沒更新；OpponentGuard 拿到空的清單不會限速），開往射擊點的速度上限
   * ★ 看不到對手就開慢一點，萬一撞到也比較不會被判快速衝撞。
   */
  public static final double noOpponentDataMaxSpeed = 1.0;

  public static final double fallbackDriveKp = 2.5;
  public static final double fallbackMaxOmega = 3.0;
  public static final double fallbackMaxAlpha = 6.0;
  public static final double fallbackThetaKp = 4.0;

  /**
   * 保底直線路徑開車時車頭維持進入直線路徑時的角度，到最後一段（FINAL，離目標 0.3 m、限速 1 m/s）才轉到目標車頭角。
   * 2026/11/20：11/18、11/20 兩次實測，開車途中 LED 判斷短暫跳成左欄（LED 沒開，誤判約 1 s）、車頭目標在 2 m/s 時轉 15° 又轉回來，
   * 模組算出來的轉動量是陀螺儀的 2 倍（輪子刮地打滑），里程計以為到點、車其實左右少走一大段。改 false 回到原本邊開邊轉。
   */
  public static final boolean fallbackHoldHeading = true;

  /** 最後一段定位：x、y、θ 三個 PID ★ */
  public static final double finalKp = 3.0;

  public static final double finalThetaKp = 4.0;
  public static final double finalMaxSpeed = 1.0;
  public static final double finalMaxOmega = 2.0;
  public static final double finalPositionToleranceMeters = 0.03;
  public static final double finalAngleToleranceRad = Units.degreesToRadians(1.5);

  /** 到位後速度要低於這個值、維持 0.1 s 才算停好。 */
  public static final double finalSettledSpeed = 0.08;

  public static final double finalSettleSec = 0.1;

  /** 最後一段定位最多花這麼久，到了就直接開始射（射擊會用實際位姿算角度）。 */
  public static final double finalTimeoutSec = 2.0;

  /** 開到射擊點整段最多花這麼久 ★ */
  public static final double driveTimeoutSec = 10.0;

  /** 離射擊點這麼近時開始預轉飛輪、星形輪，仰角先轉到第一格（計畫書：衝刺最後一段一起預轉）★ */
  public static final double preSpinDistanceMeters = 1.2;

  // ---------------- 到點後 ----------------
  /** 到點 X 鎖死後至少等這麼久（LiDAR 累積平均收斂約 0.3–0.5 s）。 */
  public static final double settleMinSec = 0.3;

  /** LiDAR 收斂最多等這麼久。 */
  public static final double settleMaxSec = 0.5;

  /** 累積這麼多筆 LiDAR 才算收斂。 */
  public static final int settleLidarSamples = 3;

  /** 到點時 LED 還沒判斷出來，最多再等這麼久，還是不知道就不射 TEL。 */
  public static final double designatedWaitSec = 1.0;

  /** 仰角沒歸零時最多等這麼久（歸零會自動進行），等不到就停止射擊。 */
  public static final double pivotHomingWaitSec = 4.0;

  // ---------------- 配球（計畫書「比賽策略」） ----------------
  /** 上半場 TEL 洞射幾顆（命中率不到上排一半時改成 1，其餘 2 顆回到上排）★ 儀表板 Auto/TelBallsFirstHalf。 */
  public static final int defaultTelBallsFirstHalf = 3;

  /** 下半場 TEL 洞射幾顆 ★ 儀表板 Auto/TelBallsSecondHalf。 */
  public static final int defaultTelBallsSecondHalf = 2;
}
