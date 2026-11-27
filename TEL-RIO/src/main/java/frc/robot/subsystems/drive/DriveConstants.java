// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.
//
// 改自 AdvantageKit Spark Swerve 範本（v26），配合 TEL 2026 自製 swerve 修改：
// 驅動、轉向都是 NEO Vortex＋SPARK Flex，轉向絕對角度用 CTRE CANcoder。

package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;

/**
 * 底盤常數。標 ★ 的數值一定要依實車量測／校正後修改。
 *
 * <p>座標系（整份程式共用）：原點在作業區「靠操作區、右手邊」的角落；+x 朝九宮格板，+y 朝左。車頭角 0° 代表車頭朝九宮格板，逆時針為正。
 */
public class DriveConstants {
  // ---------------- 速度上限 ----------------
  /** 物理最高速，只拿來做輪速飽和（desaturate），手動駕駛的上限在下面另外設 ★ */
  // 11/21 輪徑從 3.888 改 2.033 吋（直線實測）：同一個馬達極速換算成的實際車速 × 2.033／3.888 → 4.8 改 2.51
  public static final double maxSpeedMetersPerSec = 2.51;

  /** 手動駕駛：搖桿推滿時的平移速度 (m/s)。場地只有 4 × 5 m，不需要開到極速。 */
  public static final double teleopMaxLinearSpeed = 2.51; // 11/21 跟輪徑一起改，搖桿推滿的實際速度跟以前一樣

  /** 手動駕駛：搖桿推滿時的旋轉速度 (rad/s)。 */
  public static final double teleopMaxAngularSpeed = 2.1; // 11/21 跟輪徑一起改（4.0 × 0.523），實際轉速跟以前一樣

  /** 慢速模式（按住 LT）時的速度倍率。 */
  public static final double teleopSlowModeScale = 0.35;

  public static final double odometryFrequency = 100.0; // Hz，計畫書：100 Hz 里程計

  // ---------------- 位姿融合 ----------------
  /**
   * PoseEstimator 的 stateStdDevs（x、y、θ 都用這個值）。LidarPoseGate 的靜止累積平均（增益 1/k）要用同一個值，改的話兩邊一起改。
   */
  public static final double estimatorStateStdDev = 0.1;

  /** 水平加速度超過這個值（g）算撞到東西，通知 LidarPoseGate ★ 實測調整（正常加速約 0.3 g）。 */
  public static final double collisionAccelThresholdGs = 0.8;

  /** LiDAR 位姿大跳動還在觀察時，射擊最多等這麼久（之後只用里程計照樣射）★ */
  public static final double maxPoseInvalidSec = 1.0;

  // ---------------- 車體尺寸 ★ ----------------
  /** 左右兩個模組中心（輪子接地點）的距離 (m) ★ */
  public static final double trackWidth = 0.375;

  /** 前後兩個模組中心的距離 (m) ★ */
  public static final double wheelBase = 0.375;

  /** 車框（含保險桿）外緣的一半長／寬 (m)，給紅線防護用 ★ */
  public static final double halfFrameLength = 0.25;

  public static final double halfFrameWidth = 0.25;

  public static final double driveBaseRadius = Math.hypot(trackWidth / 2.0, wheelBase / 2.0);
  public static final Translation2d[] moduleTranslations =
      new Translation2d[] {
        new Translation2d(trackWidth / 2.0, wheelBase / 2.0), // 左前 FL
        new Translation2d(trackWidth / 2.0, -wheelBase / 2.0), // 右前 FR
        new Translation2d(-trackWidth / 2.0, wheelBase / 2.0), // 左後 BL
        new Translation2d(-trackWidth / 2.0, -wheelBase / 2.0) // 右後 BR
      };

  // ---------------- 轉向零點 ★ ----------------
  // 輪子朝正前方時 CANcoder 讀到的角度。單位是「圈」（Phoenix Tuner X 的 Absolute Position，會是 1/4096 的倍數），
  // 所以用 Rotation2d.fromRotations；用 AdvantageScope 讀 Drive/ModuleN/TurnAbsolutePosition（弧度）的話要改成 new Rotation2d(弧度)。
  // 校正步驟寫在 TELEOP_README.md。零點放在程式裡，程式啟動時會把 CANcoder 的 Magnet Offset 設成 0，
  // 所以「不要」在 Phoenix Tuner X 裡設 Magnet Offset。
  public static final Rotation2d frontLeftZeroRotation = Rotation2d.fromRotations(-0.333251953125);
  public static final Rotation2d frontRightZeroRotation = Rotation2d.fromRotations(-0.4560546875); // 量到 0.0439，再加半圈：驅動方向反了
  public static final Rotation2d backLeftZeroRotation = Rotation2d.fromRotations(0.0078125);
  public static final Rotation2d backRightZeroRotation = Rotation2d.fromRotations(0.150146484375); // 量到 -0.3499，再加半圈：驅動方向反了

  // ---------------- CAN ID ★ ----------------
  public static final int pigeonCanId = 19;

  public static final int frontLeftDriveCanId = 1;
  public static final int backLeftDriveCanId = 3;
  public static final int frontRightDriveCanId = 5;
  public static final int backRightDriveCanId = 7;

  public static final int frontLeftTurnCanId = 2;
  public static final int backLeftTurnCanId = 4;
  public static final int frontRightTurnCanId = 6;
  public static final int backRightTurnCanId = 8;

  /** 四個 CTRE CANcoder（接 roboRIO 的 CAN bus；如果接 CANivore，要改 ModuleIOSpark 裡 new CANcoder 的參數）★ */
  public static final int frontLeftTurnEncoderCanId = 21;
  public static final int frontRightTurnEncoderCanId = 22;
  public static final int backLeftTurnEncoderCanId = 23;
  public static final int backRightTurnEncoderCanId = 24;

  // ---------------- 驅動馬達（NEO Vortex + SPARK Flex） ----------------
  /**
   * 計畫書風險表：8 顆 Vortex＋飛輪同時加速會掉電壓，所以每顆都設電流限制。
   * 不超過 40 A：PDH 每個通道的斷路器是 40 A，長時間超過會跳開。
   */
  public static final int driveMotorCurrentLimit = 40;

  /**
   * 輪子半徑 (m) ★ 11/21 實測：手動直線開一段，里程計算 5.03 m、實際（加速度計積分，使用者確認）2.63 m → 3.888 × 2.63 ／ 5.03 = 2.033 吋（約 4 吋輪）。
   * 自動備用路線也一樣：里程計以為到射擊點，實際少走 1.2–2 m（加速度計、相機方位角都對得上）。換輪子、胎皮、齒輪後要重量。
   */
  public static final double wheelRadiusMeters = Units.inchesToMeters(2.033);

  /** 驅動減速比：馬達轉幾圈輪子轉一圈 ★ 自製模組請填實際齒輪比（這裡是範例值）。 */
  public static final double driveMotorReduction = 7.5;

  public static final DCMotor driveGearbox = DCMotor.getNeoVortex(1);

  // 驅動編碼器換算
  public static final double driveEncoderPositionFactor =
      2 * Math.PI / driveMotorReduction; // 馬達圈數 -> 輪子弧度
  public static final double driveEncoderVelocityFactor =
      (2 * Math.PI) / 60.0 / driveMotorReduction; // 馬達 RPM -> 輪子 rad/s

  // 驅動 PID／前饋 ★（用 auto 選單裡的 "Drive Simple FF Characterization" 量 kS、kV）
  // 11/17 實車：kS、kV 用 SysId 量的（動態 4 V；R² 0.98／0.95，kV 跟理論 0.127 一致），kP 在 AdvantageScope 調的
  // （SysId 0.0272 V/(rad/s) ÷ 12 ≈ 0.0023，實車調到 0.0045 跟隨良好、不震）。原本 kP 0、kS 0、kV 0.1
  // ---- 練習場（11/17，原本的值，保留）----
  public static final double driveKpPractice = 0.0045; // duty cycle／(輪子 rad/s)
  public static final double driveKdPractice = 0.0;
  public static final double driveKsPractice = 0.083; // V
  public static final double driveKvPractice = 0.126; // V／(輪子 rad/s)

  // ---- 比賽場地（11/21 現場 SysId：準靜態、動態各兩趟；R² 0.90／0.95）----
  // kS 0.129（比練習場大：場地摩擦比較大）、kV 0.1245（跟理論 0.127、練習場 0.126 一致）。
  // kP：SysId 算 0.0083 V/(rad/s) ÷ 12 ≈ 0.0007，偏保守（速度量測延遲 80 ms），先沿用練習場實調的 0.0045；現場在 /Tuning/Drive/kP 確認
  public static final double driveKpVenue = 0.0045;
  public static final double driveKdVenue = 0.0;
  public static final double driveKsVenue = 0.129;
  public static final double driveKvVenue = 0.1245;

  /** true：用比賽場地這組；false：用練習場那組。 */
  public static final boolean useVenueDriveGains = true;

  public static final double driveKp = useVenueDriveGains ? driveKpVenue : driveKpPractice;
  public static final double driveKd = useVenueDriveGains ? driveKdVenue : driveKdPractice;
  public static final double driveKs = useVenueDriveGains ? driveKsVenue : driveKsPractice;
  public static final double driveKv = useVenueDriveGains ? driveKvVenue : driveKvPractice;
  public static final double driveSimP = 0.05;
  public static final double driveSimD = 0.0;
  public static final double driveSimKs = 0.0;

  /**
   * 模擬的驅動前饋 V／(輪子 rad/s)，由 driveGearbox、driveMotorReduction 算（Vortex 7.5:1 約 0.125）。原本是範本的 0.0789，
   * 模擬的車只跑到指令速度的 74%。
   */
  public static final double driveSimKv = driveMotorReduction / driveGearbox.KvRadPerSecPerVolt;

  // ---------------- 轉向馬達 ----------------
  /** 轉向馬達是 NEO Vortex＋SPARK Flex（true）或 NEO 550＋SPARK MAX（false）。 */
  public static final boolean turnMotorIsVortex = true;

  /**
   * 轉向馬達正轉時，從上往下看模組要「逆時針」轉；相反就把那個模組改成 true ★ 每個模組分開設（順序 FL, FR, BL, BR），
   * 因為四個模組的馬達裝法不一定一樣。
   */
  public static final boolean[] turnInverted = {false, false, false, false};

  public static final int turnMotorCurrentLimit = turnMotorIsVortex ? 30 : 20;

  /** 轉向減速比：馬達轉幾圈模組轉一圈 ★ 自製模組請填實際齒輪比（這裡是範例值）。填錯會一直跳「重新對齊」警示。 */
  public static final double turnMotorReduction = 20;

  public static final DCMotor turnGearbox =
      turnMotorIsVortex ? DCMotor.getNeoVortex(1) : DCMotor.getNeo550(1);

  // 轉向「馬達內建編碼器」換算（PID 用它，開機時用 CANcoder 校正）
  public static final double turnEncoderPositionFactor =
      2 * Math.PI / turnMotorReduction; // 馬達圈數 -> 模組弧度
  public static final double turnEncoderVelocityFactor =
      (2 * Math.PI) / 60.0 / turnMotorReduction; // 馬達 RPM -> 模組 rad/s

  // ---------------- CANcoder ----------------
  /**
   * 從上往下看模組逆時針轉時，TurnAbsolutePosition 要變大；變小就把那個模組改成 true（看 CANcoder 裝的方向）★
   * 順序 FL, FR, BL, BR。改了之後讀到的角度會變，零點要重量。
   */
  public static final boolean[] turnCancoderClockwisePositive = {false, false, false, false};

  /** 馬達編碼器和 CANcoder 差超過這個角度（且模組沒在轉）就重新對齊。要大於轉向齒輪的背隙。 */
  public static final double turnResyncThresholdRad = Units.degreesToRadians(2.0);

  /** 轉向轉速低於這個值才算「沒在轉」（CANcoder 有延遲，轉動中不對齊）。 */
  public static final double turnResyncMaxVelocityRadPerSec = 0.05;

  /** 要連續幾個迴圈（每個 20 ms）沒在轉才對齊：13 個約 0.25 s。 */
  public static final int turnResyncStationaryCycles = 13;

  /**
   * 方向／減速比自我檢查：上次對齊後轉向馬達編碼器至少轉了這麼多，才拿來和 CANcoder 比（太小會被背隙、雜訊影響）。
   */
  public static final double turnRatioCheckMinRad = Units.degreesToRadians(30.0);

  /** CANcoder 轉的量 ÷ 馬達編碼器轉的量，正常是 1；超出這個範圍就跳警示（減速比或方向可能不對）。 */
  public static final double turnRatioWarnTolerance = 0.1;

  /**
   * 比值小於 0（方向相反）或大於這個值時，靜止時重新對齊會「越對越歪」讓模組自己一直轉，所以停用靜止重新對齊， 只保留開機和 SPARK 重開時的對齊。
   */
  public static final double turnRatioMaxForResync = 1.8;

  // 轉向 PID（SPARK 板上，誤差單位：模組弧度，輸出 duty cycle）★
  public static final double turnKp = 2.0;
  public static final double turnKd = 0.0;
  public static final double turnSimP = 8.0;
  public static final double turnSimD = 0.0;
  public static final double turnPIDMinInput = 0; // 弧度
  public static final double turnPIDMaxInput = 2 * Math.PI; // 弧度
}
