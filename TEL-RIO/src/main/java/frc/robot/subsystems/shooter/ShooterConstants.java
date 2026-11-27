package frc.robot.subsystems.shooter;

import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.util.Units;
import frc.robot.shooting.GridColumn;
import frc.robot.shooting.GridRow;

/**
 * 發射機構常數（計畫書「瞄準與射擊」一節）。標 ★ 的數值都是起始值，一定要實測調整。
 *
 * <p>仰角定義：發射方向和水平面的夾角，往上為正（弧度存在程式裡，常數用度數寫比較好讀）。
 */
public final class ShooterConstants {
  private ShooterConstants() {}

  // ================= 飛輪（Kraken X60，Phoenix 6） =================
  public static final int flywheelCanId = 10; // ★

  /**
   * 馬達轉幾圈飛輪轉一圈（TalonFX 的 SensorToMechanismRatio）。一顆馬達帶上下兩輪，以下輪為準。
   * 實車 11/06 確認：馬達 12T → 下輪 15T（減速），15 / 12 = 1.25；下輪 15T → 上輪 24T，上輪轉速是下輪的 15/24 = 0.625 倍。
   * （11/05 誤填成 0.625：顯示 3000 RPM 時下輪實際只有 1500 RPM。）
   */
  public static final double flywheelGearRatio = 15.0 / 12.0;

  public static final boolean flywheelInverted = false; // ★ 正轉時球要往外射

  /** 每顆馬達都設電流限制，避免 8 顆 Vortex＋飛輪一起加速時電壓掉太低。 */
  public static final double flywheelStatorCurrentLimit = 80.0;

  public static final double flywheelSupplyCurrentLimit = 40.0;

  /** FOC 需要 Phoenix Pro 授權；沒有授權請保持 false。 */
  public static final boolean flywheelUseFoc = false;

  // VelocityVoltage 的 Slot0 增益（單位：V、飛輪端 轉/秒）★
  // 11/13 實車：kS、kV 用 SysId 量的（三次 kS 0.063–0.079、kV 0.1453–0.1455；理論 0.12 × 1.25 = 0.15），kP 在 AdvantageScope 調的
  public static final double flywheelKs = 0.078;
  public static final double flywheelKv = 0.1453;
  public static final double flywheelKp = 0.6;

  /**
   * 預設射擊轉速 (RPM) ★ 計畫書：盡量固定轉速，換排主要靠仰角。可在 NT 上每格分開調。
   *
   * <p>11/19 從 3000 改 4000（可用上限約 4080）：實射反推 4000 RPM 出球只有約 7–8.4 m/s（原本假設 3000 RPM ≈ 9 m/s），
   * 每顆差約 ±6%。這個速度下 TEL 洞、上排很難打到，主要打下排、中排。
   */
  public static final double flywheelShootRpm = 4000.0;

  // test1 搖桿的四段固定飛輪轉速（RPM），LT 依序切換 level1 → level2 → level3 → TEL ★ 實射後改成各自的轉速
  public static final double test1FlywheelRpmLevel1 = 2500.0; // 最高 60
  public static final double test1FlywheelRpmLevel2 = 3750.0; // 55
  public static final double test1FlywheelRpmLevel3 = 3750.0; // 40.8
  public static final double test1FlywheelRpmTel = 4000.0; // 上限 flywheelMaxUsableRpm 約 4080（減速比 1.25）// 40.286

  /** Kraken X60 空載轉速（馬達 RPM）。 */
  public static final double krakenFreeSpeedRpm = 6000.0;

  /** 飛輪轉速目標的上限：空載 ÷ 減速比的 85%，再高就沒有電壓餘裕、到不了 ±3%（超過會在儀表板跳警示）。 */
  public static final double flywheelMaxUsableRpm = 0.85 * krakenFreeSpeedRpm / flywheelGearRatio;

  /** 到速判定：±3% 內，且維持 0.1 s。 */
  public static final double flywheelReadyTolerance = 0.03;

  public static final double readyDebounceSec = 0.1;

  /**
   * TEL 洞放球前，飛輪轉速還要在 ±1% 內。TEL 洞上下只容許 ±6.5 cm，出球速度差 1% 落點就差約 3 cm（3.1 m）～6 cm（備用點 4.4 m），
   * ±3% 會打低 10–19 cm。九宮格（±16.5 cm）用 ±3% 就夠，不受影響。
   */
  public static final double flywheelReadyToleranceTel = 0.01;

  /** TEL 洞只差轉速還沒穩到 ±1% 時最多等這麼久，之後照 ±3% 射（PID 還沒調好時不要整場卡在這裡）。 */
  public static final double flywheelTightToleranceMaxWaitSec = 1.0;

  /** 互鎖：飛輪實際轉速要到目標的 90%，藍輪才能往前轉。 */
  public static final double interlockFraction = 0.10;

  /**
   * 射出判定：到速之後轉速掉到目標的 (1 − 這個值) 以下，算射出一顆。11/19 從 0.05 改 0.03：實車每顆球只掉 4.7–6.5%，
   * 掉 4.7% 那顆沒算到 → 被當成卡球、又放一顆（按 A 出去好幾顆、每顆時機不同）。沒球時的抖動約 ±1.5%。
   */
  public static final double shotDropFraction = 0.03;

  /** 模擬用的飛輪轉動慣量 (kg·m²) */
  public static final double flywheelSimMoi = 0.004;

  // ================= 仰角（NEO + SPARK MAX，內建編碼器，不加絕對編碼器） =================
  public static final int pivotCanId = 11; // ★

  /**
   * 馬達轉幾圈仰角轉一圈。實車 11/05：馬達 12T → 仰角軸 36T（3:1），仰角軸 20T → 仰角尺條；實測仰角轉 12° 時仰角軸轉 160°，
   * 總減速比 = 3 × 160 / 12 = 40（12° 太小，估得不準）。
   *
   * <p>11/19 實測改 43.9：手機水平儀貼在兩個飛輪軸心的連線上，程式 16°／30°／45°／60° 時量到 9°／21°／35°／49°，四點幾乎
   * 一直線（誤差 0.5° 內），斜率 0.912 → 40 ÷ 0.912 ≈ 43.9。這只修「轉了幾度」；實際出球角度跟程式角度之間還有一個固定偏差
   * （兩軸連線不是出球方向），要用慢動作影片量出球方向才知道。解析度 360° / (42 × 43.9) ≈ 0.20°。
   */
  public static final double pivotGearRatio = 43.9;

  public static final boolean pivotInverted = false; // ★ 正電壓要讓仰角變大

  public static final int pivotCurrentLimit = 30;

  /**
   * 開機收起角度（enable 時把編碼器設成這個值）★
   * 11/20 加長預加速出口導桿後，低角度會撞導桿，改成：開機前用手把仰角放在車上「30° 記號」的位置。
   * 這裡沒有實體擋塊，所以不能再用「往下壓到底」歸零（見 pivotStallHomingEnabled）。
   * 原本是 15°（靠在最低的機械止點）。
   */
  public static final double pivotStowAngleRad = Units.degreesToRadians(30.0);

  /** 軟體限位（歸零之後才打開）★ 11/20 從 16° 改成 30°：使用者決定放棄低仰角（低仰角會撞加長的導桿）。 */
  public static final double pivotMinAngleRad = Units.degreesToRadians(30.0);

  /**
   * 實際會撞到導桿的角度（程式角度）。使用者量到最低不干涉是兩飛輪軸連線離水平 14.7°，
   * 程式角 ≈ 連線角 + 7° → 約 21.7°。只用來判斷「讀數不可能這麼低」和消背隙往下降的下限。
   */
  public static final double pivotLowestPhysicalAngleRad = Units.degreesToRadians(21.7);

  /** 消背隙「先降再升」最多降到這裡（離導桿還有約 4°）。 */
  public static final double pivotUndershootFloorRad = Units.degreesToRadians(26.0);

  /** 11/19 從 60° 改 56°：減速比改 43.9 後，原本 60° 那個實體位置讀起來是 15 + 45 × 0.912 ≈ 56°（上限的實體位置不變）。 */
  public static final double pivotMaxAngleRad = Units.degreesToRadians(56.0);

  // SPARK MAX 板上位置 PID（輸出是 duty cycle，誤差單位是弧度）★
  // 11/13 實車在 AdvantageScope 調的 1.5（3.0 時按住 RB 會晃）；11/19 減速比 40 → 43.9，×43.9/40 讓馬達端的力道不變
  public static final double pivotKp = 1.65;
  public static final double pivotKd = 0.0;
  public static final double pivotMaxDutyCycle = 0.6;

  // 重力前饋（WPILib ArmFeedforward，單位 V），算好後當 arbFF 帶給 SPARK MAX ★
  // 11/13 實車：kG 0 時機構自己撐得住（摩擦＋煞車模式比重力大），kG 0.15 會自己往上跑 → kG、kS 各取一半左右；
  // kV 看運動曲線跟隨調的（SysId 範圍太小、R² 低，沒採用）
  public static final double pivotKs = 0.08;
  public static final double pivotKg = 0.07; // 原本 0.72（40:1 理論值，模擬的臂 3.7 kg、重心 0.175 m）
  public static final double pivotKv = 0.60; // V / (rad/s)；11/13 調的 0.55 × 43.9/40（減速比修正）。更早是 0.76
  public static final double pivotKa = 0.0;

  /** 重心連線和發射方向的角度差（重心不在發射方向上時用）★ */
  public static final double pivotCogOffsetRad = 0.0;

  // 運動曲線（roboRIO 上的 TrapezoidProfile）★
  public static final double pivotMaxVelocityRadPerSec = 2.0;
  public static final double pivotMaxAccelRadPerSec2 = 8.0;

  /** 到位判定：誤差 0.4° 內、轉速夠低、維持 0.1 s（計畫書：仰角重複精度要做到 ±0.3–0.5°）。 */
  public static final double pivotToleranceRad = Units.degreesToRadians(0.4);

  public static final double pivotSettledVelocityRadPerSec = Units.degreesToRadians(3.0);

  /** 到位判斷的平均速度用最近幾個迴圈（6 個 = 0.12 s）的位置差算，見 Shooter.pivotPositionHistory。 */
  public static final int pivotSettleWindowSamples = 6;
  public static final double pivotSettleDebounceSec = 0.1;

  /** 背隙：每次都由下往上接近目標。目標比現在低時，先降到目標下方這麼多再往上走。 */
  public static final double pivotBacklashApproachRad = Units.degreesToRadians(2.0);

  /** 新目標比現在低超過這個量才走「先降再升」。 */
  public static final double pivotBacklashReplanRad = Units.degreesToRadians(0.1);

  /** 目標變化小於這個量就忽略（位姿小抖動不要一直重新規劃）。 */
  public static final double pivotGoalDeadbandRad = Units.degreesToRadians(0.05);

  // ---- 歸零（往止點靠，電流上升、速度歸零後重設位置，約 0.5 s） ----
  /** 往止點方向的低電壓（止點在低角度那端就是負的）★ */
  public static final double pivotHomingVolts = -1.5;

  public static final double pivotHomingStallCurrentAmps = 12.0;
  public static final double pivotHomingStallVelocityRadPerSec = 0.05;
  public static final double pivotHomingStallTimeSec = 0.15;

  /** 剛開始動的前 0.2 s 不判斷堵轉（起步電流本來就高）。 */
  public static final double pivotHomingIgnoreSec = 0.2;

  public static final double pivotHomingTimeoutSec = 3.0;

  /** 還沒歸零前，任何輸出都限制在這個電壓以下。 */
  public static final double pivotNotHomedMaxVolts = 2.0;

  /**
   * 是否用「低電壓往下壓到底、電流上升」來歸零（零點遺失或按 R3 時）。
   * 11/20 改成 false：加了導桿之後低角度那端沒有實體擋塊，往下壓會壓到導桿。
   * 改成：SPARK 中途重開 → 沿用重開前最後的角度；按 R3 → 只能在 disable 時、把仰角放回 30° 記號後按。
   */
  public static final boolean pivotStallHomingEnabled = false;

  /** 讀數比實際最低角度（導桿）還低這麼多（物理上不可能）→ 判定零點遺失（SPARK 中途重開，位置從 0 重算）。 */
  public static final double pivotZeroLostMarginRad = Units.degreesToRadians(3.0);

  /** 第一次 enable 時直接把編碼器設成收起角度（開機前要把仰角放在 30° 記號上）。 */
  public static final boolean pivotAssumeStowedOnFirstEnable = true;

  // 模擬用
  public static final double pivotSimMoi = 0.15;
  public static final double pivotSimArmLengthMeters = 0.35;
  /**
   * 模擬的重力（換算成馬達電壓，乘 cos(角度)）。原本用 3.7 kg、重心 0.175 m 算，約 0.72 V；11/13 實車量到 kG 0 也不會掉、
   * 0.15 會往上跑（摩擦＋煞車模式比重力大），模擬沒有摩擦，所以改用實測的 kG。
   */
  public static final double pivotSimGravityVolts = 0.07;

  // ================= 發射口位置 ★ =================
  /** 發射口相對車中心往前的距離 (m)。 */
  public static final double shooterOffsetXMeters = 0.0;

  /** 發射口相對車中心往左的距離 (m)；不在中心線上時，瞄準角會補 asin(偏移／距離)。 */
  public static final double shooterOffsetYMeters = 0.0;

  // ================= 仰角表：水平距離 (m) → 仰角 (度) =================
  // ★ 下面是「出球 9 m/s、出球高度 0.45 m、不計空氣阻力」算的起始值，只用來讓車先動起來。
  // 計畫書：在 2.95、3.08、3.46 m 三個距離實射校正，同一格連射看落點高低，把結果填回來。
  // 3.8–4.6 m 是下半場備用點的距離，也先用同一個模型算（原本表只到 3.46 m，超過就沿用 3.46 m 的值，模擬裡 TEL 會打高約
  // 9 cm），一樣要實射校正。
  private static final double[] tableDistances = {2.95, 3.08, 3.46, 3.8, 4.2, 4.6};
  private static final double[] bottomAnglesDeg = {25.3, 25.2, 25.3, 25.7, 26.3, 27.3};
  private static final double[] middleAnglesDeg = {36.2, 35.8, 35.1, 34.9, 35.0, 35.5};
  private static final double[] topAnglesDeg = {45.8, 45.3, 44.1, 43.6, 43.4, 43.8};
  private static final double[] telAnglesDeg = {52.9, 52.3, 51.1, 50.5, 50.4, 51.1};

  private static final InterpolatingDoubleTreeMap bottomTable = buildTable(bottomAnglesDeg);
  private static final InterpolatingDoubleTreeMap middleTable = buildTable(middleAnglesDeg);
  private static final InterpolatingDoubleTreeMap topTable = buildTable(topAnglesDeg);
  private static final InterpolatingDoubleTreeMap telTable = buildTable(telAnglesDeg);

  private static InterpolatingDoubleTreeMap buildTable(double[] anglesDeg) {
    InterpolatingDoubleTreeMap table = new InterpolatingDoubleTreeMap();
    for (int i = 0; i < tableDistances.length; i++) {
      table.put(tableDistances[i], anglesDeg[i]);
    }
    return table;
  }

  // ================= 11/21 實射：仰角固定 33°、換排靠轉速 =================
  // 離紅線 54–60 cm（射擊點 shootingSetback 0.55 m，中欄距離約 3.05 m）用校正模式實射：九宮格全進、TEL 約 75%。
  // 側欄（約 3.18 m）、下半場備用點還沒實射，先用同一組值。usePerRowRpm = false 就回到上面的仰角表＋flywheelShootRpm。
  public static final boolean usePerRowRpm = true;

  public static final double fixedPivotDeg = 33.0;
  public static final double bottomRowRpm = 3076.0;
  public static final double middleRowRpm = 3350.0;
  public static final double topRowRpm = 3680.0;
  // 11/21 中欄 TEL 實射：05:12–05:15 調到 3960 還是大多偏下，05:34 之後在 3971–3985 之間試，3980 最穩（車頭誤差 0.1–0.3°）。
  // 仰角零點是開機時用手對 30° 記號，每次重開零點都可能差一點：開機後先試射 1–2 顆，不對就在 NT 的
  // /Tuning/Targets/..._TEL/FlywheelRpm 以 10–25 RPM 為單位調。
  public static final double telRowRpm = 3980.0; // 中欄 TEL

  // 11/21 側欄 TEL 實射（使用者回報的最佳值）。九宮格的側欄還是用上面每一排的轉速。
  public static final double leftTelRpm = 3978.0;
  public static final double rightTelRpm = 3990.0;

  /** 這一排的預設射擊轉速（NT 的 /Tuning/Targets/.../FlywheelRpm 初始值）。 */
  public static double shootRpmFor(GridRow row) {
    if (!usePerRowRpm) {
      return flywheelShootRpm;
    }
    return switch (row) {
      case BOTTOM -> bottomRowRpm;
      case MIDDLE -> middleRowRpm;
      case TOP -> topRowRpm;
      case TEL -> telRowRpm;
    };
  }

  /** 這一格的預設射擊轉速：TEL 洞依欄分開，其他照排。 */
  public static double shootRpmFor(GridRow row, GridColumn column) {
    if (usePerRowRpm && row == GridRow.TEL) {
      return switch (column) {
        case LEFT -> leftTelRpm;
        case CENTER -> telRowRpm;
        case RIGHT -> rightTelRpm;
      };
    }
    return shootRpmFor(row);
  }

  /** 依目標排與水平距離查仰角（弧度）。超出表的範圍時用最近一端的值。usePerRowRpm 時固定 33°。 */
  public static double lookupPivotAngleRad(GridRow row, double distanceMeters) {
    if (usePerRowRpm) {
      return Units.degreesToRadians(fixedPivotDeg);
    }
    InterpolatingDoubleTreeMap table =
        switch (row) {
          case BOTTOM -> bottomTable;
          case MIDDLE -> middleTable;
          case TOP -> topTable;
          case TEL -> telTable;
        };
    return Units.degreesToRadians(table.get(distanceMeters));
  }
}
