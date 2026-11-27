package frc.robot.subsystems.feeder;

/**
 * 儲球與送球常數（計畫書「送球：藍輪放球、星形輪預加速」一節）。標 ★ 的都是起始值，要實測調整。
 *
 * <p>球路：螺旋儲球道（重力下滾）→ 藍輪（放球閘門）→ CANrange → 星形輪（預加速）→ 飛輪。
 */
public final class FeederConstants {
  private FeederConstants() {}

  /** NEO 空載轉速（馬達 RPM）。 */
  public static final double neoFreeSpeedRpm = 5676.0;

  /**
   * 速度閉迴路的目標最多到「空載轉速 ÷ 減速比」的這個比例：再高就沒有電壓餘裕，到不了 ±3%、互鎖（90%）也不會過，一顆球都放不出去。
   */
  public static final double maxUsableSpeedFraction = 0.85;

  // ---------------- CAN ID ★ ----------------
  public static final int blueWheelCanId = 12;
  public static final int starWheelCanId = 13;
  public static final int canrangeCanId = 14;

  // ---------------- 藍輪（NEO + SPARK MAX，brake：停著就擋住儲球道） ----------------
  /** 馬達轉幾圈藍輪轉一圈。實車 11/05：直驅（原本範例值 10）。 */
  public static final double blueGearRatio = 1.0;

  public static final boolean blueInverted = false; // ★ 正轉要把球往星形輪送
  public static final int blueCurrentLimit = 25;

  /** 放球時的藍輪轉速（輪子 RPM）★ 計畫書：藍輪轉慢一點，出球速度由星形輪和飛輪決定。 */
  public static final double blueReleaseRpm = 450.0; // 11/19 改了擠壓量後實車 450 送球順、不會一次送兩顆。11/17 275、11/14 250（90 太慢）。11/06 模擬：直驅藍輪停下會滑，150 RPM 以上一次放球會多送 1～2 顆（250 每場只射 9 顆），90 正常
  
  /**
   * 放球：CANrange 看到球 → 藍輪停（煞車）、星形輪把這顆推進飛輪 → 飛輪掉速確認射出後，藍輪和星形輪一起反轉 passReverseSec 秒，
   * 把後面的球拉回去，然後星形輪回到原本轉速、飛輪繼續轉 ★ 11/19 加：藍輪 450 RPM 直驅，只斷電會靠慣性多滑一段，按 A 一次出去約 3 顆。
   * 11/19 晚上實車：用固定延遲（看到球就反轉、或 0.2 s 後反轉）常把正要進飛輪的球拉回來，改成「確認射出才反轉」。
   * 還是多送就加大電壓或時間；星形輪回不到速、下一顆等太久就減小。
   */
  public static final double bluePassReverseVolts = -3.0;

  public static final double starPassReverseVolts = -3.0;

  public static final double passReverseSec = 0.3;

  /**
   * 放一顆球藍輪要轉幾圈 ★（CANrange 壞掉時的固定角度放球、模擬的球路也用這個值）。11/19 實車紀錄：450 RPM 放球從開始到
   * CANrange 看到球都是約 0.32 s ≈ 2.4 圈（含加速；直驅會打滑），原本設計的 0.25 圈不對，改 2.0。
   */
  public static final double blueRotationsPerBall = 2.0;

  /** 1.5 s 沒看到球 → 卡球或沒球（看計數）。11/19 從 1.0 改 1.5：藍輪 450 RPM 直驅會打滑，球到 CANrange 比較慢。 */
  public static final double releaseTimeoutSec = 1.5;

  /**
   * 轉超過這麼多圈還沒看到球也停。11/19 改成「逾時時間內轉得到的圈數」，等於只看時間：原本 1.2 × 0.25 = 0.3 圈，藍輪 450 RPM
   * 時 0.04 s 就轉完，球還沒到 CANrange 就判定沒球（實車紀錄每次放球 0.06 s 就跳卡球處理，連續兩次就停止射擊）。
   */
  public static final double blueMaxRotationsWithoutBall = releaseTimeoutSec * blueReleaseRpm / 60.0;

  /** 固定角度放球：到位容許誤差（圈）。 */
  public static final double blueFixedReleaseToleranceRot = 0.02;

  /** 手動退球（LB）時藍輪的電壓。 */
  public static final double blueManualReverseVolts = -2.0;

  // 藍輪速度閉迴路（slot 0，誤差單位：輪子 RPM，輸出 duty cycle）＋前饋 ★
  // 11/13 實車：kV 用 SysId 量的（0.1196 V/(rot/s) ÷ 60 ≈ 0.00199），kS、kP 在 AdvantageScope 調的（量測改 32 ms／平均 8 次後）
  public static final double blueVelocityKp = 0.000005;
  public static final double blueKs = 0.05; // V
  public static final double blueKv = 0.00199; // V / 輪子 RPM

  // 藍輪位置閉迴路（slot 1，誤差單位：輪子圈數）★
  public static final double bluePositionKp = 1.0; // CANrange 斷線時的固定角度放球用。原本 10:1 時 4.0；直驅時 4.0、2.0 在模擬裡都會振盪 ★ 實測

  // ---------------- 星形輪（NEO + SPARK MAX，預加速） ----------------
  /** 馬達轉幾圈星形輪轉一圈。實車 11/05：直驅（原本範例值 3）。 */
  public static final double starGearRatio = 1.0;

  public static final boolean starInverted = true; // ★ 正轉要把球往飛輪送
  public static final int starCurrentLimit = 40;

  /**
   * 射擊時星形輪的轉速（輪子 RPM）★ 要低於「NEO 空載 ÷ starGearRatio」的 85%（直驅時最多約 4800；3:1 時最多約 1600）。
   * 原本填 2500，3:1 根本轉不到，預轉永遠不會好、一顆球都放不出去。換減速比時兩個一起改。
   */
  public static final double starShootRpm = 2500.0;

  /**
   * 到速判定：±6%，維持 0.1 s。11/20 從 ±3% 放寬：星形輪轉速讀數一格約 71 RPM（2500 時就是 ±3%），常在 2357／2429 間跳，
   * 一直判不到速 → 不放球（藍輪不轉）。星形輪只負責送球，出球速度主要看飛輪。
   */
  public static final double starReadyTolerance = 0.06;

  /**
   * 放球時星形輪電流超過這個值，就當成球已經被星形輪咬到（藍輪停），跟 CANrange 看到球一樣。11/20 實車：球很快時 CANrange
   * 會漏看（藍輪沒停 → 一次出去兩顆），但星形輪咬到球時電流都有 16–25 A（沒球時 2–7 A）。
   */
  public static final double starBallCurrentAmps = 12.0;

  public static final double starReadyDebounceSec = 0.1;

  /** 互鎖：星形輪實際轉速要到目標的 90%，藍輪才能往前轉。 */
  public static final double interlockFraction = 0.90;

  // 星形輪速度閉迴路 ★
  // 11/13 實車：kV 用 SysId 量的（0.1234 V/(rot/s) ÷ 60 ≈ 0.00206；理論 12 ÷ 5676 ≈ 0.00211），kS、kP 在 AdvantageScope 調的
  public static final double starVelocityKp = 0.00005;
  public static final double starKs = 0.01; // V
  public static final double starKv = 0.00203; // V / 輪子 RPM

  /** 星形輪轉速目標的上限（超過會在儀表板跳警示）。 */
  public static final double starMaxUsableRpm =
      maxUsableSpeedFraction * neoFreeSpeedRpm / starGearRatio;

  // ---------------- 卡球處理：停藍輪，星形輪反轉 0.2 s 再正轉 ----------------
  public static final double jamReverseVolts = -6.0;
  public static final double jamReverseSec = 0.2;

  /** 正轉後多久內轉速要恢復，不然算這次處理失敗。 */
  public static final double jamRecoverTimeoutSec = 1.0;

  /** 手動退球（LB）時星形輪的電壓。 */
  public static final double starManualReverseVolts = -4.0;

  // ---------------- CANrange（計畫書：ShortRange100Hz、FOV 縮到最小 6.75°、遲滯約 1 cm） ----------------
  /** 有球／沒球的距離門檻 (m) ★ 設在「有球的距離」和「背景距離」中間。 */
  public static final double canrangeProximityThresholdMeters = 0.10;

  public static final double canrangeProximityHysteresisMeters = 0.01;
  public static final double canrangeFovRangeDeg = 6.75;
  public static final double canrangeMinSignalStrength = 2500.0;

  // ---------------- 兩顆黏在一起偵測 ----------------
  /** 一次「有球」的時間超過正常的 1.5 倍，代表兩顆黏在一起。 */
  public static final double doubleBallFactor = 1.5;

  /** 「正常」有球時間的初始猜測 (s)，之後用實際量到的值做移動平均。 */
  public static final double nominalDetectSecInitial = 0.08;
}
