package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.shooting.GridColumn;
import frc.robot.shooting.ShotTarget;

/**
 * 2026 TEL 場地尺寸（依計畫書「場地與目標」「射擊幾何」兩節）。標 ★ 的數值到駁二現場要實量。
 *
 * <p>座標系：原點在作業區「靠操作區、右手邊」的角落；+x 朝九宮格板，+y 朝左（操作手面向九宮格板時的左邊）。 車頭角 0° 代表車頭朝九宮格板。
 */
public final class FieldConstants {
  private FieldConstants() {}

  /** 作業區深度（x 方向）：5 m。 */
  public static final double workAreaDepth = 5.0;

  /** 作業區寬度（y 方向）：4 m，左右兩側是 50 cm 高的木板。 */
  public static final double workAreaWidth = 4.0;

  /** 紅色邊界（作業區靠九宮格那一側）的 x。越過會被判黃牌。 */
  public static final double redLineX = workAreaDepth;

  /** 九宮格板的 x：離作業區邊界約 250 cm ★ */
  public static final double boardX = redLineX + 2.50;

  /** 場地中線的 y。 */
  public static final double fieldCenterY = workAreaWidth / 2.0;

  /** 三欄中心相距約 90 cm（由規則圖推算）★ */
  public static final double columnSpacing = 0.90;

  /**
   * 射擊點的車中心在紅線後 55 cm（50 cm 的車轉 31° 角落會往前凸約 9 cm）。2026/11/17 從 45 cm 改成 55 cm：不用 LiDAR 時只靠
   * 里程計，模擬裡起點車頭偏 1°、起點偏 3 cm、輪徑大 2% 疊在一起，45 cm 時車框前緣到 5.001 m（下半場 5.014 m）越線，55 cm 是
   * 4.898／4.911 m。射擊距離變成中欄 3.05、側欄 3.18、下半場對面那欄約 3.54 m，仰角表要在這些距離實射校正。
   */
  public static final double shootingSetback = 0.55;

  /**
   * 九宮格板跟地面的夾角：往後仰，越高的洞越後面（TEL 洞比底邊後退約 0.25 m）★ 到駁二實量；跟 TEL-PI 的 led_detector.yaml 的
   * board_tilt_deg 是同一個值，改了兩邊一起改。
   */
  public static final double boardTiltDeg = 85.0;

  /** 某一欄在九宮格板上的位置（水平面，板子底邊那條線）。仰角表的「距離」量到這裡。 */
  public static Translation2d columnTarget(GridColumn column) {
    return new Translation2d(boardX, fieldCenterY + column.yOffsetMeters());
  }

  /**
   * 某個洞中心的水平位置：板子往後仰，洞比底邊後退「洞高 ÷ tan(傾斜角)」。車頭角和相機的預期方位瞄這裡（跟 TEL-PI 的 aim_select.py
   * 一樣）。只瞄底邊的話，上半場中間射擊點打側欄 TEL 會偏約 1.3°（7.6 cm，容許 ±6.1 cm），下半場打對面那欄 TEL 偏約 2°。
   */
  public static Translation2d holeTarget(ShotTarget target) {
    double setback = target.row.holeHeightMeters / Math.tan(Math.toRadians(boardTiltDeg));
    return columnTarget(target.column).plus(new Translation2d(setback, 0.0));
  }

  /** 上半場射擊點：中間點，左右兩欄在 ±16°、3.18 m（正前方中欄 3.05 m）。 */
  public static final Pose2d centerShootingPose =
      new Pose2d(redLineX - shootingSetback, fieldCenterY, Rotation2d.kZero);

  /** 下半場射擊點：站我方那一欄正前方（離中線 0.9 m），對面那欄變成 30.5°、3.54 m。 */
  public static Pose2d sideShootingPose(GridColumn ownColumn) {
    return new Pose2d(
        redLineX - shootingSetback, fieldCenterY + ownColumn.yOffsetMeters(), Rotation2d.kZero);
  }

  /** 備用射擊點相對我方射擊點：往後（離紅線更遠）★ */
  public static final double backupSetbackMeters = 0.8;

  /** 備用射擊點相對我方射擊點：往外側（靠我方的牆）★ */
  public static final double backupOutwardMeters = 0.6;

  /**
   * 下半場備用射擊點：我方射擊點被對手佔住時用 ★ 離佔住射擊點的對手中心約 1 m（對手避障的安全距離約 0.9 m）。到現場確認不會撞牆；
   * 離板子 3.8–4.6 m，仰角表要在這些距離也實射校正，不然會用表上最遠那一點（3.46 m）的值。
   */
  public static Pose2d sideBackupShootingPose(GridColumn ownColumn) {
    double outward = Math.signum(ownColumn.yOffsetMeters()) * backupOutwardMeters;
    return new Pose2d(
        redLineX - shootingSetback - backupSetbackMeters,
        fieldCenterY + ownColumn.yOffsetMeters() + outward,
        Rotation2d.kZero);
  }

  /**
   * 右側起始框裡的車中心（起點角度要擺準：偏 1°，3.5 m 外就偏約 6 cm）。2026/11/19 改成實際起始框：車中心離後牆 0.95 m、離右邊界
   * 0.45 m（原本 0.30／0.30）。路徑只看「從起點走多少」，車擺的位置跟這裡不一樣，終點就整個跟著移（11/18 實測擺在這裡、程式還是
   * 0.30／0.30，照里程計會多走 65 cm 越過紅線）。TEL-NAV 的 field_spec.py／amcl.yaml 還是 0.30／0.30（不用 LiDAR 時用不到）。
   */
  public static final Pose2d rightStartPose = new Pose2d(0.95, 0.45, Rotation2d.kZero);

  /** 左側起始框裡的車中心：跟右側對稱，離左邊界 0.45 m。 */
  public static final Pose2d leftStartPose =
      new Pose2d(0.95, workAreaWidth - 0.45, Rotation2d.kZero);
}
