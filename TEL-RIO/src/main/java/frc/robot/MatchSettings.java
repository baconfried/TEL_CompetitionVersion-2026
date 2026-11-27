package frc.robot;

import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.shooting.GridColumn;
import frc.robot.shooting.ShotTarget;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/** 賽前在儀表板選的比賽設定：上／下半場、左右側（SmartDashboard/Match/...）。 */
public class MatchSettings {
  /** 上半場（排名賽）或下半場（淘汰賽）。 */
  public enum Half {
    FIRST("上半場", 27, 3, 3),
    SECOND("下半場", 18, 2, 2);

    public final String label;

    /** 儲球道一次裝入的球數。 */
    public final int initialBalls;

    /** 九宮格每格最多算幾顆。 */
    public final int maxBallsPerCell;

    /** 指定得分格（TEL 洞）最多算幾顆。 */
    public final int maxTelBalls;

    Half(String label, int initialBalls, int maxBallsPerCell, int maxTelBalls) {
      this.label = label;
      this.initialBalls = initialBalls;
      this.maxBallsPerCell = maxBallsPerCell;
      this.maxTelBalls = maxTelBalls;
    }

    /** 某個目標最多算幾顆。 */
    public int maxBalls(ShotTarget target) {
      return target.isTel() ? maxTelBalls : maxBallsPerCell;
    }
  }

  /** 我方在左側或右側（上半場是起始框；下半場是猜拳決定的那一側）。 */
  public enum Side {
    LEFT,
    RIGHT
  }

  private final LoggedDashboardChooser<Half> halfChooser =
      new LoggedDashboardChooser<>("Match/Half");
  private final LoggedDashboardChooser<Side> sideChooser =
      new LoggedDashboardChooser<>("Match/Side");

  public MatchSettings() {
    halfChooser.addDefaultOption("上半場（27 顆，站中間點）", Half.FIRST);
    halfChooser.addOption("下半場（18 顆，站我方那一欄）", Half.SECOND);
    sideChooser.addDefaultOption("左側", Side.LEFT);
    sideChooser.addOption("右側", Side.RIGHT);
  }

  public Half getHalf() {
    Half half = halfChooser.get();
    return half == null ? Half.FIRST : half;
  }

  public Side getSide() {
    Side side = sideChooser.get();
    return side == null ? Side.LEFT : side;
  }

  /** 下半場我方那一欄。 */
  public GridColumn getOwnColumn() {
    return getSide() == Side.LEFT ? GridColumn.LEFT : GridColumn.RIGHT;
  }

  /** 目前設定下的射擊點：上半場中間點，下半場我方那一欄正前方。 */
  public Pose2d getShootingPose() {
    return getHalf() == Half.FIRST
        ? FieldConstants.centerShootingPose
        : FieldConstants.sideShootingPose(getOwnColumn());
  }

  /** 備用射擊點（下半場射擊點被對手佔住時；上半場不會用到，回傳中間點）。 */
  public Pose2d getBackupShootingPose() {
    return getHalf() == Half.FIRST
        ? FieldConstants.centerShootingPose
        : FieldConstants.sideBackupShootingPose(getOwnColumn());
  }

  /** 起始框裡的起點。 */
  public Pose2d getStartPose() {
    return getSide() == Side.LEFT ? FieldConstants.leftStartPose : FieldConstants.rightStartPose;
  }
}
