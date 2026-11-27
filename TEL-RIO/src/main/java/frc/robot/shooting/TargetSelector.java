package frc.robot.shooting;

import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * 手動期間「按鍵選格」：十字鍵左右選欄、上下選排。
 *
 * <p>手動期間（第 61 秒起）TEL 洞的燈已經熄了（只亮 60 秒），射 TEL 洞不再有 4 分，所以預設選不到 TEL 洞。 測試時在 NT 打開
 * /SmartDashboard/Teleop/AllowTel（11/21 加），上排再按十字鍵上就會選到 TEL 洞。
 */
public class TargetSelector {
  private final BooleanSupplier allowTel;
  private GridColumn column = GridColumn.CENTER;
  private GridRow row = GridRow.MIDDLE;

  public TargetSelector(boolean allowTel) {
    this(() -> allowTel);
  }

  public TargetSelector(BooleanSupplier allowTel) {
    this.allowTel = allowTel;
  }

  public void moveLeft() {
    column = column.toLeft();
  }

  public void moveRight() {
    column = column.toRight();
  }

  public void moveUp() {
    row = row.up(allowTel.getAsBoolean());
  }

  public void moveDown() {
    row = row.down();
  }

  public void select(ShotTarget target) {
    column = target.column;
    row = target.row == GridRow.TEL && !allowTel.getAsBoolean() ? GridRow.TOP : target.row;
  }

  public ShotTarget getTarget() {
    // 選到 TEL 洞之後把開關關掉：回到上排，避免比賽中還停在 TEL
    if (row == GridRow.TEL && !allowTel.getAsBoolean()) {
      row = GridRow.TOP;
    }
    return ShotTarget.of(column, row);
  }

  public void log() {
    ShotTarget target = getTarget();
    Logger.recordOutput("Teleop/SelectedTarget", target);
    Logger.recordOutput("Teleop/SelectedTargetLabel", target.label());
  }
}
