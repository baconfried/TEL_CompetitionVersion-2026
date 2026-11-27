package frc.robot.shooting;

/** 12 個射擊目標：9 個九宮格洞（40 cm）＋3 個 TEL 洞（20 cm）。 */
public enum ShotTarget {
  LEFT_BOTTOM(GridColumn.LEFT, GridRow.BOTTOM),
  LEFT_MIDDLE(GridColumn.LEFT, GridRow.MIDDLE),
  LEFT_TOP(GridColumn.LEFT, GridRow.TOP),
  LEFT_TEL(GridColumn.LEFT, GridRow.TEL),
  CENTER_BOTTOM(GridColumn.CENTER, GridRow.BOTTOM),
  CENTER_MIDDLE(GridColumn.CENTER, GridRow.MIDDLE),
  CENTER_TOP(GridColumn.CENTER, GridRow.TOP),
  CENTER_TEL(GridColumn.CENTER, GridRow.TEL),
  RIGHT_BOTTOM(GridColumn.RIGHT, GridRow.BOTTOM),
  RIGHT_MIDDLE(GridColumn.RIGHT, GridRow.MIDDLE),
  RIGHT_TOP(GridColumn.RIGHT, GridRow.TOP),
  RIGHT_TEL(GridColumn.RIGHT, GridRow.TEL);

  public final GridColumn column;
  public final GridRow row;

  ShotTarget(GridColumn column, GridRow row) {
    this.column = column;
    this.row = row;
  }

  public static ShotTarget of(GridColumn column, GridRow row) {
    for (ShotTarget target : values()) {
      if (target.column == column && target.row == row) {
        return target;
      }
    }
    throw new IllegalArgumentException("No target for " + column + " " + row);
  }

  public boolean isTel() {
    return row == GridRow.TEL;
  }

  /** 儀表板顯示用，例如「左欄-上排」。 */
  public String label() {
    return column.label + "-" + row.label;
  }
}
