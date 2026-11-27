package frc.robot.shooting;

import frc.robot.FieldConstants;

/** 九宮格的三欄（從操作區看過去的左、中、右）。 */
public enum GridColumn {
  LEFT("左欄", 1),
  CENTER("中欄", 0),
  RIGHT("右欄", -1);

  /** 儀表板上顯示的名字。 */
  public final String label;

  /** 相對中線的方向：左欄 +1（+y）、右欄 -1。 */
  private final int side;

  GridColumn(String label, int side) {
    this.label = label;
    this.side = side;
  }

  /** 這一欄中心相對場地中線的 y 偏移 (m)。 */
  public double yOffsetMeters() {
    return side * FieldConstants.columnSpacing;
  }

  /** 往右移一欄（到最右邊就停住）。 */
  public GridColumn toRight() {
    return this == LEFT ? CENTER : RIGHT;
  }

  /** 往左移一欄（到最左邊就停住）。 */
  public GridColumn toLeft() {
    return this == RIGHT ? CENTER : LEFT;
  }
}
