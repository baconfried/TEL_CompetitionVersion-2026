package frc.robot.shooting;

/** 九宮格的三排與上方的 TEL 洞。洞中心高度由規則第 13 頁的尺寸推算（計畫書「射擊幾何」）。 */
public enum GridRow {
  BOTTOM("下排", 1.20),
  MIDDLE("中排", 1.80),
  TOP("上排", 2.40),
  /** 上方 20 cm 的 TEL 指定得分格；只有開賽後 60 秒亮燈期間每顆 4 分。 */
  TEL("TEL洞", 2.90);

  public final String label;

  /** 洞中心離地高度 (m)。 */
  public final double holeHeightMeters;

  GridRow(String label, double holeHeightMeters) {
    this.label = label;
    this.holeHeightMeters = holeHeightMeters;
  }

  /** 往上一排；allowTel = false 時最高停在上排。 */
  public GridRow up(boolean allowTel) {
    return switch (this) {
      case BOTTOM -> MIDDLE;
      case MIDDLE -> TOP;
      case TOP, TEL -> allowTel ? TEL : TOP;
    };
  }

  /** 往下一排（最低停在下排）。 */
  public GridRow down() {
    return switch (this) {
      case TEL -> TOP;
      case TOP -> MIDDLE;
      case MIDDLE, BOTTOM -> BOTTOM;
    };
  }
}
