package frc.robot.auto;

import frc.robot.MatchSettings.Half;
import frc.robot.shooting.GridColumn;
import frc.robot.shooting.ShotBook;
import frc.robot.shooting.ShotTarget;
import java.util.HashMap;
import java.util.Map;
import java.util.Optional;

/** 進度存檔的格式（純文字，一行一個 key=value，用記事本也看得懂）。 */
public final class MatchProgress {
  private MatchProgress() {}

  /** 讀回來的進度。 */
  public record Saved(Half half, int remaining, int[] shots, GridColumn designated, long sequence) {
    public int totalShots() {
      int sum = 0;
      for (int s : shots) sum += s;
      return sum;
    }

    public int telShots() {
      int sum = 0;
      for (ShotTarget t : ShotTarget.values()) {
        if (t.isTel()) sum += shots[t.ordinal()];
      }
      return sum;
    }

    /** 儀表板顯示用。 */
    public String summary() {
      return String.format(
          "%s：已射 %d 顆（TEL %d），剩 %d 顆；指定格 %s（存檔 #%d）",
          half.label,
          totalShots(),
          telShots(),
          remaining,
          designated == null ? "不知道" : designated.label,
          sequence);
    }
  }

  public static String serialize(ShotBook book, GridColumn designated, long sequence) {
    StringBuilder sb = new StringBuilder();
    sb.append("version=1\n");
    sb.append("half=").append(book.getHalf().name()).append('\n');
    sb.append("remaining=").append(book.getRemainingBalls()).append('\n');
    int[] shots = book.getShotsArray();
    sb.append("shots=");
    for (int i = 0; i < shots.length; i++) {
      if (i > 0) sb.append(',');
      sb.append(shots[i]);
    }
    sb.append('\n');
    sb.append("designated=").append(designated == null ? "NONE" : designated.name()).append('\n');
    sb.append("sequence=").append(sequence).append('\n');
    return sb.toString();
  }

  public static Optional<Saved> parse(String content) {
    if (content == null || content.isBlank()) {
      return Optional.empty();
    }
    try {
      Map<String, String> kv = new HashMap<>();
      for (String line : content.split("\\R")) {
        int eq = line.indexOf('=');
        if (eq > 0) {
          kv.put(line.substring(0, eq).trim(), line.substring(eq + 1).trim());
        }
      }
      Half half = Half.valueOf(kv.get("half"));
      int remaining = Integer.parseInt(kv.get("remaining"));
      String[] parts = kv.get("shots").split(",");
      int[] shots = new int[ShotTarget.values().length];
      if (parts.length != shots.length) {
        return Optional.empty();
      }
      for (int i = 0; i < shots.length; i++) {
        shots[i] = Integer.parseInt(parts[i].trim());
      }
      String d = kv.getOrDefault("designated", "NONE");
      GridColumn designated = d.equals("NONE") ? null : GridColumn.valueOf(d);
      long sequence = Long.parseLong(kv.getOrDefault("sequence", "0"));
      return Optional.of(new Saved(half, remaining, shots, designated, sequence));
    } catch (RuntimeException e) {
      return Optional.empty();
    }
  }
}
