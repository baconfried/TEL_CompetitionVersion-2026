package frc.robot.sim;

import java.io.IOException;
import java.nio.file.Path;
import java.util.Map;
import org.littletonrobotics.junction.LogTable;

/**
 * 對接測試（-PrealPi）多記的：{@link PiLinkRecorder}（接真的視覺 Pi，-Pwhich=vision，預設）、{@link NavLinkRecorder}（接真的定位避障
 * Pi，-Pwhich=nav，11/12 加的）。{@link SimRecorder} 每個迴圈呼叫 sample，最後呼叫 write。
 */
interface LinkRecorder {
  /** 每個迴圈之後。tSec = 自動開始後的秒數；autoPhase = 這個迴圈送出的 /rio/phase 階段。 */
  void sample(LogTable log, String mode, double tSec, String autoPhase);

  /** 判斷、寫 csv，把數字加進 m（piLink.ng = NG 的數量：MatchSimulation 照它印 PASS／FAIL）。回傳 phaseN.md 要插的段落。 */
  String write(Path dir, String prefix, Map<String, String> m, SimRecorder rec) throws IOException;
}
