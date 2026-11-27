package frc.robot.auto;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardCopyOption;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * 進度存在檔案裡：實車是 /home/lvuser/tel_progress.txt，電腦模擬時在專案的 build/ 資料夾。先寫暫存檔再改名，寫到一半斷電也不會壞掉。
 */
public class ProgressIOFile implements ProgressIO {
  private final Path path;
  private final Path tempPath;
  private final ExecutorService writer =
      Executors.newSingleThreadExecutor(
          r -> {
            Thread t = new Thread(r, "ProgressWriter");
            t.setDaemon(true);
            return t;
          });
  private volatile String content = null;

  public ProgressIOFile(Path path) {
    this.path = path;
    this.tempPath = path.resolveSibling(path.getFileName() + ".tmp");
    try {
      if (Files.exists(path)) {
        content = Files.readString(path, StandardCharsets.UTF_8);
      }
    } catch (IOException e) {
      content = null;
    }
  }

  @Override
  public void updateInputs(ProgressIOInputs inputs) {
    String c = content;
    inputs.available = c != null && !c.isBlank();
    inputs.content = c == null ? "" : c;
  }

  @Override
  public void save(String newContent) {
    content = newContent;
    writer.submit(
        () -> {
          try {
            Path dir = path.toAbsolutePath().getParent();
            if (dir != null) {
              Files.createDirectories(dir);
            }
            Files.writeString(tempPath, newContent, StandardCharsets.UTF_8);
            Files.move(
                tempPath, path, StandardCopyOption.REPLACE_EXISTING, StandardCopyOption.ATOMIC_MOVE);
          } catch (IOException | UnsupportedOperationException e) {
            try {
              Files.writeString(path, newContent, StandardCharsets.UTF_8);
            } catch (IOException ignored) {
              // 寫不進去就算了，不影響比賽
            }
          }
        });
  }
}
