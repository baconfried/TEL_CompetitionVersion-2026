package frc.robot.auto;

import frc.robot.shooting.ShotTarget;

/**
 * 目前在做什麼（DRIVE、AIM、SHOOT…），送給兩片 Orange Pi 的 /rio/phase：Pi 依這個開關運算（Nav2 只在 DRIVE 送指令、YOLO 在 AIM 和 SHOOT 跑）。
 *
 * <p>正在跑的指令每個迴圈呼叫 {@link #report}；RobotContainer 在迴圈最後 {@link #consume} 取出並送出。這個迴圈沒有指令回報就是
 * IDLE。
 */
public class PhaseReporter {
  public enum Phase {
    IDLE,
    DRIVE,
    AIM,
    SHOOT,
    DONE
  }

  public record Snapshot(Phase phase, ShotTarget target) {}

  private Phase phase = Phase.IDLE;
  private ShotTarget target = null;
  private boolean reported = false;

  /** 正在跑的指令每個迴圈呼叫（目標可以是 null）。 */
  public void report(Phase phase, ShotTarget target) {
    this.phase = phase;
    this.target = target;
    reported = true;
  }

  /** 取出這個迴圈的階段，並重設成「沒人回報」。 */
  public Snapshot consume() {
    Snapshot s = reported ? new Snapshot(phase, target) : new Snapshot(Phase.IDLE, null);
    reported = false;
    return s;
  }
}
