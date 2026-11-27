package frc.robot.subsystems.perception;

/**
 * 和兩片 Orange Pi 之間的 NetworkTables 規範（計畫書「NetworkTables 傳輸規範」）。Pi 端照這裡的格式送，詳細說明在
 * ORANGE_PI_NT.md。
 *
 * <ul>
 *   <li>兩片 Pi：定位避障 Pi（LiDAR、AMCL、Nav2、對手追蹤）和視覺 Pi（LED、YOLO），各自直接連 roboRIO，各有自己的 heartbeat。
 *   <li>有線、固定 IP，roboRIO 當 NT server。
 *   <li>時間一律是 NT server 時間（秒）：Pi 用 getServerTimeOffset() 換算；在 roboRIO 上就等於 FPGA 時間，可以直接給
 *       addVisionMeasurement。
 *   <li>Pi 發布後呼叫 flush()（NT4 預設每 100 ms 才送一次）；roboRIO 訂閱用 sendAll＋readQueue()，每一筆都收到。
 *   <li>場地座標：原點在作業區靠操作區的右手邊角落，+x 朝九宮格板，+y 朝左，車頭角 0 = 朝九宮格板（Pi 的地圖要用同一個座標系）。
 * </ul>
 */
public final class PerceptionConstants {
  private PerceptionConstants() {}

  // ---------------- 定位避障 Pi → roboRIO ----------------
  /** int：定位避障 Pi 每次加一的計數。10 Hz。（名字沿用只有一片 Pi 的時候） */
  public static final String heartbeatTopic = "/pi/heartbeat";

  /** double[7]：x, y, θ, σx, σy, σθ, 擷取時間。10 Hz。 */
  public static final String lidarPoseTopic = "/pi/lidar/pose";

  /** double[5]：vx, vy, ω（車身座標）, 時間, 目標點編號。20 Hz。 */
  public static final String navCmdVelTopic = "/pi/nav/cmd_vel";

  /** double[2]：目標點編號, 狀態（0 待命、1 導航中、2 到達、3 失敗）。有變化時送。 */
  public static final String navStatusTopic = "/pi/nav/status";

  /** double[1 + 6n]：擷取時間, 然後每台對手 id, x, y, vx, vy, moving(0/1)。10 Hz。 */
  public static final String opponentsTopic = "/pi/opponents";

  // ---------------- 視覺 Pi → roboRIO ----------------
  /** int：視覺 Pi 每次加一的計數。10 Hz。 */
  public static final String visionHeartbeatTopic = "/pi/vision/heartbeat";

  /** int：指定格 0 = 左欄、1 = 中欄、2 = 右欄，−1 = 不確定。有變化時送。 */
  public static final String designatedTopic = "/pi/vision/designated";

  /** double[3]：目標編號, 偏角 rad（往左為正）, 擷取時間。30 Hz。 */
  public static final String aimTopic = "/pi/vision/aim";

  // ---------------- roboRIO → 定位避障 Pi ----------------
  /** double[7]：x, y, θ（純里程計＋陀螺儀，開機後從不重設）, vx, vy, ω（車身座標）, 時間。100 Hz。 */
  public static final String odomTopic = "/rio/odom";

  /** double[3]：pitch, roll（rad）, 時間。50 Hz。 */
  public static final String imuTopic = "/rio/imu";

  /** double[4]：目標點編號, x, y, θ；只送 double[1]（編號）代表取消。 */
  public static final String navGoalTopic = "/rio/nav/goal";

  /** double[4]：x, y, θ, 時間。roboRIO 重設位姿（開賽設成起點）時送一次，Pi 可以用來重設 AMCL 的初始位姿。 */
  public static final String initialPoseTopic = "/rio/initial_pose";

  // ---------------- roboRIO → 視覺 Pi ----------------
  /** int：目前瞄準的目標編號（−1 = 沒有），YOLO 只量這一格。 */
  public static final String aimTargetTopic = "/rio/aim/target";

  /** double[4]：x, y, θ（融合後的位姿）, 時間。50 Hz。視覺 Pi 用影像擷取時間內插，投影 LED 的 ROI。 */
  public static final String fusedPoseTopic = "/rio/pose";

  // ---------------- roboRIO → 兩片 Pi ----------------
  /** string[3]：半場（FIRST／SECOND）、階段（DISABLED／IDLE／DRIVE／AIM／SHOOT／DONE）、目前目標名稱。 */
  public static final String phaseTopic = "/rio/phase";

  // ---------------- 判斷門檻 ----------------
  /** heartbeat 超過這麼久沒變，就當那一片 Pi 離線（兩片各自判斷）。 */
  public static final double heartbeatTimeoutSec = 0.5;

  /** 對手資料超過這麼久沒更新就不用。 */
  public static final double opponentsMaxAgeSec = 0.5;

  /** Nav2 狀態碼。 */
  public static final int navStatusIdle = 0;

  public static final int navStatusNavigating = 1;
  public static final int navStatusArrived = 2;
  public static final int navStatusFailed = 3;
}
