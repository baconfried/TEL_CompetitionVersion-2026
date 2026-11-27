"""scan_obstacles 節點：/scan_filtered → /scan_obstacles，扣掉地圖上的點（牆、九宮格板、柱子 margin 內的點換成 NaN），
Nav2 兩個 costmap 的 obstacle_layer 只用這份標記障礙物（nav2.yaml 的 scan_mark；清除照用 /scan_filtered）。為什麼見
map_points.py。

另外扣掉車框外 self_margin（★ 0.06 m）內的點（車子自己的雜訊，原因見 map_points.SELF_MARGIN）。

參數：margin（★ 0.10 m）、self_margin（★ 0.06 m）、map_frame（map）、base_frame（base_link）。TF map → laser 用掃描的時間戳查：還查不到就先排隊，每 20 ms 再查一次，
最多等 TF_WAIT_SEC；等不到就丟掉這一圈（不發）＋WARN。每 30 s INFO 一行統計。

11/11 改：以前查不到 TF 就原樣轉送（「寧可牆邊多標一點」），但 costmap 也是等到有 TF 才把掃描放進去，原樣轉送的那幾圈
（開機 AMCL 還沒發 map → odom 時約 5 圈）牆的雜訊全部標成障礙物，起始框的車被圍住、規劃不出來（nav2_test.sh 6 次
1 次）。TF 真的一直沒有時 costmap 本來就放不進去，原樣轉送也不會讓對手被看到，所以改成等一下、等不到就丟掉。
"""

import collections
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from .map_points import DEFAULT_MARGIN, SELF_MARGIN, box_array, remove_map_points, remove_self_points, self_box_half

STATS_PERIOD_SEC = 30.0
TF_WAIT_SEC = 0.5      # 掃描最多等 TF 這麼久（從掃描的時間戳算）；比 LiDAR 一圈（0.1 s）久，比 roboRIO 斷線判斷短
RETRY_SEC = 0.02       # 排隊的掃描每 20 ms 再查一次 TF
MAX_PENDING = 10       # 排隊最多 10 圈（1 s），再多就丟最舊的


class ScanObstacles(Node):

    def __init__(self):
        super().__init__('scan_obstacles')
        self.margin = float(self.declare_parameter('margin', DEFAULT_MARGIN).value)
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.self_half = self_box_half(float(self.declare_parameter('self_margin', SELF_MARGIN).value))
        self.laser_in_base = None  # base_link → laser（固定的，查到一次就記下來）
        self.boxes = box_array()
        self.tf = Buffer()
        # TF 在自己的執行緒收
        self.listener = TransformListener(self.tf, self, spin_thread=True)
        self.pub = self.create_publisher(LaserScan, '/scan_obstacles', 10)
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, 10)
        self.pending = collections.deque()
        self.create_timer(RETRY_SEC, self.flush)
        self.create_timer(STATS_PERIOD_SEC, self.report)
        self.n = self.removed = self.self_removed = self.kept = self.dropped = self.waited = 0
        self.since = time.monotonic()
        self.get_logger().info(f'/scan_filtered → /scan_obstacles：扣掉離地圖上的東西 {self.margin:.2f} m 內的點'
                               f'（{len(self.boxes)} 個長方形）、車子自己（{self.base_frame} ±{self.self_half[0]:.2f} × '
                               f'±{self.self_half[1]:.2f} m）的點；TF 最多等 {TF_WAIT_SEC:.1f} s，等不到這圈不發')

    def on_scan(self, msg):
        self.pending.append(msg)
        while len(self.pending) > MAX_PENDING:
            self.pending.popleft()
            self.dropped += 1
        self.flush(fresh=msg)

    def flush(self, fresh=None):
        """排隊的掃描照順序查 TF。fresh：剛收到的那一圈（馬上查得到就不算「等過」）。"""
        while self.pending:
            msg = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            try:
                if self.laser_in_base is None:
                    self.laser_in_base = pose2d(self.tf.lookup_transform(self.base_frame, msg.header.frame_id, Time()))
                t = self.tf.lookup_transform(self.map_frame, msg.header.frame_id, stamp)
            except Exception as e:  # noqa: BLE001（tf2 的各種例外都一樣處理）
                age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
                if age < TF_WAIT_SEC:
                    return  # 等下一次再查（後面的掃描更新，也一定還沒有 TF）
                self.pending.popleft()
                self.dropped += 1
                self.get_logger().warning(
                    f'等了 {age:.2f} s 還查不到 TF {self.map_frame} → {msg.header.frame_id}，這圈不標障礙物：{e}',
                    throttle_duration_sec=10.0)
                continue
            self.pending.popleft()
            if msg is not fresh:
                self.waited += 1
            self.process(msg, t)

    def process(self, msg, t):
        ranges, self_removed = remove_self_points(msg.ranges, msg.angle_min, msg.angle_increment, self.laser_in_base,
                                                  self.self_half, msg.range_min)
        ranges, removed = remove_map_points(ranges, msg.angle_min, msg.angle_increment, pose2d(t), self.boxes,
                                            self.margin, msg.range_min)
        msg.ranges = [float(r) for r in ranges]
        self.pub.publish(msg)
        self.n += 1
        self.self_removed += self_removed
        self.removed += removed
        self.kept += int(sum(1 for r in ranges if math.isfinite(r) and r >= msg.range_min))

    def report(self):
        dt = time.monotonic() - self.since
        if self.n or self.dropped:
            self.get_logger().info(
                f'最近 {dt:.0f} s：{self.n / dt:.1f} Hz，每圈平均扣掉地圖上的 {self.removed / max(self.n, 1):.0f} 點、'
                f'車子自己的 {self.self_removed / max(self.n, 1):.1f} 點、留下 {self.kept / max(self.n, 1):.0f} 點；等過 TF {self.waited} 圈、等不到丟掉 {self.dropped} 圈')
        self.n = self.removed = self.self_removed = self.kept = self.dropped = self.waited = 0
        self.since = time.monotonic()


def pose2d(t):
    """TransformStamped → (x, y, yaw)。"""
    q = t.transform.rotation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return t.transform.translation.x, t.transform.translation.y, yaw


def main(args=None):
    rclpy.init(args=args)
    node = ScanObstacles()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
