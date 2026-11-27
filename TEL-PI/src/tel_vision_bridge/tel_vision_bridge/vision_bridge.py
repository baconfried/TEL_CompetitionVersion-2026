"""vision_bridge：roboRIO 的 NetworkTables（pyntcore）↔ 這片 Pi 上的 ROS 2。

NT（格式見 TEL-RIO/ORANGE_PI_NT.md）           ROS（只在這片 Pi 上，ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST）
  送 /pi/vision/heartbeat   10 Hz 每次加一
  送 /pi/vision/designated  ← /tel/vision/designated   std_msgs/Int8：led_detector 的投票結果（−1、0、1、2）
  送 /pi/vision/aim         ← /tel/vision/aim          geometry_msgs/PointStamped：yolo_aim 的偏角
  收 /rio/phase             → /tel/phase               std_msgs/String：階段（DISABLED、IDLE、DRIVE、AIM、SHOOT、DONE）
                            → /tel/match_id            std_msgs/Int32：每場開始加一（0 = 開機後還沒開始過）
  收 /rio/aim/target        → /tel/aim_target          std_msgs/Int32：目前瞄準的目標編號（−1 = 沒有）
  收 /rio/pose              → /tel/rio_pose            geometry_msgs/PoseStamped：融合位姿，時間換成 ROS 時間，frame_id = map
                              /tel/server_time_offset  std_msgs/Float64，1 Hz：NT server 時間 − ROS 時間（秒），rosbag 對齊用
                              /tel/nt_connected        std_msgs/Bool，1 Hz
                              /tel/server_time_resync  std_msgs/String（JSON），1 Hz：重新對時的狀態（nt_time.py 的
                                                       ServerTimeResync.status：累積修正 ms、ppm、上次量到幾秒前…）

/tel/phase、/tel/match_id、/tel/aim_target 是 latched（TRANSIENT_LOCAL）：晚開的節點也拿得到目前的值，
訂閱的 QoS 也要設 TRANSIENT_LOCAL 才收得到。

時間：pyntcore 只在連上時對時一次，所以每 30 s 另開一個短暫的 NT client（tel-vision-sync）重新量時差，用最近 3 次的
中位數、每秒最多改 1 ms（nt_time.py 的 ServerTimeResync，主 client 不用斷線）。/pi/vision/aim 的擷取時間、/tel/rio_pose
的時間戳、/tel/server_time_offset 都用修正後的。log「NT 重新對時：累積修正 … ms（連上 … s，約 … ppm）」10 分鐘印一次；
量到的跳太多（不採用）、量不到時用 WARN。

給第 3、4 部分的約定：
  /tel/vision/designated：led_detector 投票結果改變時送一次；/tel/match_id 變了（每場開始）先送 −1、投票重來。
    vision_bridge 只在「比賽中」（每場開始到 DISABLED／DONE）轉送；開機、每場開始和每場結束時自己送 −1（結束也送：
    roboRIO 重開、Pi 重連時 ntcore 會把最後送的值再送一次，不送 −1 的話下一場開始前 roboRIO 讀到的是上一場的結果）。
  /tel/vision/aim：header.stamp = 影像的時間戳（拍照的時間，不是算完的時間），point.x = 目標編號（欄 × 4 ＋ 排），
    point.y = 偏角：相對相機朝向的水平方位角（rad，往左為正；相機沒仰時 = atan((cx − u) / fx)，見 tel_vision 的
    aim_select.py），point.z = 信心分數（yolo_aim 放框的分數）。只量 /tel/aim_target 那一格。vision_bridge 換成
    NT server 時間後送出（sendAll、每筆 flush）；時間戳超過 0.5 s 前的不送。
"""

import json
import math
import time

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, Float64, Int8, Int32, String

from .match_state import MatchTracker
from .nt_link import VisionNtLink

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

# 影像時間戳的合理範圍（現在的 ROS 時間 − header.stamp，秒）：太舊、或時間戳沒填（0）的偏角不送
MAX_AIM_AGE_SEC = 0.5
MIN_AIM_AGE_SEC = -0.05


class VisionBridge(Node):

    def __init__(self):
        super().__init__('vision_bridge')
        self.server = self.declare_parameter('nt_server', '10.69.98.2').value
        self.nt = VisionNtLink(self.server)
        self.match = MatchTracker()
        self._aim_target = None
        self._was_connected = False

        self.phase_pub = self.create_publisher(String, '/tel/phase', LATCHED)
        self.match_pub = self.create_publisher(Int32, '/tel/match_id', LATCHED)
        self.aim_target_pub = self.create_publisher(Int32, '/tel/aim_target', LATCHED)
        self.pose_pub = self.create_publisher(PoseStamped, '/tel/rio_pose', 50)
        self.offset_pub = self.create_publisher(Float64, '/tel/server_time_offset', 10)
        self.connected_pub = self.create_publisher(Bool, '/tel/nt_connected', 10)
        self.resync_pub = self.create_publisher(String, '/tel/server_time_resync', 10)
        self.create_subscription(Int8, '/tel/vision/designated', self.on_designated, 10)
        self.create_subscription(PointStamped, '/tel/vision/aim', self.on_aim, 30)
        self.match_pub.publish(Int32(data=0))
        self.aim_target_pub.publish(Int32(data=-1))

        self.create_timer(0.1, self.nt.send_heartbeat)
        self.create_timer(0.02, self.poll_nt)
        self.create_timer(1.0, self.publish_status)
        self.create_timer(0.1, self.poll_resync)
        self.get_logger().info(f'連 roboRIO：NT server {self.server}，client 名稱 tel-vision')

    def close(self):
        self.nt.close()

    # ---------------- roboRIO → ROS ----------------
    def poll_nt(self):
        for value in self.nt.read_phases():
            self.on_phase(value)
        for target in self.nt.read_aim_targets():
            if target != self._aim_target:
                self._aim_target = target
                self.aim_target_pub.publish(Int32(data=target))
        poses = self.nt.read_poses()
        if poses:
            self.publish_poses(poses)

    def on_phase(self, value):
        old_phase = self.match.phase
        was_in_match = self.match.in_match
        if self.match.update(value):
            # 先送 −1 再發 /tel/match_id：led_detector 重來之後送的結果一定排在 −1 後面
            self.nt.send_designated(-1)
            self.match_pub.publish(Int32(data=self.match.match_id))
            self.get_logger().info(
                f'第 {self.match.match_id} 場開始（{self.match.half}）：指定格先送 -1，LED 重新判斷')
        elif was_in_match and not self.match.in_match and self.nt.send_designated(-1) is not None:
            # 一場結束（DISABLED、DONE、換半場）也送 −1：roboRIO 重開、Pi 重連時，ntcore 會把最後送的值再送一次，
            # 不然下一場開始前 roboRIO 讀到的是這一場的結果（10/31 對接測試看到，會被當成猜測存進進度存檔）
            self.get_logger().info('這一場結束：指定格送 -1（下一場開始前不留這一場的結果）')
        if self.match.phase != old_phase:
            self.phase_pub.publish(String(data=self.match.phase))
            self.get_logger().info(f'階段：{self.match.half} {self.match.phase} {self.match.target}'.rstrip())

    def publish_poses(self, poses):
        srv_now = self.nt.clock.server_now()
        ros_now_ns = self.get_clock().now().nanoseconds
        if srv_now is None:
            self.get_logger().warning('還沒跟 roboRIO 對好時，/rio/pose 先不轉', throttle_duration_sec=5.0)
            return
        for x, y, theta, t in poses:
            msg = PoseStamped()
            # ROS 時間戳 = 現在的 ROS 時間 − 這筆資料多舊（NT server 現在 − 陣列裡的時間）
            msg.header.stamp = Time(nanoseconds=ros_now_ns - int((srv_now - t) * 1e9)).to_msg()
            msg.header.frame_id = 'map'
            msg.pose.position.x = x
            msg.pose.position.y = y
            msg.pose.orientation.z = math.sin(theta / 2.0)
            msg.pose.orientation.w = math.cos(theta / 2.0)
            self.pose_pub.publish(msg)

    def publish_status(self):
        connected = self.nt.connected()
        if connected != self._was_connected:
            self._was_connected = connected
            if connected:
                self.get_logger().info('連上 roboRIO')
            else:
                self.get_logger().warning('跟 roboRIO 斷線（ntcore 會自己重連）')
        elif not connected:
            self.get_logger().warning(f'還沒連上 roboRIO（{self.server}）', throttle_duration_sec=10.0)
        self.connected_pub.publish(Bool(data=connected))
        offset = self.nt.clock.server_minus(self.get_clock().now().nanoseconds / 1e9)
        if offset is not None:
            self.offset_pub.publish(Float64(data=offset))
        status = self.nt.resync_status(time.monotonic())
        if status is not None:
            self.resync_pub.publish(String(data=json.dumps(status)))

    def poll_resync(self):
        result = self.nt.poll_resync(time.monotonic())
        if result is None:
            return
        if result['reason'] == 'jump':
            self.get_logger().warning(
                f'NT 重新對時：這次量到差 {result["step_us"] / 1000:+.1f} ms，跟前幾次差太多，不採用')
        elif result['reason'] == 'timeout':
            self.get_logger().warning('NT 重新對時：tel-vision-sync 5 s 沒對好時，下次再試', throttle_duration_sec=600.0)
        else:
            st = self.nt.resync_status(time.monotonic())
            ppm = f'，約 {st["ppm"]:+.1f} ppm' if st['ppm'] is not None else ''
            self.get_logger().info(f'NT 重新對時：累積修正 {st["correction_ms"]:+.1f} ms（連上 {st["since_s"]:.0f} s{ppm}）',
                                   throttle_duration_sec=600.0)

    # ---------------- ROS → roboRIO ----------------
    def on_designated(self, msg):
        if not self.match.in_match:
            self.get_logger().info(f'不在比賽中，指定格 {msg.data} 不轉送', throttle_duration_sec=5.0)
            return
        sent = self.nt.send_designated(msg.data)
        if sent is not None:
            self.get_logger().info(f'指定格 → {sent}')

    def on_aim(self, msg):
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        if not MIN_AIM_AGE_SEC <= age <= MAX_AIM_AGE_SEC:
            self.get_logger().warning(f'偏角的時間戳不對（{age:.3f} s 前），不送', throttle_duration_sec=5.0)
            return
        if not self.nt.send_aim(int(round(msg.point.x)), msg.point.y, age):
            self.get_logger().warning(
                '偏角沒送出：還沒跟 roboRIO 對好時，或目標編號不在 0–11', throttle_duration_sec=5.0)


def main(args=None):
    rclpy.init(args=args)
    node = VisionBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
