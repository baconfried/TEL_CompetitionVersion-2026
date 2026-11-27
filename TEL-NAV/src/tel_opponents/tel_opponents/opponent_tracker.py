"""opponent_tracker 節點（第 5 部分）：/scan_filtered → 對手偵測（detection.py）＋追蹤（tracker.py）→ /tel/opponents。

  訂閱 /scan_filtered        sensor_msgs/LaserScan（時間戳是一圈中間，車身已經濾掉；第 3 部分）
       /tel/half、/tel/match_id   nav_bridge 轉的 /rio/phase（latched）：只在 halves（預設 SECOND）時追蹤；換半場、新的一場
                                   重新開始（編號從 1）
  發   /tel/opponents        std_msgs/Float64MultiArray：[這一圈掃描的時間戳（ROS 時間，秒）, 每台 id, x, y, vx, vy, moving]
                             （map，m、m/s；格式見 tel_nav_bridge/nav_bridge.py 開頭）。下半場每一圈都發（沒有對手時只有
                             時間戳，roboRIO 靠「陣列有變」判斷資料是新的）；nav_bridge 換成 NT server 時間送 /pi/opponents
       /tel/opponent_detections  std_msgs/Float64MultiArray（rosbag 調參數用）：[時間戳, 然後每一群 x, y, 不確定(0/1),
                             點數, 最遠的兩點]（對手和不確定的群，追蹤之前的中心）
       /scan_no_balls        sensor_msgs/LaserScan：參數 publish_no_balls（launch 的 avoid_balls:=false）時才發，上下半場都發。
                             跟 scan_obstacles 的 /scan_obstacles 一樣扣掉車子自己、地圖上的點，再扣掉球（小群）；launch 把
                             兩個 costmap 的 /scan_obstacles 換成這個（Nav2 不繞球）

TF：map → laser 用掃描的時間戳；deskew（預設開）再查一圈頭、1/4、3/4、尾的時間（每一格用它被量到那一刻的位姿，見
detection.bin_time_offsets）。查不到就排隊（每 20 ms 再查、最多等 0.5 s，跟 scan_obstacles 一樣）；一圈頭尾查不到但時間戳
查得到時，等到 0.5 s 就只用時間戳的位姿。等不到就丟掉這一圈。

參數（★ 範例值在 opponent_spec.py；這裡的同名參數可以蓋掉，練習時調比較方便）：
  track_opponents（true）、halves（'SECOND'；'FIRST,SECOND' 或 'ALWAYS' = 上半場也追，測試用）、publish_no_balls（false）、
  deskew（true）、scan_inverted（預設照 tel_nav_bringup/config/sllidar_c1.yaml 的 inverted）、map_frame、base_frame、
  map_margin、self_margin、merge_distance、min_diameter、big_part、opponent_half_width、sigma_meas、sigma_accel、
  moving_on、moving_off、moving_window
每 30 s INFO 一行統計：幾 Hz、處理幾 ms、每圈幾群（對手／不確定／小東西）、送出幾台、TF 等過／丟掉幾圈。
"""

import collections
import math
import os
import time

import numpy as np
import rclpy
import yaml
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Duration, Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray, Int32, String
from tf2_ros import Buffer, TransformListener

from tel_nav_bringup import map_points

from . import detection
from . import opponent_spec as spec
from .tracker import OpponentTracker, TrackParams, flatten

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
STATS_PERIOD_SEC = 30.0
TF_WAIT_SEC = 0.5        # 掃描最多等 TF 這麼久（從掃描的時間戳算）
RETRY_SEC = 0.02
MAX_PENDING = 10
SAMPLE_FRACTIONS = (-0.5, -0.25, 0.25, 0.5)  # deskew 另外查的時間（一圈的幾分之幾，相對時間戳＝一圈中間）


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pose2d(t):
    return t.transform.translation.x, t.transform.translation.y, _yaw(t.transform.rotation)


def parse_halves(text):
    """'SECOND' → {'SECOND'}；'FIRST, SECOND' → 兩個；'ALWAYS' → None（不管半場）。"""
    items = {h.strip().upper() for h in str(text).split(',') if h.strip()}
    return None if 'ALWAYS' in items else items


def sllidar_inverted():
    """tel_nav_bringup/config/sllidar_c1.yaml 的 inverted（找不到就 False）。"""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('tel_nav_bringup'), 'config', 'sllidar_c1.yaml')
        with open(path, encoding='utf-8') as f:
            return bool(yaml.safe_load(f)['sllidar_node']['ros__parameters'].get('inverted', False))
    except Exception:  # noqa: BLE001
        return False


class OpponentTrackerNode(Node):

    def __init__(self):
        super().__init__('opponent_tracker')
        dp = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.track_enabled = bool(dp('track_opponents', True))
        self.halves = parse_halves(dp('halves', 'SECOND'))
        self.publish_no_balls = bool(dp('publish_no_balls', False))
        self.deskew = bool(dp('deskew', True))
        self.inverted = bool(dp('scan_inverted', sllidar_inverted()))
        self.map_frame = dp('map_frame', 'map')
        self.base_frame = dp('base_frame', 'base_link')
        self.dparams = detection.DetectParams(
            map_margin=float(dp('map_margin', spec.MAP_MARGIN)),
            self_margin=float(dp('self_margin', spec.SELF_MARGIN)),
            merge_distance=float(dp('merge_distance', spec.MERGE_DISTANCE)),
            min_diameter=float(dp('min_diameter', spec.MIN_DIAMETER)),
            big_part=float(dp('big_part', spec.BIG_PART)),
            half_width=float(dp('opponent_half_width', spec.OPPONENT_HALF_WIDTH)))
        self.tparams = TrackParams(
            sigma_meas=float(dp('sigma_meas', spec.SIGMA_MEAS)),
            sigma_accel=float(dp('sigma_accel', spec.SIGMA_ACCEL)),
            moving_on=float(dp('moving_on', spec.MOVING_ON)),
            moving_off=float(dp('moving_off', spec.MOVING_OFF)),
            moving_window=float(dp('moving_window', spec.MOVING_WINDOW)))
        self.tracker = OpponentTracker(self.tparams)
        self.blind = detection.BlindSectors()
        self.boxes = map_points.box_array()
        self.half = None
        self.match_id = None
        self.laser_in_base = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self, spin_thread=True)

        self.opp_pub = self.create_publisher(Float64MultiArray, '/tel/opponents', 10)
        self.det_pub = self.create_publisher(Float64MultiArray, '/tel/opponent_detections', 10)
        self.no_balls_pub = self.create_publisher(LaserScan, '/scan_no_balls', 10) if self.publish_no_balls else None
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, 10)
        self.create_subscription(String, '/tel/half', self.on_half, LATCHED)
        self.create_subscription(Int32, '/tel/match_id', self.on_match_id, LATCHED)
        self.pending = collections.deque()
        self.create_timer(RETRY_SEC, self.flush)
        self.create_timer(STATS_PERIOD_SEC, self.report)
        self._reset_stats()
        halves = 'ALWAYS' if self.halves is None else ','.join(sorted(self.halves))
        self.get_logger().info(
            f'/scan_filtered → /tel/opponents：{"追蹤對手（" + halves + "）" if self.track_enabled else "不追蹤對手"}'
            f'{"，另外發 /scan_no_balls（Nav2 不繞球）" if self.publish_no_balls else ""}；deskew {self.deskew}、'
            f'inverted {self.inverted}；扣掉地圖 {self.dparams.map_margin:.2f} m、合併 {self.dparams.merge_distance:.2f} m、'
            f'球 < {self.dparams.min_diameter:.2f} m、大段 ≥ {self.dparams.big_part:.2f} m、對手半寬 '
            f'{self.dparams.half_width:.2f} m；α-β σ {self.tparams.sigma_meas:.2f} m／{self.tparams.sigma_accel:.1f} m/s²；'
            f'在動 > {self.tparams.moving_on:.2f}、停 < {self.tparams.moving_off:.2f} m/s（{self.tparams.moving_window:.1f} s）')

    # ---------------- 半場 ----------------
    @property
    def tracking(self):
        return self.track_enabled and (self.halves is None or self.half in self.halves)

    def on_half(self, msg):
        was = self.tracking
        self.half = msg.data
        if self.tracking != was:
            self.tracker.reset()
            self.get_logger().info(f'/tel/half = {msg.data}：{"開始" if self.tracking else "停止"}追蹤對手')

    def on_match_id(self, msg):
        if self.match_id is not None and msg.data != self.match_id:
            self.tracker.reset()
            self.get_logger().info(f'新的一場（{msg.data}）：對手重新開始追蹤（編號從 1）')
        self.match_id = msg.data

    # ---------------- 掃描 ----------------
    def on_scan(self, msg):
        if not (self.tracking or self.publish_no_balls):
            return  # 上半場不用處理（不吃 CPU）
        self.pending.append(msg)
        while len(self.pending) > MAX_PENDING:
            self.pending.popleft()
            self.n_dropped += 1
        self.flush(fresh=msg)

    def _lookup(self, frame_id, stamp):
        return pose2d(self.tf.lookup_transform(self.map_frame, frame_id, stamp))

    def flush(self, fresh=None):
        while self.pending:
            msg = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
            period = msg.scan_time if 0.05 <= msg.scan_time <= 0.15 else spec.NOMINAL_SCAN_PERIOD
            try:
                if self.laser_in_base is None:
                    self.laser_in_base = pose2d(self.tf.lookup_transform(self.base_frame, msg.header.frame_id, Time()))
                mid = self._lookup(msg.header.frame_id, stamp)
            except Exception as e:  # noqa: BLE001
                if age < TF_WAIT_SEC:
                    return
                self.pending.popleft()
                self.n_dropped += 1
                self.get_logger().warning(f'等了 {age:.2f} s 還查不到 TF {self.map_frame} → {msg.header.frame_id}，這圈不處理：{e}',
                                          throttle_duration_sec=10.0)
                continue
            samples = [(0.0, mid)]
            if self.deskew:
                try:
                    for f in SAMPLE_FRACTIONS:
                        dt = f * period
                        samples.append((dt, self._lookup(msg.header.frame_id, stamp + Duration(nanoseconds=int(dt * 1e9)))))
                except Exception:  # noqa: BLE001
                    if age < TF_WAIT_SEC:
                        return  # 一圈的尾巴還沒有里程計：等一下
                    samples = [(0.0, mid)]
                    self.n_no_deskew += 1
            self.pending.popleft()
            if msg is not fresh:
                self.n_waited += 1
            self.process(msg, samples, period)

    def process(self, msg, samples, period):
        t0 = time.perf_counter()
        r = np.asarray(msg.ranges, dtype=float)
        n = len(r)
        if len(samples) > 1:
            offsets = detection.bin_time_offsets(n, msg.angle_min, msg.angle_increment, period, self.inverted)
            laser = detection.interpolate_poses([s[0] for s in samples], [s[1] for s in samples], offsets)
        else:
            laser = samples[0][1]
        frame = detection.detect(r, msg.angle_min, msg.angle_increment, laser, self.laser_in_base, self.boxes,
                                 self.dparams, msg.range_min, msg.range_max, blind=self.blind.blind)
        self.blind.update(frame)
        if self.no_balls_pub is not None:
            out = detection.ball_free_ranges(frame)
            msg.ranges = [float(v) for v in out]
            self.no_balls_pub.publish(msg)
        self.n_scans += 1
        self.n_opp += len(frame.opponents)
        self.n_amb += len(frame.ambiguous)
        self.n_small += len(frame.small)
        if self.tracking:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            groups = frame.opponents + frame.ambiguous
            dets = [(*c.center, c.ambiguous, *c.centroid) for c in groups]
            mid = samples[0][1]
            opponents = self.tracker.update(stamp, dets, view=lambda pt: detection.view_through(frame, pt),
                                            robot_xy=mid[:2])
            self.opp_pub.publish(Float64MultiArray(data=flatten(stamp, opponents)))
            det = [stamp]
            for c in groups:
                det += [c.center[0], c.center[1], 1.0 if c.ambiguous else 0.0, float(len(c.idx)), c.diameter]
            self.det_pub.publish(Float64MultiArray(data=det))
            self.n_published += 1
            self.n_sent += len(opponents)
        self.proc_sec += time.perf_counter() - t0
        self.proc_max = max(self.proc_max, time.perf_counter() - t0)

    # ---------------- 統計 ----------------
    def _reset_stats(self):
        self.n_scans = self.n_published = self.n_sent = self.n_opp = self.n_amb = self.n_small = 0
        self.n_waited = self.n_dropped = self.n_no_deskew = 0
        self.proc_sec = self.proc_max = 0.0
        self.since = time.monotonic()

    def report(self):
        dt = time.monotonic() - self.since
        if self.n_scans or self.n_dropped:
            k = max(self.n_scans, 1)
            s = self.tracker.stats
            self.get_logger().info(
                f'最近 {dt:.0f} s：{self.n_scans / dt:.1f} Hz（{"追蹤中" if self.tracking else "只發 /scan_no_balls"}），'
                f'處理平均 {self.proc_sec / k * 1000:.1f} ms、最長 {self.proc_max * 1000:.1f} ms；每圈 對手 {self.n_opp / k:.2f}、'
                f'不確定 {self.n_amb / k:.2f}、小東西 {self.n_small / k:.1f} 群；送出 {self.n_published} 次、平均 '
                f'{self.n_sent / max(self.n_published, 1):.2f} 台；TF 等過 {self.n_waited}、等不到丟掉 {self.n_dropped}、'
                f'頭尾查不到不 deskew {self.n_no_deskew} 圈；累計確認 {s["confirmed"]} 台、刪掉（看得穿 {s["dropped_clear"]}、'
                f'被擋 {s["dropped_blocked"]}、死角 {s["dropped_blind"]}、取代 {s.get("replaced", 0)}）')
        self._reset_stats()


def main(args=None):
    rclpy.init(args=args)
    node = OpponentTrackerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
