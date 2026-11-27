"""led_detector：判斷亮燈的 TEL 洞（第 3 部分），結果經 vision_bridge 送給 roboRIO（/pi/vision/designated）。

收  /camera/camera/color/image_raw、camera_info  RealSense D455 彩色（只開彩色、固定曝光／增益／白平衡：config/realsense.yaml）
    /tel/rio_pose                                 roboRIO 的融合位姿（ROS 時間），存進 PoseBuffer，用影像的 header.stamp 內插
    /tel/phase、/tel/match_id                     latched：哪些階段要判斷、每場重來
送  /tel/vision/designated     std_msgs/Int8：−1、0（左欄）、1（中欄）、2（右欄）。每場開始馬上送 −1，之後結果改變時送
    /tel/vision/led_debug      std_msgs/String（JSON）：判斷的時候每一幀一筆，rosbag 會錄到（record_bag.sh 錄 /tel/ 底下全部）
    /led_detector/debug_image  sensor_msgs/Image：畫上 ROI 的影像（約 10 Hz），debug_image 設成 true 才送。練習時用 Foxglove
                               看 ROI 對不對準；不在 /tel/ 底下，rosbag 不會錄

判斷的細節在 led_rings.py（ROI、分數、每一幀）、led_voter.py（投票、固定）；參數在 tel_vision_bringup/config/led_detector.yaml
（改完重新啟動服務就生效，不用重編）。

/tel/vision/led_debug 的欄位：
  t、match、phase   影像時間（ROS 時間，s）、第幾場（/tel/match_id）、階段
  status            vote（投一票）、dim（最亮的太暗）、unclear（不到 2 倍）、off_center（紅光離燈環中心太遠）、
                    not_ring（紅光不是一圈：一小塊紅色、實心的紅色東西）：佔投票的位子
                    no_pose（沒有拍照當下的位姿）、off_field（位姿在作業區外）、turning（轉太快）、out_of_view（燈環不完整
                    在畫面裡）：不算
  vote、scores      投哪一格；左、中、右三個 ROI 的分數
  offsets           每個 ROI 的紅光中心相對 TEL 洞中心（板面上往左、往上，m）
  coverage、center_fill  每個 ROI 的紅光繞紅光中心占幾成的扇形、中心附近的紅光占幾成（亮的燈環約 1、0）
  rois、range       每個 TEL 洞中心的像素 u、v 和 ROI 外圈半徑（像素）；到中欄 TEL 洞的距離（m）
  pose、yaw_rate    拍照當下的位姿（x, y, θ）和角速度（rad/s）
  window、result    最近 6 幀（null = 棄權）、目前的結果（−1 = 還不知道）；frozen = 固定了
  latency           拍照到判斷完（s）
校正相機角度：亮一個燈，車子停在幾個地方看，offsets 一直偏同一邊 → 改 config 的 camera_yaw_deg（往左）、camera_pitch_deg（往上）。

用錄好的 rosbag 測（Pi 上，先停服務；record_bag.sh --images 錄的 bag 就有影像、camera_info、/tel/rio_pose、/tel/phase、/tel/match_id）：
  ros2 run tel_vision led_detector --ros-args --params-file \
      ~/ros2_ws/install/tel_vision_bringup/share/tel_vision_bringup/config/led_detector.yaml \
      -p image_topic:=/camera/camera/color/image_raw/compressed
  ros2 bag play <bag> --topics /tel/rio_pose /tel/phase /tel/match_id \
      /camera/camera/color/image_raw/compressed /camera/camera/color/camera_info
  只播這幾個：bag 裡錄到的 /tel/vision/designated、led_debug 才不會跟這次判斷的混在一起。重播時一直出現「沒有最近的
  /tel/rio_pose」不用管（時間戳是錄的時候的）。改 config 的相機角度、門檻再重播，就能比較結果。
  JPEG 壓縮過的影像紅色會糊一點（遠處燈條只有 1–2 像素），分數只能參考。
"""

import array
import json
import math
from collections import Counter
from dataclasses import fields

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Int8, Int32, String

from tel_vision_bridge.pose_buffer import PoseBuffer

from .camera_model import CameraMount, Intrinsics
from .led_rings import FieldGeometry, LedFrameJudge, LedParams, ring_outline
from .led_voter import SHOOTING_PHASES, LedMatchState

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# 影像只留最新的一張（處理不及就丟掉舊的）。要用 reliable：Pi 上（Fast DDS）1280×720 的影像用 best effort 收，
# 每秒 30 張只收到約 7 張（10/30 實測：一張影像切成很多片傳，掉一片整張就丟了）。RealSense 預設用 reliable 送，
# realsense.yaml 不要把影像的 QoS 改成 SENSOR_DATA（best effort），不然這邊收不到
LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
REPORT_SEC = 5.0


def declare_dataclass(node, obj, prefix=''):
    """把 dataclass 的每個欄位宣告成參數（名稱 = prefix＋欄位名稱，預設值 = obj 的值），回傳用參數值建的新物件。
    tuple 的欄位是陣列參數（ROS 傳回來的 list、array 換回 tuple）。"""
    def value(f):
        default = getattr(obj, f.name)
        v = node.declare_parameter(prefix + f.name, list(default) if isinstance(default, tuple) else default).value
        return tuple(v) if isinstance(default, tuple) else v
    return type(obj)(**{f.name: value(f) for f in fields(obj)})


def declare_led_config(node):
    """宣告 led_detector.yaml 裡的相機位置、場地、判斷參數，回傳 (FieldGeometry, CameraMount, LedParams)。

    參數名稱就是 dataclass 的欄位名稱（相機位置前面加 camera_），預設值也是。fake_camera、yolo_aim 也讀同一份 config。
    """
    return (declare_dataclass(node, FieldGeometry()), declare_dataclass(node, CameraMount(), 'camera_'),
            declare_dataclass(node, LedParams()))


def stamp_sec(stamp):
    return Time.from_msg(stamp).nanoseconds / 1e9


def image_to_rgb(msg):
    """sensor_msgs/Image → RGB 順序的 h×w×3 uint8；不支援的格式回傳 None。"""
    if msg.encoding not in ('rgb8', 'bgr8'):
        return None
    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
    a = a.reshape(msg.height, msg.width, 3)
    return a if msg.encoding == 'rgb8' else a[..., ::-1]


def rgb_to_image(rgb, header=None):
    """RGB uint8 影像 → sensor_msgs/Image（rgb8）。data 用 array.array 給，直接給 bytes 的話 rclpy 會一個一個檢查，很慢。"""
    rgb = np.ascontiguousarray(rgb)
    msg = Image(height=rgb.shape[0], width=rgb.shape[1], encoding='rgb8', step=rgb.shape[1] * 3)
    if header is not None:
        msg.header = header
    msg.data = array.array('B', rgb.tobytes())
    return msg


class LedDetector(Node):

    def __init__(self):
        super().__init__('led_detector')
        field, mount, params = declare_led_config(self)
        window = self.declare_parameter('vote_window', 6).value
        need = self.declare_parameter('vote_need', 4).value
        self.image_topic = self.declare_parameter('image_topic', '/camera/camera/color/image_raw').value
        info_topic = self.declare_parameter('camera_info_topic', '/camera/camera/color/camera_info').value
        debug_image = self.declare_parameter('debug_image', False).value

        self.judge = LedFrameJudge(field, mount, params)
        self.state = LedMatchState(window, need)
        self.poses = PoseBuffer()
        self.K = None
        self._sent = None
        self._told_waiting = False  # 這一場「到射擊點了還沒判斷出來」說過了
        self._counts = Counter()    # 這 5 秒每種 status 幾幀
        self._frames = 0            # 這 5 秒收到幾張影像
        self._idle_reports = 0
        self._debug_skip = 0

        self.designated_pub = self.create_publisher(Int8, '/tel/vision/designated', 10)
        self.debug_pub = self.create_publisher(String, '/tel/vision/led_debug', 10)
        self.debug_image_pub = self.create_publisher(Image, '/led_detector/debug_image', 1) if debug_image else None
        self.create_subscription(PoseStamped, '/tel/rio_pose', self.on_pose, 50)
        self.create_subscription(String, '/tel/phase', self.on_phase, LATCHED)
        self.create_subscription(Int32, '/tel/match_id', self.on_match_id, LATCHED)
        self.create_subscription(CameraInfo, info_topic, self.on_camera_info, LATEST)
        if self.image_topic.endswith('/compressed'):
            self.create_subscription(CompressedImage, self.image_topic, self.on_compressed, LATEST)
        else:
            self.create_subscription(Image, self.image_topic, self.on_image, LATEST)
        self.create_timer(REPORT_SEC, self.report)
        self.get_logger().info(
            f'影像 {self.image_topic}；相機 前 {mount.x} 左 {mount.y} 高 {mount.z} m、偏 {mount.yaw_deg}° '
            f'仰 {mount.pitch_deg}°；投票：最近 {window} 幀至少 {need} 幀；角速度上限 {params.max_yaw_rate} rad/s')

    # ---------------- 收 ----------------
    def on_pose(self, msg):
        q = msg.pose.orientation
        theta = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.poses.add(stamp_sec(msg.header.stamp), msg.pose.position.x, msg.pose.position.y, theta)

    def on_match_id(self, msg):
        if self.state.on_match_id(msg.data):
            self._told_waiting = False
            self.send(-1, force=True)
            self.get_logger().info(f'第 {msg.data} 場：投票重來，指定格送 -1')

    def on_phase(self, msg):
        was_frozen = self.state.frozen
        self.state.on_phase(msg.data)
        self.after_update(was_frozen)
        if msg.data in SHOOTING_PHASES and self.state.judging and not self._told_waiting:
            self._told_waiting = True
            self.get_logger().info('到射擊點了還沒判斷出來：繼續投票（roboRIO 最多等 designatedWaitSec）')

    def on_camera_info(self, msg):
        K = Intrinsics.from_k(msg.k, msg.width, msg.height)
        if K != self.K:
            self.get_logger().info(f'相機內參：{K.width}×{K.height}，fx {K.fx:.1f} fy {K.fy:.1f} cx {K.cx:.1f} cy {K.cy:.1f}')
            self.K = K

    def on_image(self, msg):
        self._frames += 1
        if not self.state.judging:
            return
        rgb = image_to_rgb(msg)
        if rgb is None:
            self.get_logger().warning(f'影像格式 {msg.encoding} 不支援（要 rgb8 或 bgr8）', throttle_duration_sec=10.0)
            return
        self.process(rgb, msg.header)

    def on_compressed(self, msg):
        self._frames += 1
        if not self.state.judging:
            return
        bgr = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            self.get_logger().warning(f'壓縮影像解不開（{msg.format}）', throttle_duration_sec=10.0)
            return
        self.process(bgr[..., ::-1], msg.header)

    # ---------------- 判斷 ----------------
    def process(self, rgb, header):
        if self.K is None:
            self.get_logger().warning('還沒收到 camera_info，先不判斷', throttle_duration_sec=10.0)
            return
        if rgb.shape[:2] != (self.K.height, self.K.width):
            self.get_logger().warning(
                f'影像 {rgb.shape[1]}×{rgb.shape[0]} 跟 camera_info {self.K.width}×{self.K.height} 不一樣，不判斷',
                throttle_duration_sec=10.0)
            return
        t = stamp_sec(header.stamp)
        pose = self.poses.interpolate(t)
        yaw_rate = self.poses.yaw_rate(t)
        res = self.judge.evaluate(rgb, self.K, pose, yaw_rate)
        self._counts[res.status] += 1
        was_frozen, before = self.state.frozen, self.state.designated
        if res.evaluated:
            self.state.add(res.ballot)
        if self.state.designated != before:
            where = f'，到 TEL 洞 {res.rois[1].distance:.1f} m' if res.rois else ''
            self.get_logger().info(f'指定格 → {self.state.designated}（最近幾幀：{self.state.voter.recent()}{where}）')
        self.after_update(was_frozen)
        self.publish_debug(res, t, pose, yaw_rate)
        if self.debug_image_pub is not None:
            self.publish_debug_image(rgb, res, header)

    def after_update(self, was_frozen):
        """結果改變就送；剛固定時記一筆。"""
        self.send(self.state.designated)
        if self.state.frozen and not was_frozen:
            self.get_logger().info(f'到射擊點、已經判斷出來：固定指定格 {self.state.designated}，停止判斷')

    def send(self, value, force=False):
        if value == self._sent and not force:
            return
        self.designated_pub.publish(Int8(data=value))
        self._sent = value

    # ---------------- 除錯 ----------------
    def publish_debug(self, res, t, pose, yaw_rate):
        d = {'t': round(t, 3), 'match': self.state.match_id, 'phase': self.state.phase}
        d.update(res.to_dict())
        if pose is not None:
            d['pose'] = [round(pose.x, 3), round(pose.y, 3), round(pose.theta, 4)]
        if yaw_rate is not None:
            d['yaw_rate'] = round(yaw_rate, 3)
        d['window'] = self.state.voter.recent()
        d['result'] = self.state.designated
        d['frozen'] = self.state.frozen
        d['latency'] = round(self.get_clock().now().nanoseconds / 1e9 - t, 3)
        self.debug_pub.publish(String(data=json.dumps(d, separators=(',', ':'))))

    def publish_debug_image(self, rgb, res, header):
        self._debug_skip = (self._debug_skip + 1) % 3  # 每 3 幀送一張（約 10 Hz）
        if self._debug_skip:
            return
        img = np.ascontiguousarray(rgb).copy()
        field, params = self.judge.field, self.judge.params
        if res.rois is not None:
            for cell, roi in enumerate(res.rois):
                color = (0, 255, 0) if res.vote == cell else (255, 255, 0)
                for radius in (params.roi_inner_m, field.ring_radius, params.roi_outer_m):
                    pts = np.round(ring_outline(res.cam, self.K, field, cell, radius)).astype(np.int32)
                    cv2.polylines(img, [pts], True, color, 1)
                if res.measures:
                    cv2.putText(img, f'{res.measures[cell].score:.1f}', (int(roi.u) - 15, int(roi.v - roi.radius_px) - 6),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
        cv2.putText(img, f'{res.status}  designated {self.state.designated}', (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        self.debug_image_pub.publish(rgb_to_image(img, header))

    def report(self):
        """每 5 秒：判斷的時候印統計；沒收到影像、位姿時警告。"""
        latest = self.poses.latest()
        ros_now = self.get_clock().now().nanoseconds / 1e9
        if self._counts:
            stats = '、'.join(f'{k} {n}' for k, n in self._counts.most_common())
            self.get_logger().info(f'過去 {REPORT_SEC:.0f} 秒：影像 {self._frames} 張（{stats}）；指定格 {self.state.designated}')
        if self.state.judging:
            if self._frames == 0:
                self.get_logger().warning(f'{REPORT_SEC:.0f} 秒沒收到影像（{self.image_topic}）：相機沒接、或 realsense 節點沒開')
            if latest is None or ros_now - latest.t > 1.0:
                self.get_logger().warning('沒有最近的 /tel/rio_pose：vision_bridge 沒連上 roboRIO？')
        elif self._frames == 0:
            self._idle_reports += 1
            if self._idle_reports % 6 == 1:  # 不判斷的時候每 30 秒提醒一次
                self.get_logger().warning(f'沒收到影像（{self.image_topic}）：相機沒接、或 realsense 節點沒開')
        else:
            self._idle_reports = 0
        self._counts.clear()
        self._frames = 0


def main(args=None):
    rclpy.init(args=args)
    node = LedDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
