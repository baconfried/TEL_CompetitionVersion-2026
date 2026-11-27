"""假的 RealSense（測試用）：照 /tel/rio_pose 的位姿畫出三個 TEL 燈環（亮一個），發 /camera/camera/color/image_raw
和 camera_info。還沒有相機時，在 Pi 上端到端測 led_detector（先 sudo systemctl stop tel-vision.service，開三個終端機）：

  ros2 run tel_vision_bridge fake_rio --duration 60
  ros2 launch tel_vision_bringup vision.launch.py nt_server:=127.0.0.1 camera:=false
  ros2 run tel_vision fake_camera --ros-args --params-file \
      ~/ros2_ws/install/tel_vision_bringup/share/tel_vision_bringup/config/led_detector.yaml -p cell:=2

  cell           亮哪一格：0 左、1 中、2 右；-1 = 都不亮；3 = 每場隨機（看 log 印的是哪一格）
  latency_sec    時間戳 = 現在 − 這麼多（模擬拍照到收到的延遲），用那一刻內插的位姿畫
  dark_fraction  這個比例的幀燈是暗的（模擬 PWM 拍到暗的瞬間）
  yaw_error_deg  畫的時候相機比 config 多往左轉幾度（模擬相機角度沒量準）
  width、height、fx、fps  畫多大、多快（cx、cy 在正中間，fy = fx）
  scene          rings = 只畫三個燈環（LED 用，預設）；board = 整片九宮格板（12 個洞＋燈環，yolo_aim 用）
  markers        true = 每個洞中間畫一顆黃色的球（scene:=board 時；FRC 的 fuel 模型看得到，還沒有 TEL 模型時測 yolo_aim）

測 yolo_aim（第 4 部分，FRC 的 fuel 模型）：fake_rio 加 --aim-pose（AIM 時停在射擊點、對著目標那一欄），
  ros2 run tel_vision_bridge fake_rio --duration 60 --aim-pose
  ros2 launch tel_vision_bringup vision.launch.py nt_server:=127.0.0.1 camera:=false yolo_config:=yolo_aim_frc_fuel.yaml
  ros2 run tel_vision fake_camera --ros-args --params-file \
      ~/ros2_ws/install/tel_vision_bringup/share/tel_vision_bringup/config/led_detector.yaml \
      -p scene:=board -p markers:=true -p cell:=1
  yaw_error_deg 不是 0 時，yolo_aim 量到的偏角跟照位姿算的（/tel/vision/aim_debug 的 pred_yaw）差這麼多，
  就是 roboRIO 會修正的量。

相機的安裝位置和場地讀跟 led_detector 同一份 led_detector.yaml（--params-file），沒給就用程式裡的預設值。
fake_rio 的位姿是繞圈並原地轉（0.8 rad/s），燈環大約五分之一的時間在畫面裡；不在畫面裡時 led_detector 記 out_of_view。
fake_rio 印的 designated 每場要先 -1、再變成亮的那格；一場開始時燈環剛好在畫面裡的話，0.15 s 內就判斷出來。
"""

import math
import random
from dataclasses import replace

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Int32

from tel_vision_bridge.pose_buffer import PoseBuffer

from .aim_select import BoardLayout
from .camera_model import CameraPose, Intrinsics
from .led_detector import declare_dataclass, declare_led_config, rgb_to_image, stamp_sec
from .synthetic import render_board, render_rings

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class FakeCamera(Node):

    def __init__(self):
        super().__init__('fake_camera')
        self.field, mount, _ = declare_led_config(self)
        self.cell = self.declare_parameter('cell', 3).value
        self.latency = Duration(seconds=self.declare_parameter('latency_sec', 0.03).value)
        self.dark_fraction = self.declare_parameter('dark_fraction', 0.0).value
        yaw_error = self.declare_parameter('yaw_error_deg', 0.0).value
        width = self.declare_parameter('width', 1280).value
        height = self.declare_parameter('height', 720).value
        fx = self.declare_parameter('fx', 640.0).value
        fps = self.declare_parameter('fps', 30.0).value
        image_topic = self.declare_parameter('image_topic', '/camera/camera/color/image_raw').value
        info_topic = self.declare_parameter('camera_info_topic', '/camera/camera/color/camera_info').value
        self.scene = self.declare_parameter('scene', 'rings').value
        self.markers = self.declare_parameter('markers', False).value
        self.layout = declare_dataclass(self, BoardLayout())
        if self.scene not in ('rings', 'board'):
            raise ValueError(f'scene 要是 rings 或 board，不是 {self.scene}')

        self.mount = replace(mount, yaw_deg=mount.yaw_deg + yaw_error)
        self.K = Intrinsics(fx, fx, width / 2.0, height / 2.0, width, height)
        self.lit = None if self.cell not in (0, 1, 2) else self.cell
        self.rng = np.random.default_rng()
        self.poses = PoseBuffer()
        self.image_pub = self.create_publisher(Image, image_topic, 1)
        self.info_pub = self.create_publisher(CameraInfo, info_topic, 1)
        self.create_subscription(PoseStamped, '/tel/rio_pose', self.on_pose, 50)
        self.create_subscription(Int32, '/tel/match_id', self.on_match_id, LATCHED)
        self.create_timer(1.0 / fps, self.tick)
        self.get_logger().info(
            f'假相機 {width}×{height} {fps:.0f} fps，畫 {self.scene}{"＋黃色的球" if self.markers else ""}，'
            f'亮 {"每場隨機" if self.cell == 3 else self.lit}，暗幀 {self.dark_fraction:.0%}，相機多轉 {yaw_error}°')

    def on_pose(self, msg):
        q = msg.pose.orientation  # vision_bridge 只填 z、w（只有車頭角）
        self.poses.add(stamp_sec(msg.header.stamp), msg.pose.position.x, msg.pose.position.y,
                       2.0 * math.atan2(q.z, q.w))

    def on_match_id(self, msg):
        if self.cell == 3 and msg.data > 0:
            self.lit = random.randrange(3)
            self.get_logger().info(f'第 {msg.data} 場：亮第 {self.lit} 格（0 左、1 中、2 右）')

    def tick(self):
        stamp = self.get_clock().now() - self.latency
        pose = self.poses.interpolate(stamp.nanoseconds / 1e9)
        brightness = 0.0 if self.rng.random() < self.dark_fraction else 1.0
        if pose is None:
            cam = CameraPose.from_robot(0.0, 0.0, math.pi, self.mount)  # 沒有位姿：背對板子，畫一張看不到燈環的
        else:
            cam = CameraPose.from_robot(pose.x, pose.y, pose.theta, self.mount)
        if self.scene == 'board':
            img = render_board(cam, self.K, self.field, self.lit, self.layout, markers=self.markers,
                               brightness=brightness)
        else:
            img = render_rings(cam, self.K, self.field, self.lit, brightness=brightness, rng=self.rng)
        msg = rgb_to_image(img)
        msg.header.stamp = stamp.to_msg()
        msg.header.frame_id = 'camera_color_optical_frame'
        self.image_pub.publish(msg)
        info = CameraInfo(header=msg.header, height=self.K.height, width=self.K.width, distortion_model='plumb_bob')
        info.d = [0.0] * 5
        info.k = [self.K.fx, 0.0, self.K.cx, 0.0, self.K.fy, self.K.cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [self.K.fx, 0.0, self.K.cx, 0.0, 0.0, self.K.fy, self.K.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.info_pub.publish(info)


def main(args=None):
    rclpy.init(args=args)
    node = FakeCamera()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
