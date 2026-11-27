"""yolo_aim：YOLO 瞄準（第 4 部分）。NPU 跑 YOLO，量 /tel/aim_target 那一格的水平方位角，經 vision_bridge 送給 roboRIO
（/pi/vision/aim）。

收  /camera/camera/color/image_raw、camera_info  RealSense D455 彩色（跟 led_detector 同一路、同一個曝光）
    /tel/phase、/tel/aim_target                  latched：AIM、SHOOT 時、目標編號 0–11 才跑
    /tel/rio_pose                                 roboRIO 的融合位姿（ROS 時間）：預測 12 個洞在畫面上的位置，對齊偵測框
送  /tel/vision/aim        geometry_msgs/PointStamped：header = 影像的 header（stamp = 拍照的時間）；point.x = 目標編號，
                           point.y = 水平方位角（rad，往左為正），point.z = 目標格那個框的分數（用別的洞推的是 0）。
                           目標格找得到才送（aim_select.py 的 found、neighbors）
    /tel/vision/aim_debug  std_msgs/String（JSON）：跑的時候每一幀一筆，rosbag 會錄到（record_bag.sh 錄 /tel/ 底下全部）
    /yolo_aim/debug_image  sensor_msgs/Image：畫上偵測框和預測的洞（約 10 Hz），debug_image 設成 true 才送。練習時用
                           Foxglove 看；不在 /tel/ 底下，rosbag 不會錄

不在 AIM、SHOOT 時不訂閱影像（收 1280×720、30 fps 的影像本身就要約三分之一顆核心）：進 AIM 才訂閱，離開 AIM／SHOOT
超過 idle_unsubscribe_sec 才取消（指令交接時會短暫出現 IDLE）。
沒有模型（yolo_aim.yaml 的 model_path 是空的：TEL 模型還沒訓練好）、或模型載入失敗時，節點照樣開著（launch 不會一直
重開），不送偏角；啟動時說一次，AIM、SHOOT 時每 30 秒提醒一次。

選框、偏角在 aim_select.py；前後處理在 yolo_detect.py；NPU 在 rknn_model.py。參數在 tel_vision_bringup/config/yolo_aim.yaml，
相機位置、板子位置讀 led_detector.yaml（vision.launch.py 兩份都給，LED 和 YOLO 用同一份）。

/tel/vision/aim_debug 的欄位：
  t、phase          影像時間（ROS 時間，s）、階段
  status、target …  aim_select 的結果：status、target、matched（配到幾個洞）、alt_matched（平移不限制時配到幾個；多很多 = 位姿錯一欄以上）、yaw、uv、score、pred_yaw（照位姿應該在的
                    方位角）、pred_uv、shift_deg（整片洞的整體平移，度）
  dets              偵測框 [u, v, 寬, 高, 分數, 類別]（分數高的前 20 個）
  ms                [前處理, NPU, 後處理, 選框] 各花幾 ms
  latency           拍照到送出（s）

還沒有 TEL 模型時，用 FRC 的 fuel 模型＋fake_camera 畫的板子（每個洞放一顆黃色的球）測整條流程：見 HANDOFF「測試方式」。
用錄好的 rosbag 測：跟 led_detector 一樣（led_detector.py 開頭），image_topic 改成 …/image_raw/compressed，
再多播 /tel/aim_target。
"""

import json
import math
import statistics
import threading
import time
from collections import Counter

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Int32, String

from tel_vision_bridge.pose_buffer import PoseBuffer

from .aim_select import NUM_TARGETS, AimParams, AimSelector, BoardLayout, level_angles, level_to_pixel
from .camera_model import CameraMount, Intrinsics
from .led_detector import LATCHED, LATEST, declare_dataclass, image_to_rgb, rgb_to_image, stamp_sec
from .led_rings import FieldGeometry
from .led_voter import SHOOTING_PHASES
from .yolo_detect import DetectParams, letterbox, output_format, postprocess

REPORT_SEC = 5.0
NO_MODEL_REPORT_SEC = 30.0


class YoloAim(Node):

    def __init__(self):
        super().__init__('yolo_aim')
        field = declare_dataclass(self, FieldGeometry())
        self.mount = declare_dataclass(self, CameraMount(), 'camera_')
        layout = declare_dataclass(self, BoardLayout())
        self.detect = declare_dataclass(self, DetectParams())
        aim = declare_dataclass(self, AimParams())
        self.model_path = self.declare_parameter('model_path', '').value
        self.input_size = self.declare_parameter('input_size', 640).value
        npu_core = self.declare_parameter('npu_core', 0).value
        crop = list(self.declare_parameter('crop', [0, 0, 0, 0]).value)
        self.image_topic = self.declare_parameter('image_topic', '/camera/camera/color/image_raw').value
        info_topic = self.declare_parameter('camera_info_topic', '/camera/camera/color/camera_info').value
        self.hold_sec = self.declare_parameter('idle_unsubscribe_sec', 1.0).value
        self.max_age = self.declare_parameter('max_image_age_sec', 0.3).value
        debug_image = self.declare_parameter('debug_image', False).value

        self.crop = tuple(crop) if len(crop) == 4 and crop[2] > 0 and crop[3] > 0 else None
        if len(crop) != 4:
            self.get_logger().warning(f'crop 要是 [x, y, 寬, 高] 四個數（現在是 {crop}）：用整張影像')
        self.selector = AimSelector(field, self.mount, layout, aim)
        self.poses = PoseBuffer()
        # 位姿用另一個節點（yolo_aim_pose）在背景執行緒收：同一個執行緒時，影像 callback（NPU 約 28 ms）佔住，rclpy 每輪
        # 每個訂閱只拿一筆，位姿 50 Hz 進來比消化快，佇列越積越舊，超過 PoseBuffer 的外插上限就 no_pose（11/18 實測真相機
        # 時 25% 的幀，一段一段、最多落後 2 s）。NPU 還是只在主執行緒跑：MultiThreadedExecutor 會讓影像 callback 換執行緒，
        # 11/18 試過，NPU 一張變成 0.4–1.4 s、librknnrt 還 std::bad_alloc 掛掉
        self.pose_lock = threading.Lock()
        # use_global_arguments=False：launch 給的 -r __node:=yolo_aim、--params-file 是給主節點的，不要套到這個節點
        self.pose_node = rclpy.create_node('yolo_aim_pose', use_global_arguments=False)
        self.pose_node.create_subscription(PoseStamped, '/tel/rio_pose', self.on_pose, 50)
        self.pose_executor = SingleThreadedExecutor()
        self.pose_executor.add_node(self.pose_node)
        self.pose_thread = threading.Thread(target=self._spin_poses, name='yolo_aim_pose', daemon=True)
        self.pose_thread.start()
        self.K = None
        self.phase = None
        self.target = -1
        self.image_sub = None
        self._inactive_since = None
        self._debug_skip = 0
        self._stats = Counter()
        self._timing = []      # 這 5 秒每一幀 [前處理, NPU, 後處理, 選框]（ms）
        self._latency = []     # 這 5 秒送出的每一筆：拍照到送出（s）

        self.model, self.fmt = None, None
        if self.model_path:
            self.load_model(npu_core)
        else:
            self.get_logger().warning('model_path 是空的（還沒有 TEL 模型）：不跑 YOLO、不送偏角')

        self.aim_pub = self.create_publisher(PointStamped, '/tel/vision/aim', 30)
        self.debug_pub = self.create_publisher(String, '/tel/vision/aim_debug', 10)
        self.debug_image_pub = self.create_publisher(Image, '/yolo_aim/debug_image', 1) if debug_image else None
        self.create_subscription(String, '/tel/phase', self.on_phase, LATCHED)
        self.create_subscription(Int32, '/tel/aim_target', self.on_aim_target, LATCHED)
        self.create_subscription(CameraInfo, info_topic, self.on_camera_info, LATEST)
        self.create_timer(0.2, self.update_subscription)
        self.create_timer(REPORT_SEC, self.report)
        self.create_timer(NO_MODEL_REPORT_SEC, self.remind_no_model)

    def load_model(self, npu_core):
        from .rknn_model import RknnModel
        model = None
        try:
            t0 = time.perf_counter()
            model = RknnModel(self.model_path, npu_core)
            outs = model.infer(np.full((self.input_size, self.input_size, 3), 114, np.uint8))  # 第一次比較慢，先跑一次
            self.fmt = output_format([o.shape for o in outs])
            self.model = model
            p = self.selector.params
            self.get_logger().info(
                f'模型 {self.model_path}（{self.fmt} 格式，{len(outs)} 個輸出，輸入 {self.input_size}，NPU 核心 {npu_core}）'
                f'載入 {(time.perf_counter() - t0) * 1000:.0f} ms；九宮格類別 {list(p.hole_classes)}、'
                f'TEL 類別 {list(p.tel_classes)}；分數 ≥ {self.detect.conf_threshold}')
        except Exception as e:  # 模型有問題時節點照樣開著（不要讓 launch 一直重開），只是不送偏角
            self.get_logger().error(f'模型載入失敗，不跑 YOLO：{e}')
            if model is not None:
                model.close()

    # ---------------- 收 ----------------
    def on_pose(self, msg):
        q = msg.pose.orientation  # vision_bridge 只填 z、w（只有車頭角）
        with self.pose_lock:
            self.poses.add(stamp_sec(msg.header.stamp), msg.pose.position.x, msg.pose.position.y,
                           2.0 * math.atan2(q.z, q.w))

    def on_phase(self, msg):
        self.phase = msg.data
        self.update_subscription()

    def on_aim_target(self, msg):
        if msg.data != self.target:
            self.target = msg.data
            if self.active:
                self.get_logger().info(f'目標 {self.target}')
        self.update_subscription()

    def on_camera_info(self, msg):
        K = Intrinsics.from_k(msg.k, msg.width, msg.height)
        if K != self.K:
            self.get_logger().info(f'相機內參：{K.width}×{K.height}，fx {K.fx:.1f} fy {K.fy:.1f} cx {K.cx:.1f} cy {K.cy:.1f}')
            self.K = K

    @property
    def active(self):
        """現在要不要跑 YOLO。"""
        return self.model is not None and self.phase in SHOOTING_PHASES and 0 <= self.target < NUM_TARGETS

    def update_subscription(self):
        """AIM、SHOOT 時訂閱影像；離開超過 hold_sec 才取消。"""
        if self.active:
            self._inactive_since = None
            if self.image_sub is None:
                if self.image_topic.endswith('/compressed'):
                    self.image_sub = self.create_subscription(CompressedImage, self.image_topic, self.on_compressed, LATEST)
                else:
                    self.image_sub = self.create_subscription(Image, self.image_topic, self.on_image, LATEST)
                self.get_logger().info(f'{self.phase}：開始收影像、跑 YOLO（目標 {self.target}）')
        elif self.image_sub is not None:
            now = time.monotonic()
            if self._inactive_since is None:
                self._inactive_since = now
            elif now - self._inactive_since >= self.hold_sec:
                self.destroy_subscription(self.image_sub)
                self.image_sub = None
                self.get_logger().info(f'{self.phase}：停止收影像')

    def on_image(self, msg):
        if not self.active:
            return
        rgb = image_to_rgb(msg)
        if rgb is None:
            self.get_logger().warning(f'影像格式 {msg.encoding} 不支援（要 rgb8 或 bgr8）', throttle_duration_sec=10.0)
            return
        self.process(rgb, msg.header)

    def on_compressed(self, msg):
        if not self.active:
            return
        bgr = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            self.get_logger().warning(f'壓縮影像解不開（{msg.format}）', throttle_duration_sec=10.0)
            return
        self.process(np.ascontiguousarray(bgr[..., ::-1]), msg.header)

    # ---------------- 跑 YOLO ----------------
    def process(self, rgb, header):
        self._stats['frames'] += 1
        if self.K is None:
            self.get_logger().warning('還沒收到 camera_info，先不跑', throttle_duration_sec=10.0)
            return
        if rgb.shape[:2] != (self.K.height, self.K.width):
            self.get_logger().warning(
                f'影像 {rgb.shape[1]}×{rgb.shape[0]} 跟 camera_info {self.K.width}×{self.K.height} 不一樣，不跑',
                throttle_duration_sec=10.0)
            return
        t = stamp_sec(header.stamp)
        if self.get_clock().now().nanoseconds / 1e9 - t > self.max_age:
            self._stats['too_old'] += 1  # 處理不及（或時間戳不對）的舊影像：算了 vision_bridge 也不會送
            return
        target = self.target
        t0 = time.perf_counter()
        inp, lb = letterbox(rgb, self.input_size, self.crop)
        t1 = time.perf_counter()
        try:
            outs = self.model.infer(inp)
        except RuntimeError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        t2 = time.perf_counter()
        dets = postprocess(outs, self.fmt, lb, self.input_size, (self.K.width, self.K.height), self.detect)
        t3 = time.perf_counter()
        with self.pose_lock:
            pose = self.poses.interpolate(t)
        res = self.selector.measure(dets, self.K, pose, target)
        t4 = time.perf_counter()
        self._stats[res.status] += 1
        if res.sent:
            msg = PointStamped(header=header)
            msg.point.x = float(target)
            msg.point.y = float(res.yaw)
            msg.point.z = float(res.score)
            self.aim_pub.publish(msg)
        latency = self.get_clock().now().nanoseconds / 1e9 - t
        ms = [round((b - a) * 1000, 1) for a, b in ((t0, t1), (t1, t2), (t2, t3), (t3, t4))]
        self._timing.append(ms)
        if res.sent:
            self._latency.append(latency)
        d = {'t': round(t, 3), 'phase': self.phase}
        d.update(res.to_dict())
        d['dets'] = [det.to_list() for det in dets[:20]]
        d['ms'] = ms
        d['latency'] = round(latency, 3)
        self.debug_pub.publish(String(data=json.dumps(d, separators=(',', ':'))))
        if self.debug_image_pub is not None:
            self.publish_debug_image(rgb, dets, res, header)

    # ---------------- 除錯 ----------------
    def publish_debug_image(self, rgb, dets, res, header):
        self._debug_skip = (self._debug_skip + 1) % 3  # 每 3 幀送一張（約 10 Hz）
        if self._debug_skip:
            return
        img = np.ascontiguousarray(rgb).copy()
        matched = {i: t for t, i in res.matches.items()}
        for i, d in enumerate(dets):
            color = (255, 0, 0) if matched.get(i) == res.target else (0, 255, 0) if i in matched else (160, 160, 160)
            cv2.rectangle(img, (int(d.x1), int(d.y1)), (int(d.x2), int(d.y2)), color, 2 if color[0] == 255 else 1)
            cv2.putText(img, f'{d.score:.2f}', (int(d.x1), int(d.y1) - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1)
        if res.pred is not None and self.K is not None:  # 照位姿預測的洞（＋整體平移）：黃色小圓
            ok = np.isfinite(res.pred[:, 0])
            if ok.any():
                az, el = level_angles(res.pred[ok, 0], res.pred[ok, 1], self.K, self.mount)
                for a, e in zip(az + res.shift[0], el + res.shift[1]):
                    u, v = level_to_pixel(a, e, self.K, self.mount)
                    if 0 <= u < self.K.width and 0 <= v < self.K.height:
                        cv2.circle(img, (int(u), int(v)), 4, (255, 255, 0), 1)
        text = f'{res.status}  target {res.target}'
        if res.yaw is not None:
            text += f'  yaw {np.degrees(res.yaw):+.2f} deg (pose {np.degrees(res.pred_yaw):+.2f})'
        cv2.putText(img, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        self.debug_image_pub.publish(rgb_to_image(img, header))

    def report(self):
        """每 5 秒（有跑的時候）：收到幾張、每種結果幾幀、各段時間的中位數、拍照到送出。"""
        frames = self._stats.pop('frames', 0)
        if frames:
            stats = '、'.join(f'{k} {n}' for k, n in self._stats.most_common())
            text = f'過去 {REPORT_SEC:.0f} 秒：影像 {frames} 張（{stats or "都沒跑"}）'
            if self._timing:
                med = [statistics.median(col) for col in zip(*self._timing)]
                text += f'；前處理 {med[0]:.1f}、NPU {med[1]:.1f}、後處理 {med[2]:.1f}、選框 {med[3]:.1f} ms'
            if self._latency:
                text += f'；拍照到送出 {statistics.median(self._latency) * 1000:.0f} ms（中位數）'
            self.get_logger().info(text)
        elif self.active and self.image_sub is not None:
            self.get_logger().warning(f'{REPORT_SEC:.0f} 秒沒收到影像（{self.image_topic}）：相機沒接、或 realsense 節點沒開')
        self._stats.clear()
        self._timing.clear()
        self._latency.clear()

    def remind_no_model(self):
        if self.model is None and self.phase in SHOOTING_PHASES:
            self.get_logger().warning('沒有可用的 YOLO 模型（yolo_aim.yaml 的 model_path）：不送偏角，roboRIO 只用幾何目標角')

    def _spin_poses(self):
        try:
            self.pose_executor.spin()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass

    def close(self):
        self.pose_executor.shutdown(timeout_sec=1.0)
        self.pose_node.destroy_node()
        if self.model is not None:
            self.model.close()


def main(args=None):
    rclpy.init(args=args)
    node = YoloAim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
