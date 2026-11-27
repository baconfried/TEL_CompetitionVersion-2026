"""假的 led_detector＋yolo_aim：還沒有相機時，測 vision_bridge 和 roboRIO 收不收得到。

  ros2 run tel_vision_bridge fake_vision --ros-args -p cell:=1

每場開始（/tel/match_id 變了）先送 −1，cell_delay_sec 秒後送 cell（-p cell:=-1 = 一直判斷不出來）。
/tel/phase 是 AIM、SHOOT 時，以 aim_hz 送 /tel/aim_target 那一格的偏角（小幅擺動），時間戳是 latency_sec 秒前
（模擬拍照到算完的延遲）。送的格式跟第 3、4 部分的節點一樣（見 vision_bridge.py 開頭的約定）。
"""

import math

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Int8, Int32, String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


class FakeVision(Node):

    def __init__(self):
        super().__init__('fake_vision')
        self.cell = self.declare_parameter('cell', 1).value
        self.cell_delay = self.declare_parameter('cell_delay_sec', 1.5).value
        aim_hz = self.declare_parameter('aim_hz', 30.0).value
        self.latency = Duration(seconds=self.declare_parameter('latency_sec', 0.03).value)
        self.phase = None
        self.match_id = 0
        self.aim_target = -1
        self._cell_timer = None
        self.led_pub = self.create_publisher(Int8, '/tel/vision/designated', 10)
        self.aim_pub = self.create_publisher(PointStamped, '/tel/vision/aim', 30)
        self.create_subscription(String, '/tel/phase', self.on_phase, LATCHED)
        self.create_subscription(Int32, '/tel/match_id', self.on_match, LATCHED)
        self.create_subscription(Int32, '/tel/aim_target', self.on_aim_target, LATCHED)
        self.create_timer(1.0 / aim_hz, self.send_aim)
        self.get_logger().info(f'假的 LED／YOLO：每場送 -1，{self.cell_delay} s 後送 {self.cell}')

    def on_phase(self, msg):
        self.phase = msg.data

    def on_aim_target(self, msg):
        self.aim_target = msg.data

    def on_match(self, msg):
        if msg.data == self.match_id or msg.data <= 0:
            return
        self.match_id = msg.data
        self.led_pub.publish(Int8(data=-1))
        if self._cell_timer is not None:
            self._cell_timer.cancel()
        self._cell_timer = self.create_timer(self.cell_delay, self.send_cell)
        self.get_logger().info(f'第 {self.match_id} 場：送 -1')

    def send_cell(self):
        self._cell_timer.cancel()
        self.led_pub.publish(Int8(data=int(self.cell)))
        self.get_logger().info(f'第 {self.match_id} 場：送指定格 {self.cell}')

    def send_aim(self):
        if self.phase not in ('AIM', 'SHOOT') or self.aim_target < 0:
            return
        now = self.get_clock().now()
        msg = PointStamped()
        msg.header.stamp = (now - self.latency).to_msg()
        msg.header.frame_id = 'camera'
        msg.point.x = float(self.aim_target)
        msg.point.y = 0.01 * math.sin(2 * math.pi * 0.5 * now.nanoseconds / 1e9)
        self.aim_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FakeVision()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
