"""scan_stamp 節點：/scan（sllidar_ros2，時間戳 ≈ 一圈開始）→ /scan_stamped（時間戳改成一圈中間），其他不動。

為什麼、怎麼算見 scan_timing.py。laser_filters 接在後面（/scan_stamped → /scan_filtered）。
參數：fraction（0 開始、0.5 中間、1 結束）、nominal_period（一圈幾秒，C1 預設 10 Hz）。
每 30 秒 INFO 一行：幾圈、時間戳平均往後移多少、一圈幾秒、處理來不及幾次。
"""

import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

from .scan_timing import ScanRestamper

STATS_PERIOD_SEC = 30.0


class ScanStamp(Node):

    def __init__(self):
        super().__init__('scan_stamp')
        fraction = self.declare_parameter('fraction', 0.5).value
        period = self.declare_parameter('nominal_period', 0.1).value
        self.restamper = ScanRestamper(fraction, period)
        # 發布用預設的 reliable：laser_filters、rosbag 不管用哪種 QoS 訂閱都收得到
        self.pub = self.create_publisher(LaserScan, 'scan_stamped', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self._n = 0
        self._shift = 0.0
        self._late = 0
        self._since = time.monotonic()
        self.create_timer(STATS_PERIOD_SEC, self.log_stats)
        self.get_logger().info(f'/scan → /scan_stamped：時間戳改成一圈的 {fraction:.2f}（0 開始、0.5 中間、1 結束）')

    def on_scan(self, msg):
        old = Time.from_msg(msg.header.stamp).nanoseconds
        new = self.restamper.update(old, msg.scan_time)
        msg.header.stamp = Time(nanoseconds=new).to_msg()
        self.pub.publish(msg)
        self._n += 1
        self._shift += (new - old) / 1e9

    def log_stats(self):
        dt = time.monotonic() - self._since
        late = self.restamper.late - self._late
        if self._n:
            self.get_logger().info(
                f'{dt:.0f} s 收到 {self._n} 圈（{self._n / dt:.1f} Hz），時間戳平均往後移 '
                f'{self._shift / self._n * 1000:.1f} ms，一圈 {self.restamper.period * 1000:.1f} ms'
                + (f'，處理來不及 {late} 次' if late else ''))
        self._n, self._shift, self._late, self._since = 0, 0.0, self.restamper.late, time.monotonic()


def main(args=None):
    rclpy.init(args=args)
    node = ScanStamp()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
