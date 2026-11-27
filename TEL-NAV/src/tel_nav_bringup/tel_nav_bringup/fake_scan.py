"""fake_scan：還沒接 LiDAR 時，用場地＋/odom 合成 /scan，測 AMCL（scripts/amcl_test.sh 跟 amcl_test_rio 一起開）。

真實位姿 = OdomModel.true_from_odom(/odom 的位姿)（跟 amcl_test_rio 用一樣的預設值）。每 0.1 s 合成一圈
（scan_sim.Scanner：每一格用它被量到那一刻的位姿，車子在動時一圈裡的點會歪），跟 sllidar_ros2 一樣蓋時間戳（一圈開始
+ 3 ms、scan_time = 一圈 − 3 ms），晚 publish_delay 秒才發（等 /odom 到齊；/rio/odom 經 NT 會晚 10–20 ms）。
LiDAR 的位置、角度讀 config/lidar_mount.yaml（跟靜態 TF 同一個檔）。

也收 /amcl_pose，跟那個時間戳的真實位姿比，每 5 秒 INFO 一行誤差，結束時印總結（檢查、PASS／FAIL 在 amcl_test_rio）。
發 /tel/sim/true_pose（geometry_msgs/PoseStamped，map）：一圈中間的真實位姿，Foxglove 上跟 /amcl_pose 對照、rosbag 會錄到。

第 5 部分（11/11）：參數 scenario（'' = 照舊：scan_sim.CLUTTER_BOXES 一台停著的對手、6 顆球）。'pi_test' = opponent_sim 的
劇本（會動、會停、原地轉的對手 A，只看得到輪子的對手 B，5 顆球；scripts/opponents_test.sh）：劇本時間 = ROS 時間 −
start_file 裡寫的時間（opponents_test_rio 開始時寫；還沒有這個檔時對手停在起點）。每一圈另外發 /tel/sim/opponents
（std_msgs/Float64MultiArray，跟 /tel/opponents 一樣的格式：[一圈中間的時間, 每台 id, x, y, vx, vy, moving]）＝真實位置。
"""

import bisect
import math
import os
import statistics
import sys
from collections import deque

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64MultiArray

from . import opponent_sim, scan_sim
from .scan_sim import OdomModel, Scanner, pose_error

HISTORY_SEC = 3.0
MAX_EXTRAPOLATE_SEC = 0.2
LOG_PERIOD_SEC = 5.0


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class OdomHistory:
    """/odom 的位姿（odom 座標）照時間戳存起來，pose_at(t) 內插；超過最後一筆用最後的速度外插（最多 0.2 s）。"""

    def __init__(self):
        self.t, self.p, self.v = deque(), deque(), deque()

    def add(self, t, pose, twist):
        if self.t and t <= self.t[-1]:
            return
        if self.p:  # θ 展開（內插時不會從 +π 跳到 −π）
            pose = (pose[0], pose[1], self.p[-1][2] + scan_sim.wrap(pose[2] - self.p[-1][2]))
        self.t.append(t)
        self.p.append(pose)
        self.v.append(twist)
        while self.t and self.t[-1] - self.t[0] > HISTORY_SEC:
            self.t.popleft()
            self.p.popleft()
            self.v.popleft()

    def latest(self):
        return self.t[-1] if self.t else None

    def pose_at(self, t):
        if not self.t or t < self.t[0]:
            return None
        if t >= self.t[-1]:
            dt = min(t - self.t[-1], MAX_EXTRAPOLATE_SEC)
            x, y, th = self.p[-1]
            vx, vy, w = self.v[-1]
            c, s = math.cos(th), math.sin(th)
            return (x + (c * vx - s * vy) * dt, y + (s * vx + c * vy) * dt, th + w * dt)
        i = bisect.bisect_right(self.t, t)
        t0, t1 = self.t[i - 1], self.t[i]
        a = (t - t0) / (t1 - t0)
        p0, p1 = self.p[i - 1], self.p[i]
        return tuple(p0[k] + (p1[k] - p0[k]) * a for k in range(3))

    def twist_at(self, t):
        if not self.t:
            return None
        i = min(max(bisect.bisect_right(self.t, t) - 1, 0), len(self.t) - 1)
        return self.v[i]


class FakeScan(Node):

    def __init__(self):
        super().__init__('fake_scan')
        share = get_package_share_directory('tel_nav_bringup')
        mount_file = self.declare_parameter('mount_file', os.path.join(share, 'config', 'lidar_mount.yaml')).value
        self.period = self.declare_parameter('period', 0.1).value
        self.stamp_delay = self.declare_parameter('stamp_delay', scan_sim.STAMP_DELAY_SEC).value
        self.publish_delay = self.declare_parameter('publish_delay', 0.03).value
        noise = self.declare_parameter('noise', scan_sim.DEFAULT_NOISE).value
        dropout = self.declare_parameter('dropout', 0.02).value
        clutter = self.declare_parameter('clutter', True).value
        modules = self.declare_parameter('modules', True).value
        inverted = self.declare_parameter('inverted', False).value
        seed = self.declare_parameter('seed', 0).value
        mfo = self.declare_parameter('map_from_odom', list(scan_sim.DEFAULT_MAP_FROM_ODOM)).value
        scale = self.declare_parameter('odom_scale', scan_sim.DEFAULT_ODOM_SCALE).value
        self.frame = self.declare_parameter('frame_id', 'laser').value
        scenario = self.declare_parameter('scenario', '').value
        self.start_file = self.declare_parameter('start_file', '').value
        self.opponents, balls = opponent_sim.scenario(scenario) if scenario else ([], None)
        self.scenario_epoch = None  # 劇本開始的 ROS 時間（start_file 出現後讀）
        if balls is not None:
            clutter = balls  # 劇本的球；對手由 dynamic 畫

        with open(mount_file, encoding='utf-8') as f:
            m = yaml.safe_load(f)
        mount = (float(m['x']), float(m['y']), float(m['yaw']))
        self.model = OdomModel(tuple(mfo), scale)
        self.scanner = Scanner(mount, clutter=clutter, modules=modules, noise=noise, dropout=dropout,
                               inverted=inverted, seed=seed)
        self.odom = OdomHistory()
        self.errors = []  # (xy, θ, 在動)
        self._log_from = 0
        self.n_scans = 0

        self.scan_pub = self.create_publisher(LaserScan, 'scan', 10)
        self.true_pub = self.create_publisher(PoseStamped, '/tel/sim/true_pose', 10)
        self.opp_truth_pub = self.create_publisher(Float64MultiArray, '/tel/sim/opponents', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 200)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl_pose, 10)
        self.create_timer(self.period, self.tick)
        self.create_timer(LOG_PERIOD_SEC, self.log_errors)
        self.get_logger().info(
            f'合成 /scan：LiDAR 裝在 {mount}（{mount_file}），{1 / self.period:.0f} Hz，雜訊 {noise * 100:.1f} cm、'
            f'掉點 {dropout * 100:.0f}%、{"有" if clutter else "沒有"}對手和球、{"有" if modules else "沒有"}模組；'
            f'odom 在 map 的 {tuple(mfo)}、里程計比例 {scale}'
            + (f'；劇本 {scenario}（{len(self.opponents)} 台對手，從 {self.start_file} 的時間開始）' if scenario else ''))

    def true_pose_at(self, t):
        p = self.odom.pose_at(t)
        return None if p is None else self.model.true_from_odom(p)

    def on_odom(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        p, tw = msg.pose.pose, msg.twist.twist
        self.odom.add(t, (p.position.x, p.position.y, _yaw(p.orientation)),
                      (tw.linear.x, tw.linear.y, tw.angular.z))

    def tick(self):
        now = self.get_clock().now().nanoseconds / 1e9
        rev_end = now - self.publish_delay
        rev_start = rev_end - self.period
        latest = self.odom.latest()
        if latest is None or latest < rev_start - 0.5 or self.odom.pose_at(rev_start) is None:
            self.get_logger().info('等 /odom（nav_bridge 從 /rio/odom 發）', throttle_duration_sec=5.0)
            return

        def pose_at(t):
            return self.true_pose_at(t)

        dynamic = None
        if self.opponents:
            self.check_start_file()
            epoch = self.scenario_epoch

            def dynamic(t):
                tau = 0.0 if epoch is None else max(t - epoch, 0.0)
                segs = []
                for o in self.opponents:
                    segs += o.segments_at(tau)
                return segs
        ranges = self.scanner.scan(pose_at, rev_start, self.period, dynamic=dynamic)
        msg = LaserScan()
        msg.header.stamp = Time(nanoseconds=int(round((rev_start + self.stamp_delay) * 1e9))).to_msg()
        msg.header.frame_id = self.frame
        msg.angle_min = scan_sim.ANGLE_MIN
        msg.angle_max = scan_sim.ANGLE_MAX
        msg.angle_increment = self.scanner.increment
        msg.scan_time = self.period - self.stamp_delay
        msg.time_increment = msg.scan_time / (self.scanner.n - 1)
        msg.range_min = scan_sim.RANGE_MIN
        msg.range_max = scan_sim.RANGE_MAX
        msg.ranges = [float(r) for r in ranges]
        msg.intensities = [47.0 if math.isfinite(r) else 0.0 for r in ranges]
        self.scan_pub.publish(msg)
        self.n_scans += 1

        mid = rev_start + self.period / 2
        p = pose_at(mid)
        t = PoseStamped()
        t.header.stamp = Time(nanoseconds=int(round(mid * 1e9))).to_msg()
        t.header.frame_id = 'map'
        t.pose.position.x, t.pose.position.y = p[0], p[1]
        t.pose.orientation.z, t.pose.orientation.w = math.sin(p[2] / 2), math.cos(p[2] / 2)
        self.true_pub.publish(t)
        if self.opponents:
            tau = 0.0 if self.scenario_epoch is None else max(mid - self.scenario_epoch, 0.0)
            data = [mid]
            for o in opponent_sim.truth(self.opponents, tau):
                data += [float(v) for v in o]
            self.opp_truth_pub.publish(Float64MultiArray(data=data))

    def check_start_file(self):
        if self.scenario_epoch is not None or not self.start_file or not os.path.exists(self.start_file):
            return
        try:
            with open(self.start_file, encoding='utf-8') as f:
                self.scenario_epoch = float(f.read().strip())
            self.get_logger().info(f'劇本開始：ROS 時間 {self.scenario_epoch:.3f}（{self.start_file}）')
        except (OSError, ValueError):
            pass  # 還沒寫完：下一圈再讀

    def on_amcl_pose(self, msg):
        t = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        truth = self.true_pose_at(t)
        if truth is None:
            return
        p = msg.pose.pose
        est = (p.position.x, p.position.y, _yaw(p.orientation))
        exy, eth = pose_error(est, truth)
        tw = self.odom.twist_at(t) or (0.0, 0.0, 0.0)
        self.errors.append((exy, eth, math.hypot(tw[0], tw[1]) > 0.05 or abs(tw[2]) > 0.05))

    def log_errors(self):
        new = self.errors[self._log_from:]
        self._log_from = len(self.errors)
        if new:
            xy = [e[0] for e in new]
            th = [math.degrees(e[1]) for e in new]
            self.get_logger().info(
                f'AMCL 跟真實位姿比（{len(new)} 筆）：xy 中位數 {statistics.median(xy) * 100:.1f} cm、'
                f'最大 {max(xy) * 100:.1f} cm；θ 中位數 {statistics.median(th):.2f}°、最大 {max(th):.2f}°')

    def summary(self):
        print(f'---- fake_scan 總結：發了 {self.n_scans} 圈，收到 /amcl_pose {len(self.errors)} 筆')
        for name, sel in (('全部', lambda e: True), ('停著', lambda e: not e[2]), ('在動', lambda e: e[2])):
            es = [e for e in self.errors if sel(e)]
            if es:
                xy = sorted(e[0] for e in es)
                th = sorted(math.degrees(e[1]) for e in es)
                p95 = xy[min(len(xy) - 1, int(0.95 * len(xy)))]
                print(f'    {name}（{len(es)} 筆）：xy 中位數 {statistics.median(xy) * 100:.1f} cm、95% {p95 * 100:.1f} cm、'
                      f'最大 {xy[-1] * 100:.1f} cm；θ 中位數 {statistics.median(th):.2f}°、最大 {th[-1]:.2f}°')


def main(args=None):
    sys.stdout.reconfigure(errors='replace', line_buffering=True)
    rclpy.init(args=args)
    node = FakeScan()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.summary()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
