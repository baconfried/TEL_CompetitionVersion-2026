"""假的 Nav2、AMCL、對手追蹤：第 3–5 部分還沒做時，跟 fake_rio 一起測 nav_bridge（e2e_test.sh 一次開好）。

  navigate_to_pose（nav2_msgs/action/NavigateToPose）：照 fake_rio.fake_nav2_travel_sec 開（目標 x < 0 規劃失敗，
      0.3 s 後 ABORTED；否則 x / 2 秒到達），開的時候 20 Hz 發 /cmd_vel（Twist），到了發一次 0 速度再回報成功。
      跟 Nav2 一樣：新目標搶先中止舊的（ABORTED），取消 → CANCELED。
      execute 是 coroutine（每 50 ms await 一次），整個節點用 SingleThreadedExecutor：MultiThreadedExecutor 在 Pi 上
      跟不上 /odom、/tf（各 100 Hz），收到的東西晚好幾秒（11/01）。
  /amcl_pose：10 Hz，固定的位姿和共變異數（fake_rio.FAKE_AMCL_*），時間戳 = 現在 − 0.05 s（掃描的時間）。
  /request_nomotion_update（std_srvs/Empty）：記下每次呼叫的時間。
  /tel/opponents：/tel/half 是 SECOND 時 10 Hz 發固定的兩台對手（fake_rio.FAKE_OPPONENTS），時間戳 = 現在 − 0.08 s。
  收 /odom、/tf、/initialpose、/tel/phase、/tel/half、/tel/match_id，結束時檢查。/initialpose 分兩種：每場開始
  （fake_rio 的起點，σ 0.05）和 AIM 開始時 nav_bridge 重新散開粒子（這裡的假 AMCL 位姿，σ 0.03、0.02 rad）。

--stop-file 檔案：出現時印總結、結束（e2e_test.sh 在 fake_rio 結束後 touch）；有不對的結束碼是 1。
--ready-file 檔案：看到 nav_bridge（/tel/nt_connected、它訂閱了 /cmd_vel）時建立，e2e_test.sh 等這個才開 fake_rio。
--matches、--restart：跟 fake_rio 一樣（對照收到的目標點、/initialpose 的次數、/tel/match_id）。
"""

import argparse
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Bool, Float64MultiArray, Int32, String
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage

from . import fake_rio as rio
from .convert import quaternion_to_yaw, yaw_to_quaternion

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
NOMOTION_PHASES = ('AIM', 'SHOOT')
NOMOTION_GRACE_SEC = 0.15  # 階段剛變的時候，nav_bridge 跟這裡收到 /tel/phase 的先後


class FakeNav2(Node):

    def __init__(self, args):
        super().__init__('fake_nav2')
        self.args = args
        self.done = False
        self.ready = False
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.amcl_pub = self.create_publisher(PoseWithCovarianceStamped, '/amcl_pose', 10)
        self.opp_pub = self.create_publisher(Float64MultiArray, '/tel/opponents', 10)
        self.create_service(Empty, '/request_nomotion_update', self.on_nomotion)
        self.create_subscription(Odometry, '/odom', self.on_odom, 200)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 200)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.on_initial_pose, 10)
        self.create_subscription(String, '/tel/phase', self.on_phase, LATCHED)
        self.create_subscription(String, '/tel/half', self.on_half, LATCHED)
        self.create_subscription(Int32, '/tel/match_id', self.on_match_id, LATCHED)
        self.create_subscription(Bool, '/tel/nt_connected', self.on_connected, 10)
        self.action_server = ActionServer(
            self, NavigateToPose, 'navigate_to_pose', execute_callback=self.execute,
            goal_callback=lambda _: GoalResponse.ACCEPT, cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_timer(0.1, self.publish_amcl)
        self.create_timer(0.1, self.publish_opponents)
        self.create_timer(0.1, self.check_files)
        self._tick_waiters = []
        self.create_timer(0.05, self.on_tick)

        self.current = None  # 正在開的 goal handle（新目標會搶先中止舊的）
        self.half = None
        self.bridge_seen = False
        self.amcl_seq = 0
        self.goals = []  # {'pose': (x, y, θ), 'frame', 'result'}
        self.odom = []  # (收到的 ROS 時間 ns, 時間戳 ns, 值對不對)
        self.tf = []  # odom → base_link 的時間戳 ns
        self.initial_poses = []  # (多舊 s, frame, (x, y, θ), 共變異數對角線)
        self.nomotion = []  # 呼叫的 ROS 時間（秒）
        self.phases = []  # (ROS 時間, 階段)
        self.halves = []
        self.match_ids = []

    def now_sec(self):
        return self.get_clock().now().nanoseconds / 1e9

    def next_tick(self):
        """execute 用：await 這個就等到下一個 50 ms 的 tick（不佔住 executor）。"""
        f = Future()
        self._tick_waiters.append(f)
        return f

    def on_tick(self):
        waiters, self._tick_waiters = self._tick_waiters, []
        for f in waiters:
            f.set_result(None)

    # ---------------- 假的 Nav2 ----------------
    async def execute(self, goal_handle):
        p = goal_handle.request.pose
        q = p.pose.orientation
        pose = (p.pose.position.x, p.pose.position.y, quaternion_to_yaw(q.x, q.y, q.z, q.w))
        rec = {'pose': pose, 'frame': p.header.frame_id, 'result': None}
        self.goals.append(rec)
        self.current = goal_handle
        travel = rio.fake_nav2_travel_sec(pose[0])
        self.get_logger().info(f'目標 ({pose[0]:.2f}, {pose[1]:.2f}, {pose[2]:.2f})：'
                               + ('規劃失敗（地圖外）' if travel is None else f'{travel:.2f} s 後到'))
        start = time.monotonic()
        k = 0
        while rclpy.ok():
            elapsed = time.monotonic() - start
            if self.current is not goal_handle:  # Nav2：被新目標搶先 → ABORTED
                rec['result'] = 'aborted'
                goal_handle.abort()
                break
            if goal_handle.is_cancel_requested:
                self.cmd_pub.publish(Twist())
                rec['result'] = 'canceled'
                goal_handle.canceled()
                break
            if travel is None and elapsed >= rio.NAV2_FAIL_AFTER_SEC:
                rec['result'] = 'aborted'
                goal_handle.abort()
                break
            if travel is not None and elapsed >= travel:
                self.cmd_pub.publish(Twist())  # Nav2 到了會發 0 速度
                rec['result'] = 'succeeded'
                goal_handle.succeed()
                break
            if travel is not None:
                cmd = Twist()
                cmd.linear.x = 1.0
                cmd.linear.y = 0.2 * math.sin(0.3 * k)
                cmd.angular.z = 0.3
                self.cmd_pub.publish(cmd)
            k += 1
            await self.next_tick()
        if self.current is goal_handle:
            self.current = None
        self.get_logger().info(f'目標 ({pose[0]:.2f}, {pose[1]:.2f})：{rec["result"]}')
        return NavigateToPose.Result()

    # ---------------- 假的 AMCL、對手追蹤 ----------------
    def publish_amcl(self):
        msg = PoseWithCovarianceStamped()
        now_ns = self.get_clock().now().nanoseconds
        msg.header.stamp = Time(nanoseconds=now_ns - int(rio.FAKE_SCAN_AGE_SEC * 1e9)).to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x, msg.pose.pose.position.y = rio.FAKE_AMCL_XY
        theta = rio.FAKE_AMCL_THETAS[self.amcl_seq % len(rio.FAKE_AMCL_THETAS)]
        self.amcl_seq += 1
        _, _, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = yaw_to_quaternion(theta)
        sx, sy, st = rio.FAKE_AMCL_SIGMAS
        cov = [0.0] * 36
        cov[0], cov[7], cov[35] = sx * sx, sy * sy, st * st
        cov[1] = cov[6] = 0.0002  # x、y 的相關項（σ 不用它）
        msg.pose.covariance = cov
        self.amcl_pub.publish(msg)

    def publish_opponents(self):
        if self.half != 'SECOND':
            return
        stamp = self.now_sec() - rio.FAKE_OPPONENTS_AGE_SEC
        self.opp_pub.publish(Float64MultiArray(data=[stamp] + [float(v) for v in rio.FAKE_OPPONENTS]))

    def on_nomotion(self, request, response):
        self.nomotion.append(self.now_sec())
        return response

    # ---------------- nav_bridge 發的 ----------------
    def on_odom(self, msg):
        now_ns = self.get_clock().now().nanoseconds
        p, q, tw = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        yaw = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        good = (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link'
                and abs(math.remainder(yaw - p.x, 2 * math.pi)) < 1e-6  # fake_rio：θ = x 包成 −π～π
                and abs(p.y + 0.4 * p.x) < 1e-6  # y = −0.4 x
                and all(abs(a - b) < 1e-9 for a, b in zip((tw.linear.x, tw.linear.y, tw.angular.z), rio.ODOM_TWIST)))
        self.odom.append((now_ns, Time.from_msg(msg.header.stamp).nanoseconds, good))

    def on_tf(self, msg):
        stamps = [Time.from_msg(t.header.stamp).nanoseconds for t in msg.transforms
                  if t.header.frame_id == 'odom' and t.child_frame_id == 'base_link']
        self.tf += stamps

    def on_initial_pose(self, msg):
        age = (self.get_clock().now().nanoseconds - Time.from_msg(msg.header.stamp).nanoseconds) / 1e9
        p, q, c = msg.pose.pose.position, msg.pose.pose.orientation, msg.pose.covariance
        rec = (age, msg.header.frame_id, (p.x, p.y, quaternion_to_yaw(q.x, q.y, q.z, q.w)), (c[0], c[7], c[35]))
        self.initial_poses.append(rec)
        self.get_logger().info(f'/initialpose：{rec[2]}，{age * 1000:.0f} ms 前')

    def on_phase(self, msg):
        self.phases.append((self.now_sec(), msg.data))

    def on_half(self, msg):
        self.half = msg.data
        self.halves.append(msg.data)

    def on_match_id(self, msg):
        self.match_ids.append(msg.data)

    def on_connected(self, msg):
        self.bridge_seen = True

    def check_files(self):
        a = self.args
        if not self.ready and self.bridge_seen and self.count_subscribers('/cmd_vel') > 0:
            self.ready = True
            if a.ready_file:
                open(a.ready_file, 'w').close()
            self.get_logger().info('看到 nav_bridge 了')
        if a.stop_file and os.path.exists(a.stop_file):
            self.done = True

    # ---------------- 總結 ----------------
    def summarize(self):
        ok = True

        def check(cond, text):
            nonlocal ok
            ok &= bool(cond)
            print(('OK  ' if cond else 'NG  ') + text)

        a = self.args
        print('---- 總結（fake_nav2：ROS 這一邊）----')
        odom, tf, goals = self.odom, self.tf, self.goals
        inits, calls, phases = self.initial_poses, self.nomotion, self.phases

        n = len(odom)
        gaps = [(b[0] - a_[0]) / 1e9 for a_, b in zip(odom, odom[1:])]
        flowing = [g for g in gaps if g < 0.5]  # roboRIO 重開機、nav_bridge 重開那段不算
        rate = len(flowing) / sum(flowing) if flowing and sum(flowing) > 0 else 0.0
        # 延遲只算穩定的時候：開頭、和中斷 0.5 s 以上（roboRIO 重開機、nav_bridge 重開）之後 SETTLE_SEC 內不算（剛開的程式第一秒
        # 會停一下，11/10 量到 nav_bridge 重開、連上後停了 335 ms）
        ages, settle_until, prev = [], (odom[0][0] + int(rio.SETTLE_SEC * 1e9)) if odom else 0, None
        for r, s, _ in odom:
            if prev is not None and r - prev > 0.5e9:
                settle_until = r + int(rio.SETTLE_SEC * 1e9)
            prev = r
            if r >= settle_until:
                ages.append((r - s) / 1e9)
        not_forward = sum(1 for a_, b in zip(odom, odom[1:]) if b[1] <= a_[1] and b[0] - a_[0] < 0.5e9)
        bad = sum(1 for *_, g in odom if not g)
        check(n > 0 and bad == 0 and not_forward == 0 and 80.0 <= rate <= 120.0 and ages
              and -0.005 <= min(ages) and max(ages) <= 0.1,
              f'/odom {n} 筆、{rate:.0f}/s：值不對 {bad}、時間戳沒往前 {not_forward}，收到時多舊 '
              f'{min(ages, default=0) * 1000:.0f}～{max(ages, default=0) * 1000:.0f} ms（fake_rio 給 5、15 ms 前）')
        tf_back = sum(1 for x, y in zip(tf, tf[1:]) if y <= x)
        check(abs(len(tf) - n) <= max(5, n // 50) and tf_back == 0,
              f'TF odom → base_link {len(tf)} 筆（/odom {n} 筆），時間戳沒往前 {tf_back}')

        # AIM 開始時 nav_bridge 用最近的 AMCL 位姿重新散開粒子：位置是假 AMCL 的、σ 0.03 m、0.02 rad
        respreads = [r for r in inits if abs(r[2][0] - rio.FAKE_AMCL_XY[0]) < 1e-9
                     and abs(r[2][1] - rio.FAKE_AMCL_XY[1]) < 1e-9]
        inits = [r for r in inits if r not in respreads]
        aim_entries = sum(1 for i, (_, ph) in enumerate(phases) if ph == 'AIM' and (i == 0 or phases[i - 1][1] != 'AIM'))
        bad_respread = [r for r in respreads if r[1] != 'map'
                        or not any(abs(r[2][2] - th) < 1e-9 for th in rio.FAKE_AMCL_THETAS)
                        or any(abs(v - w) > 1e-12 for v, w in zip(r[3], (0.03 ** 2, 0.03 ** 2, 0.02 ** 2)))
                        or not rio.FAKE_SCAN_AGE_SEC - 0.01 <= r[0] <= 0.3]
        check(len(respreads) == aim_entries and not bad_respread,
              f'AIM 開始時重新散開粒子（/initialpose）{len(respreads)} 次（AIM 開始 {aim_entries} 次），不對的 '
              f'{len(bad_respread)}；多舊 ' + '、'.join(f'{r[0] * 1000:.0f}' for r in respreads) + ' ms')
        want_inits = rio.script_match_starts(a.matches, a.restart)
        bad_init = [r for r in inits if r[1] != 'map'
                    or any(abs(x - y) > 1e-9 for x, y in zip(r[2], rio.START_POSE))
                    or any(abs(v - 0.05 ** 2) > 1e-12 for v in r[3])
                    or not 0.08 <= r[0] <= 0.2]
        check(len(inits) == want_inits and not bad_init,
              f'/initialpose {len(inits)} 次（預期 {want_inits}），不對的 {len(bad_init)}；多舊 '
              + '、'.join(f'{r[0] * 1000:.0f}' for r in inits) + f' ms（fake_rio 給 {rio.INITIAL_POSE_AGE_SEC * 1000:.0f} ms 前）')

        def phase_at(t):
            current = None
            for pt, ph in phases:
                if pt > t:
                    break
                current = ph
            return current

        outside = [c for c in calls
                   if phase_at(c) not in NOMOTION_PHASES and phase_at(c - NOMOTION_GRACE_SEC) not in NOMOTION_PHASES]
        rates = []
        for i, (t0, ph) in enumerate(phases):
            if ph not in NOMOTION_PHASES or (i > 0 and phases[i - 1][1] in NOMOTION_PHASES):
                continue
            j = i
            while j + 1 < len(phases) and phases[j + 1][1] in NOMOTION_PHASES:
                j += 1
            t1 = phases[j + 1][0] if j + 1 < len(phases) else self.now_sec()
            if t1 - t0 >= 0.5:
                rates.append(sum(1 for c in calls if t0 <= c <= t1) / (t1 - t0))
        check(calls and not outside and rates and min(rates) >= 7.0,
              f'request_nomotion_update {len(calls)} 次：AIM／SHOOT 時每秒 '
              + '、'.join(f'{r:.1f}' for r in rates) + f' 次，其他階段 {len(outside)} 次')

        want = rio.script_goals(a.matches, a.restart)
        got = [g['pose'] for g in goals]
        same = len(got) == len(want) and all(
            abs(x[0] - y[0]) < 1e-9 and abs(x[1] - y[1]) < 1e-9 and abs(math.remainder(x[2] - y[2], 2 * math.pi)) < 1e-6
            for x, y in zip(got, want))
        check(same and all(g['frame'] == 'map' for g in goals),
              f'NavigateToPose 收到 {len(got)} 個目標（預期 {len(want)} 個，照順序、frame map）')
        wrong = [(g['pose'][0], g['result'], sorted(rio.expected_nav2_result(g['pose'][0]))) for g in goals
                 if g['result'] not in rio.expected_nav2_result(g['pose'][0])]
        results = {}
        for g in goals:
            results[g['result']] = results.get(g['result'], 0) + 1
        check(not wrong, f'Nav2 的結果 {results}' + (f'；不對的（x, 結果, 預期）：{wrong}' if wrong else '')
              + '（重開機時 nav_bridge 取消、換目標時被搶先中止、roboRIO 取消、地圖外規劃失敗）')

        seen = {ph for _, ph in phases}
        want_phases = {'DISABLED', 'DRIVE', 'AIM', 'SHOOT', 'DONE'}
        check(want_phases <= seen, f'/tel/phase 看到 {sorted(seen)}')
        want_match = rio.script_match_starts(a.matches, a.restart)
        # nav_bridge 重開之後從 0 重算（e2e_test.sh 最後會把它關掉重開）：看最大的
        check(self.match_ids and max(self.match_ids) == want_match,
              f'/tel/match_id：{self.match_ids}（最大應該是 {want_match}）')
        if a.matches >= 2:
            check('SECOND' in self.halves, f'/tel/half：{self.halves}')
        return 0 if ok else 1


def main(argv=None):
    rclpy.init(args=argv)
    p = argparse.ArgumentParser(description='假的 Nav2、AMCL、對手追蹤（測 nav_bridge）')
    p.add_argument('--stop-file', default='')
    p.add_argument('--ready-file', default='')
    p.add_argument('--matches', type=int, default=2)
    p.add_argument('--restart', action='store_true')
    args = p.parse_args(remove_ros_args(argv if argv is not None else sys.argv)[1:])
    sys.stdout.reconfigure(errors='replace', line_buffering=True)
    node = FakeNav2(args)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    interrupted = False
    try:
        while rclpy.ok() and not node.done:
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        interrupted = True
    rc = node.summarize() if (args.stop_file and node.done) else (130 if interrupted else 0)
    executor.shutdown(timeout_sec=1.0)
    node.destroy_node()
    rclpy.try_shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
