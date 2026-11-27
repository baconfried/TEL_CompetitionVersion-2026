"""nav_bridge：roboRIO 的 NetworkTables（pyntcore）↔ 這片 Pi 上的 ROS 2。

NT（格式見 TEL-RIO/ORANGE_PI_NT.md）           ROS（只在這片 Pi 上，ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST）
  送 /pi/heartbeat          10 Hz 每次加一
  送 /pi/lidar/pose         ← /amcl_pose               geometry_msgs/PoseWithCovarianceStamped（AMCL，frame map）
  送 /pi/nav/cmd_vel        ← /cmd_vel                 geometry_msgs/Twist（Nav2 的 velocity_smoother；參數
                                                       cmd_vel_topic、cmd_vel_stamped）
  送 /pi/nav/status         ↔ navigate_to_pose         nav2_msgs/action/NavigateToPose（Nav2 的 bt_navigator）
  收 /rio/nav/goal          →
  送 /pi/opponents          ← /tel/opponents           std_msgs/Float64MultiArray（對手追蹤，第 5 部分；格式見下面）
  收 /rio/odom              → /odom                    nav_msgs/Odometry（odom → base_link，twist 是車身座標）
                            → /tf                      odom → base_link（參數 publish_tf）
  收 /rio/initial_pose      → /initialpose             geometry_msgs/PoseWithCovarianceStamped（frame map，σ 小）
                              /initialpose             AIM 開始時再發一次：最近的 AMCL 位姿＋σ 3 cm、0.02 rad，讓粒子
                                                       重新散開（參數 respread_phases，見下面「給第 3–5 部分的約定」）
  收 /rio/pose              → /initialpose             AMCL 重開（或這片 Pi 重開機）後、比賽中：用 roboRIO 融合後的位姿重設
                                                       AMCL（amcl_watch.py；見下面「給第 3–5 部分的約定」）
  收 /rio/phase             → /tel/phase               std_msgs/String：階段（DISABLED、IDLE、DRIVE、AIM、SHOOT、DONE）
                            → /tel/half                std_msgs/String：FIRST／SECOND
                            → /tel/match_id            std_msgs/Int32：每場開始加一（0 = 開機後還沒開始過）
                            → request_nomotion_update  std_srvs/Empty（AMCL）：AIM、SHOOT 時 10 Hz 呼叫
                              /tel/nav/goal            std_msgs/Float64MultiArray：收到的 /rio/nav/goal 原樣（rosbag 用）
                              /tel/nav/status          std_msgs/Float64MultiArray：送出的 /pi/nav/status
                              /tel/nav/cmd_vel         std_msgs/Float64MultiArray：送出的 /pi/nav/cmd_vel
                              /tel/server_time_offset  std_msgs/Float64，1 Hz：NT server 時間 − ROS 時間（秒），rosbag 對齊用
                              /tel/nt_connected        std_msgs/Bool，1 Hz
                              /tel/server_time_resync  std_msgs/String（JSON），1 Hz：重新對時的狀態（nt_time.py 的
                                                       ServerTimeResync.status）

/tel/phase、/tel/half、/tel/match_id、/tel/nav/status 是 latched（TRANSIENT_LOCAL）：晚開的節點也拿得到目前的值，
訂閱的 QoS 也要設 TRANSIENT_LOCAL 才收得到。

時間：roboRIO → Pi 的時間（/rio/odom、/rio/initial_pose）換成 ROS 時間戳 = 現在的 ROS 時間 −（NT server 現在 − 陣列裡的
時間）；Pi → roboRIO 的擷取時間 = NT server 現在 −（現在的 ROS 時間 − header.stamp）。NT server 時間用 nt_time.py
重新對時修正過的（每 30 s 開一個短暫的 client tel-nav-sync）。還沒跟 roboRIO 對好時不送帶時間的資料。

目標點、取消、狀態、速度指令要填的編號：nav_goal.py（GoalTracker）。跟 roboRIO 斷線時目標作廢、Nav2 停下來。
開賽重設起點（/rio/initial_pose）之後，目標先留著，等 AMCL 套用新的起點、清掉兩個 costmap 再送給 Nav2（reset_gate.py，第 6 部分
11/12：從左邊起始框出發時第一段會規劃失敗；參數 reset_hold_sec（0 = 不等，nav.launch.py 在沒開 AMCL 時設 0）、
clear_costmaps）。

給第 3–5 部分的約定：
  /amcl_pose：AMCL 的 header.stamp 就是這一圈掃描的時間戳。sllidar_ros2 蓋的約是一圈的開始，第 3 部分的 scan_stamp
    改成一圈的中間（AMCL 整圈對地圖，對到的是一圈中間的位置；見 tel_nav_bringup/scan_timing.py），所以這裡直接用。
    σ 從共變異數的 x、y、yaw 開根號；時間戳超過 0.5 s 前的不送。
  /cmd_vel：Jazzy 的 Nav2 預設 Twist；改成 TwistStamped（enable_stamped_cmd_vel）的話 cmd_vel_stamped:=true。
    只轉送「現在的目標、Nav2 已經接受、還沒失敗」時收到的；每一筆馬上 flush。不要直接接馬達。
  /tel/opponents：data = [這一圈掃描的時間戳（ROS 時間，秒，stamp.sec + stamp.nanosec / 1e9）, 然後每台對手 id, x, y,
    vx, vy, moving(0/1)]（map 座標，m、m/s）。nav_bridge 把第一個數換成 NT server 時間後送 /pi/opponents。
    沒有對手時送只有時間的一個數。只在下半場（/tel/half = SECOND）送。
  AMCL 在根 namespace：服務是 /request_nomotion_update（參數 nomotion_service）、訂閱 /initialpose。
  重新散開（第 3 部分，11/10）：停著時 nomotion 更新不加雜訊，粒子縮在一起，停下來那一刻的誤差一直留著。階段剛變成
    respread_phases（預設 AIM；空字串 = 不做）時，用最近的 /amcl_pose（1 s 內的）、時間戳照它的、σ respread_sigma_xy／
    respread_sigma_theta 發 /initialpose，接下來 10 Hz 的 nomotion 會收到掃描最符合的地方。
  AMCL 重開（第 3 部分，11/10）：AMCL 重開後從 amcl.yaml 的起始框開始。nav_bridge 每 0.5 s 問 /amcl/get_state（參數
    amcl_node），AMCL 剛變成 active 時：比賽中先不送 /amcl_pose；等 AMCL 跟上（送出夠新的 /amcl_pose，或停著 2 s）、這場
    開始超過 1 s，用 /rio/pose（0.5 s 內的，用里程計推到最新的時間）、σ rio_pose_sigma_xy／rio_pose_sigma_theta（再照速度
    加大）發 /initialpose；之後 AMCL 跟 /rio/pose 連續 3 筆對得上（15 cm、5°）才開始送，5 s 還對不上就照常送。開賽前開好的
    話等 /rio/initial_pose。判斷和原因在 amcl_watch.py。參數 reset_from_rio_pose:=false 關掉重設（照樣不送錯的位姿）。
"""

import json
import math
import time

import rclpy
from action_msgs.msg import GoalStatus
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, Float64, Float64MultiArray, Int32, String
from std_srvs.srv import Empty
from tf2_ros import TransformBroadcaster

from . import amcl_watch
from .amcl_watch import AmclWatch, OdomBuffer, pose_difference, reset_sigmas
from .convert import (initial_pose_covariance, parse_phases, quaternion_to_yaw, respread_due, sigmas_from_covariance,
                      split_opponents, yaw_to_quaternion)
from .match_state import MatchTracker
from .nav_goal import ABORTED, CANCELED, STATUS_NAMES, SUCCEEDED, GoalTracker
from .nt_link import CLIENT_NAME, RESYNC_CLIENT_NAME, NavNtLink
from .reset_gate import DEFAULT_CLEAR_SEC, ResetGate

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

# 量測的時間戳的合理範圍（現在的 ROS 時間 − header.stamp，秒）：太舊、或時間戳沒填（0）的不送
MAX_MEASUREMENT_AGE_SEC = 0.5
MIN_MEASUREMENT_AGE_SEC = -0.05
# /rio/initial_pose 比這個舊就不用（roboRIO 開賽時才送一次；舊的是重連時 NT 重送的）
MAX_INITIAL_POSE_AGE_SEC = 1.0
NOMOTION_PHASES = ('AIM', 'SHOOT')
# 重新散開 AMCL 的粒子時，最近的 AMCL 位姿最多多舊（時間戳到現在，秒）
MAX_RESPREAD_AGE_SEC = 1.0
AMCL_STATE_PERIOD_SEC = 0.5  # 多久問一次 AMCL 的 lifecycle 狀態
AMCL_STATE_TIMEOUT_SEC = 2.0  # 問了這麼久沒回應就當作 AMCL 不在
STATS_PERIOD_SEC = 30.0
# Nav2 清整個 costmap 的服務（開賽重設起點後清掉假障礙物，reset_gate.py）
CLEAR_COSTMAP_SERVICES = ('/global_costmap/clear_entirely_global_costmap', '/local_costmap/clear_entirely_local_costmap')
# 100 Hz 的 poll_odom 隔這麼久才被叫到：nav_bridge 停住了（/odom、TF、速度指令、位姿都會晚），WARN（11/10 加的：e2e_test.sh
# 偶爾量到 200–400 ms 的延遲，用來找是什麼時候停的）
LAG_WARN_SEC = 0.1


class NavBridge(Node):

    def __init__(self):
        super().__init__('nav_bridge')
        self.server = self.declare_parameter('nt_server', '10.69.98.2').value
        cmd_vel_topic = self.declare_parameter('cmd_vel_topic', '/cmd_vel').value
        cmd_vel_stamped = self.declare_parameter('cmd_vel_stamped', False).value
        self.action_name = self.declare_parameter('nav2_action', 'navigate_to_pose').value
        nomotion_service = self.declare_parameter('nomotion_service', '/request_nomotion_update').value
        self.publish_tf = self.declare_parameter('publish_tf', True).value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.odom_frame = self.declare_parameter('odom_frame', 'odom').value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        # /initialpose 的 σ：起點已知，給小一點（AMCL 的粒子不會撒太開）
        self.init_sigma_xy = self.declare_parameter('initial_pose_sigma_xy', 0.05).value
        self.init_sigma_theta = self.declare_parameter('initial_pose_sigma_theta', 0.05).value
        # 階段剛變成這些時重新散開 AMCL 的粒子（逗號分開；空字串 = 不做）和用的 σ
        self.respread_phases = parse_phases(self.declare_parameter('respread_phases', 'AIM').value)
        self.respread_sigma_xy = self.declare_parameter('respread_sigma_xy', 0.03).value
        self.respread_sigma_theta = self.declare_parameter('respread_sigma_theta', 0.02).value
        # AMCL 重開後用 roboRIO 的 /rio/pose 重設（amcl_watch.py）
        amcl_node = self.declare_parameter('amcl_node', 'amcl').value
        self.reset_from_rio_pose = self.declare_parameter('reset_from_rio_pose', True).value
        self.rio_pose_sigma_xy = self.declare_parameter('rio_pose_sigma_xy', 0.05).value
        self.rio_pose_sigma_theta = self.declare_parameter('rio_pose_sigma_theta', 0.05).value
        # 開賽重設起點後先等 AMCL 套用、清 costmap 再送目標（reset_gate.py；第 6 部分）。0 = 不等（沒開 AMCL 時，nav.launch.py 設）
        reset_hold_sec = self.declare_parameter('reset_hold_sec', 0.35).value
        clear_services = CLEAR_COSTMAP_SERVICES if self.declare_parameter('clear_costmaps', True).value else []

        self.nt = NavNtLink(self.server)
        self.goals = GoalTracker()
        self.match = MatchTracker()
        self._nt_connected = False
        self._handles = {}  # Goal → Nav2 的 goal handle
        self._last_odom_ns = 0
        self._nomotion_future = None
        self._nomotion_sent = 0.0
        self._last_amcl = None  # 最近一筆數值正常的 /amcl_pose（重新散開用）
        self.amcl_watch = AmclWatch()
        self.reset_gate = ResetGate(hold_sec=reset_hold_sec, clear_sec=DEFAULT_CLEAR_SEC, clears=len(clear_services))
        self._deferred = None  # reset_gate 擋著時，要送給 Nav2 的目標
        self.odom_buffer = OdomBuffer()
        self._match_started = None  # 這場開始的 time.monotonic()
        self._state_future = None
        self._state_sent = 0.0
        self._last_twist = (0.0, 0.0, 0.0)  # 最新一筆 /rio/odom 的 vx, vy, ω（車身座標）
        self._nav2_seen = False
        self._started = time.monotonic()
        self._stats = dict.fromkeys(('odom', 'lidar', 'lidar_held', 'cmd', 'cmd_dropped', 'opponents', 'nomotion', 'respread',
                                     'amcl_reset', 'lag'), 0)
        self._last_poll = None
        self._stats_since = time.monotonic()

        self.odom_pub = self.create_publisher(Odometry, '/odom', 50)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.phase_pub = self.create_publisher(String, '/tel/phase', LATCHED)
        self.half_pub = self.create_publisher(String, '/tel/half', LATCHED)
        self.match_pub = self.create_publisher(Int32, '/tel/match_id', LATCHED)
        self.goal_echo_pub = self.create_publisher(Float64MultiArray, '/tel/nav/goal', 10)
        self.status_pub = self.create_publisher(Float64MultiArray, '/tel/nav/status', LATCHED)
        self.cmd_echo_pub = self.create_publisher(Float64MultiArray, '/tel/nav/cmd_vel', 20)
        self.offset_pub = self.create_publisher(Float64, '/tel/server_time_offset', 10)
        self.connected_pub = self.create_publisher(Bool, '/tel/nt_connected', 10)
        self.resync_pub = self.create_publisher(String, '/tel/server_time_resync', 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl_pose, 10)
        self.create_subscription(TwistStamped if cmd_vel_stamped else Twist, cmd_vel_topic, self.on_cmd_vel, 10)
        self.create_subscription(Float64MultiArray, '/tel/opponents', self.on_opponents, 10)
        self.nav_client = ActionClient(self, NavigateToPose, self.action_name)
        self.nomotion_client = self.create_client(Empty, nomotion_service)
        self.clear_clients = [self.create_client(ClearEntireCostmap, n) for n in clear_services]
        self.amcl_state_client = self.create_client(GetState, f'/{amcl_node.strip("/")}/get_state')
        self._amcl_name = amcl_node.strip('/').split('/')[-1]
        self.match_pub.publish(Int32(data=0))
        self.status_pub.publish(Float64MultiArray(data=[0.0, 0.0]))

        self.create_timer(0.01, self.poll_odom)
        self.create_timer(0.02, self.poll_nt)
        self.create_timer(0.1, self.nt.send_heartbeat)
        self.create_timer(0.1, self.poll_nomotion)
        self.create_timer(AMCL_STATE_PERIOD_SEC, self.poll_amcl_state)
        self.create_timer(0.1, self.poll_amcl_reset)
        self.create_timer(0.1, self.poll_resync)
        self.create_timer(1.0, self.publish_status)
        self.get_logger().info(
            f'連 roboRIO：NT server {self.server}，client 名稱 {CLIENT_NAME}；Nav2：{self.action_name}，'
            f'速度指令：{cmd_vel_topic}（{"TwistStamped" if cmd_vel_stamped else "Twist"}）')

    def close(self):
        self.nt.close()

    # ---------------- roboRIO → ROS ----------------
    def poll_odom(self):
        now = time.monotonic()
        if self._last_poll is not None and now - self._last_poll > LAG_WARN_SEC:
            self._stats['lag'] += 1
            self.get_logger().warning(f'nav_bridge 停了 {(now - self._last_poll) * 1000:.0f} ms（100 Hz 的迴圈晚到：/odom、TF、'
                                      f'速度指令、位姿都晚了）')
        self._last_poll = now
        samples = self.nt.read_odom()
        if not samples:
            return
        srv_now = self.nt.clock.server_now()
        ros_now_ns = self.get_clock().now().nanoseconds
        if srv_now is None:
            self.get_logger().warning('還沒跟 roboRIO 對好時，/rio/odom 先不轉', throttle_duration_sec=5.0)
            return
        transforms = []
        for sample in samples:
            if not all(math.isfinite(v) for v in sample):
                self.get_logger().warning(f'/rio/odom 有不是數字的值，丟掉：{sample}', throttle_duration_sec=5.0)
                continue
            x, y, theta, vx, vy, omega, t = sample
            # ROS 時間戳 = 現在的 ROS 時間 − 這筆資料多舊（NT server 現在 − 陣列裡的時間）
            stamp_ns = ros_now_ns - int(round((srv_now - t) * 1e9))
            if stamp_ns <= self._last_odom_ns:
                # 時間沒有往前（重連後時差變了、roboRIO 送了重複的）：TF 不能收同一個或更早的時間
                self.get_logger().warning('/rio/odom 的時間沒有往前，丟掉', throttle_duration_sec=5.0)
                continue
            self._last_odom_ns = stamp_ns
            self.odom_buffer.add(stamp_ns, x, y, theta)
            self._last_twist = (vx, vy, omega)
            _, _, qz, qw = yaw_to_quaternion(theta)
            msg = Odometry()
            msg.header.stamp = Time(nanoseconds=stamp_ns).to_msg()
            msg.header.frame_id = self.odom_frame
            msg.child_frame_id = self.base_frame
            msg.pose.pose.position.x = x
            msg.pose.pose.position.y = y
            msg.pose.pose.orientation.z = qz
            msg.pose.pose.orientation.w = qw
            msg.twist.twist.linear.x = vx
            msg.twist.twist.linear.y = vy
            msg.twist.twist.angular.z = omega
            self.odom_pub.publish(msg)
            self._stats['odom'] += 1
            if self.tf_broadcaster is not None:
                tf = TransformStamped()
                tf.header = msg.header
                tf.child_frame_id = self.base_frame
                tf.transform.translation.x = x
                tf.transform.translation.y = y
                tf.transform.rotation.z = qz
                tf.transform.rotation.w = qw
                transforms.append(tf)
        if transforms:
            self.tf_broadcaster.sendTransform(transforms)

    def poll_nt(self):
        now = time.monotonic()
        connected = self.nt.connected()
        if connected != self._nt_connected:
            self._nt_connected = connected
            if connected:
                self.get_logger().info('連上 roboRIO')
            else:
                old = self.goals.reset()
                self.nt.clear_cmd_vel()
                self.get_logger().warning('跟 roboRIO 斷線（ntcore 會自己重連）' +
                                          (f'：目標 {old.id} 作廢，Nav2 停下來' if old is not None else ''))
        for value in self.nt.read_phases():
            self.on_phase(value)
        for pose in self.nt.read_initial_poses():
            self.on_initial_pose(pose)
        values = self.nt.read_goals()
        if values:
            for v in values:
                self.goal_echo_pub.publish(Float64MultiArray(data=[float(a) for a in v]))
            for event in self.goals.on_nt_goals(values, now):
                self.log_goal_event(event)
        event = self.goals.poll(now)
        if event is not None:
            self.log_goal_event(event)
        self.apply_goal_actions()
        self.poll_reset_gate(now)

    def poll_reset_gate(self, now):
        """開賽重設起點之後（reset_gate.py）：AMCL 套用了（或等太久）→ 清兩個 costmap → 送留著的目標。"""
        step = self.reset_gate.poll(now)
        if step == 'clear':
            g = self.reset_gate
            self.get_logger().info(
                ('AMCL 套用開賽起點了' if g.applied_after is not None else 'AMCL 還沒套用開賽起點')
                + f'（{g.waited(now) * 1000:.0f} ms）：清 costmap')
            for c in self.clear_clients:
                if c.service_is_ready():
                    c.call_async(ClearEntireCostmap.Request()).add_done_callback(lambda f: self.reset_gate.cleared())
                else:
                    self.reset_gate.cleared()
            step = self.reset_gate.poll(now)
        if step == 'release':
            goal, self._deferred = self._deferred, None
            if goal is not None and goal is self.goals.goal and not goal.done:
                self.get_logger().info(f'目標 {goal.id}：等了 {self.reset_gate.waited(now) * 1000:.0f} ms（AMCL、costmap），送給 Nav2')
                self.send_goal(goal)
            elif goal is not None:
                self.log_goal_event(self.goals.on_goal_response(goal, False))  # 等的時候被取消、換掉了：當成沒送

    def on_phase(self, value):
        old_phase, old_half = self.match.phase, self.match.half
        if self.match.update(value):
            self._match_started = time.monotonic()
            self.match_pub.publish(Int32(data=self.match.match_id))
            self.get_logger().info(f'第 {self.match.match_id} 場開始（{self.match.half}）')
        if self.match.half != old_half:
            self.half_pub.publish(String(data=self.match.half))
        if self.match.phase != old_phase:
            self.phase_pub.publish(String(data=self.match.phase))
            self.get_logger().info(f'階段：{self.match.half} {self.match.phase} {self.match.target}'.rstrip())
            if respread_due(old_phase, self.match.phase, self.respread_phases):
                self.respread_amcl()

    def on_initial_pose(self, pose):
        if not all(math.isfinite(v) for v in pose):
            self.get_logger().warning(f'/rio/initial_pose 有不是數字的值，不用：{pose}')
            return
        x, y, theta, t = pose
        age = self.nt.clock.age_of_server_time(t)
        now_ns = self.get_clock().now().nanoseconds
        if age is None or not MIN_MEASUREMENT_AGE_SEC <= age <= MAX_INITIAL_POSE_AGE_SEC:
            # 重連、nav_bridge 重開時 ntcore 會把最後一筆再送一次（開賽時送的）：比賽中拿來重設 AMCL 會把位姿拉回起點
            self.get_logger().warning(
                f'/rio/initial_pose 是舊的（{"不知道多久" if age is None else f"{age:.1f} s"}前，重連時 NT 重送的），不用')
            return
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = Time(nanoseconds=now_ns - int(round(age * 1e9))).to_msg()
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        _, _, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = yaw_to_quaternion(theta)
        msg.pose.covariance = initial_pose_covariance(self.init_sigma_xy, self.init_sigma_theta)
        self.initial_pose_pub.publish(msg)
        self.amcl_watch.initial_pose_applied()
        self.reset_gate.start((x, y, theta), time.monotonic())
        self.get_logger().info(
            f'起始位姿 → /initialpose：({x:.3f}, {y:.3f}, {math.degrees(theta):.1f}°)，{age * 1000:.0f} ms 前'
            + ('；目標先等 AMCL 套用、清 costmap 再送 Nav2' if self.reset_gate.holding else ''))

    # ---------------- 目標點 ↔ Nav2 ----------------
    def apply_goal_actions(self):
        """做 GoalTracker 要做的事（送目標、取消），狀態有變就送 /pi/nav/status。"""
        self.sync_status()  # 收到新目標先回「導航中」，再送給 Nav2
        for kind, goal in self.goals.take_actions():
            if kind == 'send' and self.reset_gate.holding:
                self._deferred = goal  # 開賽重設起點後還在等 AMCL、清 costmap（reset_gate.py）：之後在 poll_reset_gate 送
            elif kind == 'send':
                self.send_goal(goal)
            else:
                handle = self._handles.get(goal)
                if handle is not None:
                    handle.cancel_goal_async()
                    self.get_logger().info(f'目標 {goal.id}：叫 Nav2 取消')
        self.sync_status()

    def sync_status(self):
        goal_id, status = self.goals.status
        if self.nt.send_status(goal_id, status):
            self.status_pub.publish(Float64MultiArray(data=[float(goal_id), float(status)]))

    def send_goal(self, goal):
        if not self.nav_client.server_is_ready():
            self.log_goal_event(self.goals.on_goal_response(goal, False))
            self.get_logger().error(f'目標 {goal.id}：Nav2 的 {self.action_name} 沒開，回報失敗（roboRIO 改走直線）')
            return
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = self.map_frame
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = goal.x
        msg.pose.pose.position.y = goal.y
        _, _, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = yaw_to_quaternion(goal.theta)
        future = self.nav_client.send_goal_async(msg)
        future.add_done_callback(lambda f, g=goal: self.on_goal_response(g, f))

    def on_goal_response(self, goal, future):
        try:
            handle = future.result()
        except Exception as e:  # noqa: BLE001（送不出去也要回報失敗）
            self.get_logger().error(f'目標 {goal.id}：送給 Nav2 失敗：{e}')
            handle = None
        accepted = handle is not None and handle.accepted
        if accepted:
            self._handles[goal] = handle
            handle.get_result_async().add_done_callback(lambda f, g=goal: self.on_result(g, f))
        self.log_goal_event(self.goals.on_goal_response(goal, accepted))
        self.apply_goal_actions()

    def on_result(self, goal, future):
        self._handles.pop(goal, None)
        try:
            status = future.result().status
        except Exception:  # noqa: BLE001
            status = GoalStatus.STATUS_UNKNOWN
        result = {GoalStatus.STATUS_SUCCEEDED: SUCCEEDED, GoalStatus.STATUS_CANCELED: CANCELED}.get(status, ABORTED)
        self.log_goal_event(self.goals.on_result(goal, result, time.monotonic()))
        self.apply_goal_actions()

    def log_goal_event(self, event):
        if event is None:
            return
        log = self.get_logger()
        kind, arg = event[0], event[1]
        if kind == 'new':
            log.info(f'新目標 {arg.id}：({arg.x:.3f}, {arg.y:.3f}, {math.degrees(arg.theta):.1f}°) → 導航中，送給 Nav2')
        elif kind == 'cancel':
            log.info(f'roboRIO 取消目標 {arg} → 待命')
        elif kind == 'duplicate':
            log.debug(f'目標 {arg} 重送，不理')
        elif kind == 'stale_cancel':
            log.debug(f'取消目標 {arg}：不是現在的目標，不理')
        elif kind == 'invalid':
            log.warning(f'/rio/nav/goal 格式不對，不理：{arg}', throttle_duration_sec=5.0)
        elif kind == 'accepted':
            log.info(f'目標 {arg.id}：Nav2 接受了')
        elif kind == 'arrived':
            log.info(f'目標 {arg.id}：Nav2 到達 → {STATUS_NAMES[2]}')
        elif kind == 'arrived_hold':
            log.info(f'目標 {arg.id}：Nav2 很快就到了，「導航中」留滿 {self.goals.min_navigating_sec * 1000:.0f} ms 才回報到達')
        elif kind == 'failed':
            log.warning(f'目標 {arg.id}：Nav2 {event[2]} → {STATUS_NAMES[3]}（roboRIO 改走直線）')
        elif kind == 'ignored':
            log.debug(f'目標 {arg.id}（不是現在的目標）：Nav2 {event[2]}')

    # ---------------- ROS → roboRIO ----------------
    def measurement_age(self, stamp, what):
        """現在的 ROS 時間 − header.stamp（秒）；不合理（太舊、沒填）時 log 並回傳 None。"""
        age = (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds / 1e9
        if not MIN_MEASUREMENT_AGE_SEC <= age <= MAX_MEASUREMENT_AGE_SEC:
            self.get_logger().warning(f'{what}的時間戳不對（{age:.3f} s 前），不送', throttle_duration_sec=5.0)
            return None
        return age

    def on_amcl_pose(self, msg):
        if msg.header.frame_id.lstrip('/') != self.map_frame:
            self.get_logger().warning(f'/amcl_pose 的 frame 是 {msg.header.frame_id}，不是 {self.map_frame}，不送',
                                      throttle_duration_sec=5.0)
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if self.reset_gate.holding:
            self.reset_gate.on_amcl((p.x, p.y, quaternion_to_yaw(q.x, q.y, q.z, q.w)), time.monotonic())
        age = self.measurement_age(msg.header.stamp, 'AMCL 位姿')
        if age is None:
            return
        sigmas = sigmas_from_covariance(msg.pose.covariance)
        theta = quaternion_to_yaw(q.x, q.y, q.z, q.w)
        if sigmas is None or not all(math.isfinite(v) for v in (p.x, p.y, theta)):
            self.get_logger().warning('AMCL 位姿有不是數字的值、或共變異數不對，不送', throttle_duration_sec=5.0)
            return
        w = self.amcl_watch
        w.on_amcl_pose(age)
        if w.verifying:
            self.verify_against_rio(msg.header.stamp, (p.x, p.y, theta))
        if not w.forward_ok(self.match.in_match):
            self._stats['lidar_held'] += 1
            self.get_logger().warning('AMCL 剛重開、還沒用 /rio/pose 重設（或 AMCL 不在）：比賽中位姿先不送',
                                      throttle_duration_sec=2.0)
            return
        self._last_amcl = msg
        if self.nt.send_lidar_pose(p.x, p.y, theta, *sigmas, age):
            self._stats['lidar'] += 1
        else:
            self.get_logger().warning('還沒跟 roboRIO 對好時，AMCL 位姿先不送', throttle_duration_sec=5.0)

    def on_cmd_vel(self, msg):
        twist = msg.twist if isinstance(msg, TwistStamped) else msg
        goal_id = self.goals.cmd_goal_id()
        if goal_id is None:
            self._stats['cmd_dropped'] += 1  # 沒有在執行的目標：Nav2 最後的減速、取消後的 0 速度
            return
        v = (twist.linear.x, twist.linear.y, twist.angular.z)
        if not all(math.isfinite(a) for a in v):
            self.get_logger().warning(f'Nav2 的速度指令不是數字，不送：{v}', throttle_duration_sec=5.0)
            return
        t = self.nt.send_cmd_vel(*v, goal_id)
        if t is None:
            self.get_logger().warning('還沒跟 roboRIO 對好時，速度指令先不送', throttle_duration_sec=5.0)
            return
        self._stats['cmd'] += 1
        self.cmd_echo_pub.publish(Float64MultiArray(data=[*v, t, float(goal_id)]))

    def on_opponents(self, msg):
        parsed = split_opponents(msg.data)
        if parsed is None:
            self.get_logger().warning(f'/tel/opponents 格式不對（長度 {len(msg.data)}，要 1 + 6n），不送',
                                      throttle_duration_sec=5.0)
            return
        stamp_sec, opponents = parsed
        age = self.get_clock().now().nanoseconds / 1e9 - stamp_sec
        if not MIN_MEASUREMENT_AGE_SEC <= age <= MAX_MEASUREMENT_AGE_SEC:
            self.get_logger().warning(f'對手資料的時間戳不對（{age:.3f} s 前），不送', throttle_duration_sec=5.0)
            return
        if self.nt.send_opponents(age, opponents):
            self._stats['opponents'] += 1
        else:
            self.get_logger().warning('還沒跟 roboRIO 對好時，對手資料先不送', throttle_duration_sec=5.0)

    # ---------------- AMCL：靜止時也要更新 ----------------
    def poll_nomotion(self):
        """AIM、SHOOT 時 10 Hz 呼叫 AMCL 的 request_nomotion_update（車子不動時 AMCL 不會用新的掃描更新）。"""
        if self.match.phase not in NOMOTION_PHASES:
            return
        now = time.monotonic()
        f = self._nomotion_future
        if f is not None and not f.done():
            if now - self._nomotion_sent < 1.0:
                return  # 上一次還沒回來：不要一直疊上去
            self.nomotion_client.remove_pending_request(f)
        if not self.nomotion_client.service_is_ready():
            self.get_logger().warning(f'AMCL 的 {self.nomotion_client.srv_name} 沒開（第 3 部分），AIM／SHOOT 時不能叫它更新',
                                      throttle_duration_sec=30.0)
            return
        self._nomotion_future = self.nomotion_client.call_async(Empty.Request())
        self._nomotion_sent = now
        self._stats['nomotion'] += 1

    def respread_amcl(self):
        """用最近的 AMCL 位姿（時間戳照它的）、σ respread_sigma_* 發 /initialpose，讓 AMCL 的粒子重新散開。"""
        msg = self._last_amcl
        if msg is None:
            self.get_logger().warning(f'{self.match.phase} 開始：還沒有 AMCL 位姿，不重新散開粒子')
            return
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        if not MIN_MEASUREMENT_AGE_SEC <= age <= MAX_RESPREAD_AGE_SEC:
            self.get_logger().warning(f'{self.match.phase} 開始：最近的 AMCL 位姿是 {age:.2f} s 前，不重新散開粒子')
            return
        out = PoseWithCovarianceStamped()
        out.header = msg.header
        out.pose.pose = msg.pose.pose
        out.pose.covariance = initial_pose_covariance(self.respread_sigma_xy, self.respread_sigma_theta)
        self.initial_pose_pub.publish(out)
        self._stats['respread'] += 1
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.get_logger().info(
            f'{self.match.phase} 開始：AMCL 的粒子重新散開（({p.x:.3f}, {p.y:.3f}, '
            f'{math.degrees(quaternion_to_yaw(q.x, q.y, q.z, q.w)):.1f}°)，{age * 1000:.0f} ms 前，'
            f'σ {self.respread_sigma_xy * 100:.0f} cm、{math.degrees(self.respread_sigma_theta):.1f}°）')

    # ---------------- AMCL 重開：用 roboRIO 的位姿重設 ----------------
    def poll_amcl_state(self):
        """每 0.5 s 問一次 AMCL 的 lifecycle 狀態（amcl_watch.py）。"""
        now = time.monotonic()
        f = self._state_future
        if f is not None and not f.done():
            if now - self._state_sent < AMCL_STATE_TIMEOUT_SEC:
                return
            self.amcl_state_client.remove_pending_request(f)
            self._state_future = None
            self.on_amcl_state(None)
            return
        if not self.amcl_state_client.service_is_ready():
            self.on_amcl_state(None)
            return
        self._state_future = self.amcl_state_client.call_async(GetState.Request())
        self._state_sent = now
        self._state_future.add_done_callback(self._on_state_reply)

    def _on_state_reply(self, future):
        try:
            state = future.result().current_state.id
        except Exception:  # noqa: BLE001（服務在回應前不見了）
            state = None
        self.on_amcl_state(None if state is None else state == State.PRIMARY_STATE_ACTIVE)

    def amcl_identity(self):
        """AMCL 這個程式的身分：/amcl_pose 發布者（節點名稱 amcl_node）的 GID（新的程式會換）；找不到回傳 None。"""
        try:
            infos = self.get_publishers_info_by_topic('/amcl_pose')
        except Exception:  # noqa: BLE001
            return None
        gids = tuple(sorted(bytes(i.endpoint_gid) for i in infos if i.node_name == self._amcl_name))
        return gids or None

    def on_amcl_state(self, active):
        was = self.amcl_watch.active
        if self.amcl_watch.on_state(active, time.monotonic(), self.amcl_identity()):
            self._last_amcl = None
            n = self.amcl_watch.activations
            if self.match.in_match:
                self.get_logger().warning(
                    f'AMCL 開好了（nav_bridge 開起來之後第 {n} 次），比賽中：位姿可能是 amcl.yaml 的起始框，先不送給 roboRIO，'
                    + ('等 /rio/pose 重設' if self.reset_from_rio_pose else '（reset_from_rio_pose:=false，不重設）'))
            else:
                self.get_logger().info(f'AMCL 開好了（nav_bridge 開起來之後第 {n} 次）；開賽時用 /rio/initial_pose')
        elif was is True and self.amcl_watch.active is not True:
            self.get_logger().warning(
                'AMCL 不見了（' + ('不是 active：當掉重開中' if self.amcl_watch.active is False else
                                 f'連續 {amcl_watch.MISS_LIMIT} 次問不到：當掉了，或 DDS 收不到') +
                '）：launch 會重開它，lifecycle_watchdog 會重新啟動；比賽中先不送 /amcl_pose')
        elif was is None and self.amcl_watch.active is True:
            self.get_logger().warning('AMCL 又問得到了，中間沒看到它重開（沒有經過 unconfigured、/amcl_pose 的發布者沒換）：'
                                      '不重設，照常送')

    def rio_pose(self):
        """最新的 /rio/pose：((x, y, θ), ROS 時間戳 ns, 多舊 s)；沒有、還沒對時、不是數字回傳 None。
        時間戳比最新的里程計還新一點時（NT 比 /rio/odom 快）當作最新的里程計的時間。"""
        pose = self.nt.read_pose()
        if pose is None or not all(math.isfinite(v) for v in pose):
            return None
        age = self.nt.clock.age_of_server_time(pose[3])
        if age is None:
            return None
        stamp_ns = self.get_clock().now().nanoseconds - int(round(age * 1e9))
        latest = self.odom_buffer.latest()
        if latest is not None and latest[0] < stamp_ns <= latest[0] + 50_000_000:
            stamp_ns = latest[0]
        return pose[:3], stamp_ns, age

    def verify_against_rio(self, stamp, est):
        """重設之後：AMCL 的位姿跟 /rio/pose（用里程計推到 AMCL 的時間戳）比，連續對得上才開始送。"""
        rio = self.rio_pose()
        if rio is None:
            return
        expected = self.odom_buffer.transport(rio[0], rio[1], Time.from_msg(stamp).nanoseconds)
        if expected is None:
            return
        exy, eth = pose_difference(est, expected)
        if self.amcl_watch.on_compare(exy, eth):
            self.get_logger().info(
                f'AMCL 重設後跟 /rio/pose 對得上了（差 {exy * 100:.1f} cm、{math.degrees(eth):.1f}°）：開始送給 roboRIO')

    def poll_amcl_reset(self):
        """AMCL 剛開好、比賽中：用 /rio/pose（用里程計推到最新的時間）發 /initialpose；重設後確認太久就照常送。"""
        w = self.amcl_watch
        if w.verify_timed_out(time.monotonic()):
            self.get_logger().warning('AMCL 重設後 5 s 還跟 /rio/pose 對不上：照常送給 roboRIO（交給 LidarPoseGate）')
        if not (w.pending and self.reset_from_rio_pose and self.match.in_match):
            return
        rio = self.rio_pose()
        age = None if rio is None else rio[2]
        since = None if self._match_started is None else time.monotonic() - self._match_started
        if not w.reset_due(True, since, age, time.monotonic()):
            if since is not None and since >= w.grace_sec and not (age is not None and age <= w.max_pose_age):
                self.get_logger().warning(
                    f'AMCL 剛開好，但 /rio/pose {"沒有" if age is None else f"是 {age:.2f} s 前的"}：還不能重設',
                    throttle_duration_sec=2.0)
            return
        now_ns = self.get_clock().now().nanoseconds
        (x, y, theta), stamp_ns = self.odom_buffer.propagate(rio[0], rio[1])
        vx, vy, omega = self._last_twist
        sxy, sth = reset_sigmas(self.rio_pose_sigma_xy, self.rio_pose_sigma_theta, math.hypot(vx, vy), omega)
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = Time(nanoseconds=stamp_ns).to_msg()
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        _, _, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = yaw_to_quaternion(theta)
        msg.pose.covariance = initial_pose_covariance(sxy, sth)
        self.initial_pose_pub.publish(msg)
        w.reset_sent(time.monotonic())
        self._stats['amcl_reset'] += 1
        self.get_logger().warning(
            f'AMCL 重開了：用 roboRIO 的 /rio/pose 重設 → ({x:.3f}, {y:.3f}, {math.degrees(theta):.1f}°)'
            f'，σ {sxy * 100:.0f} cm、{math.degrees(sth):.1f}°（/rio/pose 是 {age * 1000:.0f} ms 前，用里程計推到 '
            f'{(now_ns - stamp_ns) / 1e6:.0f} ms 前）；確認跟 /rio/pose 對得上之前先不送')

    # ---------------- 狀態 ----------------
    def publish_status(self):
        connected = self.nt.connected()
        if not connected:
            self.get_logger().warning(f'還沒連上 roboRIO（{self.server}）', throttle_duration_sec=10.0)
        self.connected_pub.publish(Bool(data=connected))
        offset = self.nt.clock.server_minus(self.get_clock().now().nanoseconds / 1e9)
        if offset is not None:
            self.offset_pub.publish(Float64(data=offset))
        status = self.nt.resync_status(time.monotonic())
        if status is not None:
            self.resync_pub.publish(String(data=json.dumps(status)))
        now = time.monotonic()
        if self._nav2_seen is not True:
            if self.nav_client.server_is_ready():
                self._nav2_seen = True
                self.get_logger().info(f'看到 Nav2 的 {self.action_name}')
            elif self._nav2_seen is False and now - self._started > 10.0:
                self._nav2_seen = None  # 只提醒一次
                self.get_logger().warning(f'10 秒還沒看到 Nav2 的 {self.action_name}（第 4 部分）：目標點會直接回報失敗')
        if now - self._stats_since >= STATS_PERIOD_SEC:
            dt = now - self._stats_since
            s = self._stats
            self.get_logger().info(
                f'最近 {dt:.0f} s：odom {s["odom"] / dt:.0f}/s、AMCL 位姿 {s["lidar"] / dt:.1f}/s、'
                f'速度指令 {s["cmd"] / dt:.1f}/s（沒有目標丟掉 {s["cmd_dropped"]}）、對手 {s["opponents"] / dt:.1f}/s、'
                f'nomotion {s["nomotion"]} 次、重新散開 {s["respread"]} 次'
                + (f'、AMCL 重開後重設 {s["amcl_reset"]} 次、先不送的位姿 {s["lidar_held"]} 筆'
                   if s['amcl_reset'] or s['lidar_held'] else '')
                + f'；狀態 {list(self.goals.status)}')
            self._stats = dict.fromkeys(s, 0)
            self._stats_since = now

    def poll_resync(self):
        result = self.nt.poll_resync(time.monotonic())
        if result is None:
            return
        if result['reason'] == 'jump':
            self.get_logger().warning(
                f'NT 重新對時：這次量到差 {result["step_us"] / 1000:+.1f} ms，跟前幾次差太多，不採用')
        elif result['reason'] == 'timeout':
            self.get_logger().warning(f'NT 重新對時：{RESYNC_CLIENT_NAME} 5 s 沒對好時，下次再試',
                                      throttle_duration_sec=600.0)
        else:
            st = self.nt.resync_status(time.monotonic())
            ppm = f'，約 {st["ppm"]:+.1f} ppm' if st['ppm'] is not None else ''
            self.get_logger().info(f'NT 重新對時：累積修正 {st["correction_ms"]:+.1f} ms（連上 {st["since_s"]:.0f} s{ppm}）',
                                   throttle_duration_sec=600.0)


def main(args=None):
    rclpy.init(args=args)
    node = NavBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
