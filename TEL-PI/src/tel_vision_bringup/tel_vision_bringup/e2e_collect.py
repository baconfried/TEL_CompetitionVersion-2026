"""端到端測試的紀錄和總結：scripts/e2e_test.sh 開的（不用自己開）。

收 /tel/phase、/tel/match_id（latched）、/tel/vision/designated、/tel/vision/led_debug、/tel/vision/aim、
/tel/vision/aim_debug，每秒記各節點的 CPU、記憶體、溫度、CPU 頻率。
  --out 資料夾裡：每個 topic 都找到送的節點後寫 ready（e2e_test.sh 等到它才開 fake_rio：節點一起開的時候 DDS 找到
  彼此可能要一兩秒，先開 fake_rio 的話第一場會漏記）；看到 fake_rio.done（fake_rio 結束了）就讀 fake_rio.log、
  launch.log，判斷對不對（checks.py），總結印出來、寫到 report.txt，收到的原始資料寫到 data.json。有 NG 時結束碼是 1。
  --mode rio（roboRIO 是筆電上的模擬）：沒有 fake_rio。多收 /tel/nt_connected、/tel/rio_pose（頻率、晚多少），第一場開始時
  寫 match_started（e2e_test.sh --stop-at 從這時算），看到 --stop-file、或比賽開始後又 DISABLED 過 --end-after-disabled 秒
  就收尾。
不訂閱影像（收 1280×720、30 fps 的影像本身就要約三分之一顆核心，會影響量到的 CPU）。
"""

import argparse
import json
import os
import time

import psutil
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, Int8, Int32, String

from . import checks

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
# 記 CPU 的程式（realsense 只有開相機時才有）
PROGRAMS = checks.NODE_PROGRAMS + ('fake_camera', 'fake_rio')
# 這些 topic 都有節點在送，才算開好了（vision_bridge、led_detector、yolo_aim、fake_camera）
READY_TOPICS = ('/tel/phase', '/tel/match_id', '/tel/vision/designated', '/tel/vision/led_debug',
                '/tel/vision/aim', '/tel/vision/aim_debug', '/camera/camera/color/image_raw')


class Collector(Node):

    def __init__(self, rio=False):
        super().__init__('e2e_collect')
        self.phase = None
        self.phase_changes = []  # (t, 階段)
        self.match_changes = []  # (t, match_id)
        self.designated = []     # (t, 值)
        self.led_debug = []      # (t, dict)
        self.aim_debug = []      # (t, dict)
        self.aims = []           # (t, 目標編號, 偏角)
        self.samples = []        # 每秒一筆，見 checks.cpu_section
        self.nt_connected = []   # (t, bool)：rio 模式
        self.pose_delays = []    # (t, 收到時的 ROS 時間 − header.stamp)：rio 模式
        self.match_started = None
        self.procs = {}
        self.create_subscription(String, '/tel/phase', self.on_phase, LATCHED)
        self.create_subscription(Int32, '/tel/match_id', self.on_match_id, LATCHED)
        self.create_subscription(Int8, '/tel/vision/designated', self.on_designated, 10)
        self.create_subscription(String, '/tel/vision/led_debug', self.on_led_debug, 50)
        self.create_subscription(String, '/tel/vision/aim_debug', self.on_aim_debug, 50)
        self.create_subscription(PointStamped, '/tel/vision/aim', self.on_aim, 50)
        if rio:
            self.create_subscription(Bool, '/tel/nt_connected', self.on_nt_connected, 10)
            self.create_subscription(PoseStamped, '/tel/rio_pose', self.on_rio_pose, 50)
        psutil.cpu_percent(None)
        self.create_timer(1.0, self.sample)

    def on_phase(self, msg):
        self.phase = msg.data
        self.phase_changes.append((time.monotonic(), msg.data))

    def on_match_id(self, msg):
        self.match_changes.append((time.monotonic(), msg.data))
        if msg.data > 0 and self.match_started is None:
            self.match_started = time.monotonic()

    def on_nt_connected(self, msg):
        self.nt_connected.append((time.monotonic(), msg.data))

    def on_rio_pose(self, msg):
        delay = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        self.pose_delays.append((time.monotonic(), delay))

    def on_designated(self, msg):
        self.designated.append((time.monotonic(), msg.data))

    def on_led_debug(self, msg):
        self.led_debug.append((time.monotonic(), json.loads(msg.data)))

    def on_aim_debug(self, msg):
        self.aim_debug.append((time.monotonic(), json.loads(msg.data)))

    def on_aim(self, msg):
        self.aims.append((time.monotonic(), int(round(msg.point.x)), msg.point.y))

    def sample(self):
        usage, rss, seen = {}, {}, set()
        for p in psutil.process_iter(['pid', 'cmdline']):
            name = checks.program_name(p.info['cmdline'] or [])
            if name not in PROGRAMS:
                continue
            pid = p.info['pid']
            seen.add(pid)
            if pid not in self.procs:
                self.procs[pid] = p
                p.cpu_percent(None)  # 第一次只是開始算，下一秒才有值
                continue
            try:
                usage[name] = usage.get(name, 0.0) + self.procs[pid].cpu_percent(None)
                rss[name] = rss.get(name, 0.0) + self.procs[pid].memory_info().rss / 2**20
            except psutil.Error:
                pass
        for pid in set(self.procs) - seen:
            del self.procs[pid]
        self.samples.append((time.monotonic(), self.phase, usage, psutil.cpu_percent(None),
                             checks.read_temps(), checks.read_cpufreq(), rss))


def read_text(path):
    try:
        with open(path, encoding='utf-8', errors='replace') as f:
            return f.read()
    except OSError:
        return ''


def build_report(c, args, end, end_wall, note=''):
    """end：停止收集的 time.monotonic()；end_wall：同一刻的系統時間（launch.log 的時間戳）。"""
    r = checks.Report()
    r.title(f'端到端測試：{args.title or args.mode}{note}')
    matches = checks.split_matches(c.match_changes, c.phase_changes, end)
    rio = args.mode == 'rio'
    if rio:
        checks.rio_section(r, c.nt_connected, c.pose_delays, c.phase_changes, matches)
        # 節點的 log 只看到最後一次連著 roboRIO 的時候（之後的斷線是筆電的模擬結束、或 --stop-at 停掉造成的）
        up = [t for t, ok in c.nt_connected if ok]
        if up:
            end_wall = min(end_wall, time.time() - (time.monotonic() - up[-1]) + 0.5)
    else:
        checks.fake_rio_section(r, read_text(os.path.join(args.out, 'fake_rio.log')))
    checks.led_section(r, c.designated, matches, args.cell, args.every_match, c.led_debug, skip_no_drive=rio)
    if rio and not any(p in checks.SHOOTING_PHASES for _, p in c.phase_changes):
        r.section('YOLO（/tel/vision/aim_debug、/tel/vision/aim）')
        r.info('vision_bridge 沒看到 AIM／SHOOT（--stop-at 在開到射擊點之前就停掉了），YOLO 沒跑是對的')
    else:
        checks.yolo_section(r, c.aim_debug, c.aims, c.phase_changes, args.mode in ('yolo', 'rio'), args.yaw_error)
    checks.launch_log_section(r, read_text(os.path.join(args.out, 'launch.log')), args.fps, until=end_wall)
    checks.cpu_section(r, c.samples, checks.passive_trip(), order=PROGRAMS)
    r.section(r.tally())
    return r


def match_over(c, wait):
    """rio 模式：比賽開始過、之後 /tel/phase 是 DISABLED 已經 wait 秒（筆電的模擬跑完了）。"""
    if wait <= 0 or c.match_started is None or c.phase != 'DISABLED' or not c.phase_changes:
        return False
    t_disabled = c.phase_changes[-1][0]
    return t_disabled > c.match_started and time.monotonic() - t_disabled >= wait


def main(argv=None):
    p = argparse.ArgumentParser(description='端到端測試的紀錄和總結（scripts/e2e_test.sh 開的）')
    p.add_argument('--mode', choices=('led', 'yolo', 'rio'), required=True)
    p.add_argument('--cell', type=int, default=2, help='fake_camera 亮哪一格（-1 = 都不亮）')
    p.add_argument('--every-match', action='store_true', help='每一場到 AIM 時都要判斷出來（fake_rio --aim-pose）')
    p.add_argument('--yaw-error', type=float, default=0.0, help='fake_camera 的 yaw_error_deg')
    p.add_argument('--fps', type=float, default=30.0, help='fake_camera 的 fps')
    p.add_argument('--max-duration', type=float, default=600.0)
    p.add_argument('--out', default='.', help='寫 ready、等 fake_rio.done 的資料夾；fake_rio.log、launch.log 在這裡，'
                                              'report.txt、data.json 也寫到這裡')
    p.add_argument('--stop-file', default='', help='看到這個檔案就收尾（預設 --out 的 fake_rio.done）')
    p.add_argument('--end-after-disabled', type=float, default=0.0,
                   help='rio：比賽開始後又 DISABLED 這麼多秒就收尾（0 = 不看）')
    p.add_argument('--title', default='')
    args = p.parse_args(argv)
    ready_file = os.path.join(args.out, 'ready')
    started_file = os.path.join(args.out, 'match_started')
    done_file = args.stop_file or os.path.join(args.out, 'fake_rio.done')

    rclpy.init()
    c = Collector(rio=args.mode == 'rio')
    note = ''
    deadline = time.monotonic() + args.max_duration
    found_all = None  # 每個 topic 都找到送的節點的時間
    try:
        while time.monotonic() < deadline and not os.path.exists(done_file) \
                and not match_over(c, args.end_after_disabled):
            rclpy.spin_once(c, timeout_sec=0.1)
            if found_all is None and all(c.count_publishers(t) for t in READY_TOPICS):
                found_all = time.monotonic()
            # 找到之後再等 1 秒，訂閱才確定接上
            if found_all is not None and time.monotonic() - found_all > 1.0 and not os.path.exists(ready_file):
                open(ready_file, 'w').close()
            if args.mode == 'rio' and c.match_started is not None and not os.path.exists(started_file):
                with open(started_file, 'w') as f:  # 內容：開始的系統時間（e2e_test.sh --stop-at 從這時算）
                    f.write(f'{time.time() - (time.monotonic() - c.match_started):.3f}\n')
    except (KeyboardInterrupt, ExternalShutdownException):
        note = '（中途停止：只有到那時為止的資料）'
    # 看到 fake_rio.done 時已經晚了最多約 0.1 s：節點的 log 只看到 0.5 s 前（之後是 fake_rio 結束造成的斷線）
    r = build_report(c, args, time.monotonic(), time.time() - 0.5, note)
    print(r.text(), flush=True)
    with open(os.path.join(args.out, 'report.txt'), 'w', encoding='utf-8') as f:
        f.write(r.text() + '\n')
    # 收到的原始資料（時間是 time.monotonic()），總結看起來怪怪的時候查
    with open(os.path.join(args.out, 'data.json'), 'w', encoding='utf-8') as f:
        json.dump({'phase': c.phase_changes, 'match_id': c.match_changes, 'designated': c.designated,
                   'aims': c.aims, 'led_debug': c.led_debug, 'aim_debug': c.aim_debug,
                   'nt_connected': c.nt_connected, 'pose_delays': c.pose_delays}, f)
    c.destroy_node()
    rclpy.try_shutdown()
    return 1 if r.ng else 0
