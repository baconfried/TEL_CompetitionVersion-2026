"""賽前檢查（prematch_check）的判斷：OK／NG 的紀錄、讀 Pi 的溫度和 CPU 頻率、判斷收到的資料對不對。純 Python（不依賴
rclpy、ntcore），電腦上也能測（test/test_checks.py）。

照視覺 Pi 的 TEL-PI/src/tel_vision_bringup/tel_vision_bringup/checks.py 寫的（第 6 部分，11/12）：Report、讀 /sys、溫度、
CPU 頻率、heartbeat、NT 時鐘漂移、重新對時、SD 卡、服務的判斷跟它一樣（用語也一樣，兩片 Pi 的賽前檢查看起來一樣）；
這片多了「沒接」（沒接 roboRIO、LiDAR 時清楚印出來，跟程式壞了分開）、lifecycle、LiDAR、掃描的假點、AMCL、costmap。

讀 /sys 的函式都可以給別的根目錄（測試時用假的資料夾）。
"""

import glob
import math
import os
import re
import statistics
import time
from collections import Counter

import numpy as np

from . import field_spec, map_points, nav_spec

DEFAULT_TRIP_C = 75.0  # 讀不到 trip point 時用（RK3588 的 soc-thermal 75 °C 開始降頻，視覺 Pi 10/31 在 Pi 上讀的）
# NT 時鐘漂移的門檻（ms）★：nav_bridge 重新對時（每 30 s 量、最近 3 次中位數）之後剩下的誤差，跟視覺 Pi 一樣。影響：
# /pi/lidar/pose、/pi/opponents 的擷取時間就差這麼多（2 m/s 時 10 ms = 2 cm）
CLOCK_DRIFT_WARN_MS = 5.0
CLOCK_DRIFT_BAD_MS = 10.0

SERVICE = 'tel-nav.service'
# 節點（ros2 node list 的名稱）。sllidar_node 只在接了 LiDAR 時要有；scan_obstacles 只在 avoid_balls 為 true 時開
LOCALIZATION_NODES = ('map_server', 'amcl')
NAV2_NODES = ('filter_mask_server', 'costmap_filter_info_server', 'controller_server', 'planner_server',
              'velocity_smoother', 'bt_navigator')  # 跟 nav.launch.py 的 NAV2_NODES 一樣（test_checks 比對）
LIFECYCLE_NODES = LOCALIZATION_NODES + NAV2_NODES
# 要等 TF odom → base_link（nav_bridge 收到 /rio/odom 才有）才開得完的：沒接 roboRIO 時停在這裡是正常的
NAV2_WAIT_TF = ('controller_server', 'planner_server', 'velocity_smoother', 'bt_navigator')
CORE_NODES = ('/nav_bridge', '/laser_tf', '/scan_stamp', '/scan_filter', '/map_server', '/amcl',
              '/lifecycle_manager_localization', '/lifecycle_watchdog', '/filter_mask_server',
              '/costmap_filter_info_server', '/controller_server', '/planner_server', '/velocity_smoother',
              '/bt_navigator', '/lifecycle_manager_navigation', '/opponent_tracker')
MULTI_NAME_NODES = ('/scan_filter',)
LIDAR_NODE = '/sllidar_node'
OBSTACLES_NODE = '/scan_obstacles'
# 行程的程式名稱（program_name）→ 要有幾個
NODE_PROGRAMS = {'nav_bridge': 1, 'static_transform_publisher': 1, 'scan_stamp': 1, 'scan_to_scan_filter_chain': 1,
                 'map_server': 2, 'amcl': 1, 'lifecycle_manager': 2, 'lifecycle_watchdog': 1,
                 'costmap_filter_info_server': 1, 'controller_server': 1, 'planner_server': 1,
                 'velocity_smoother': 1, 'bt_navigator': 1, 'opponent_tracker': 1}
# 測試用的：比賽時不能開（fake_rio、*_test_rio 是假的 roboRIO；fake_nav2 送假的 AMCL、Nav2、對手；fake_scan 合成掃描）
TEST_PROGRAMS = ('fake_rio', 'fake_nav2', 'fake_scan', 'amcl_test_rio', 'nav2_test_rio', 'opponents_test_rio')
TEST_NODES = ('/fake_nav2', '/fake_scan')
# ros2 node list 裡 Nav2、tf2 自己開的輔助節點：不列出來
HELPER_NODE = re.compile(r'^/(transform_listener_impl_\w+|.*_rclcpp_node|.*_client_node|launch_ros_\d+|_.*)$')

LIDAR_USB = ('10c4', 'ea60')  # RPLIDAR C1 的 USB 轉 UART（CP210x；udev 規則 99-tel-rplidar.rules → /dev/rplidar）
SCAN_HZ = 10.0  # sllidar C1 一圈 0.1 s

# 掃描的假點 ★（第 6 部分 11/12 訂的起始值，實車再調）
MAP_NEAR = 0.05  # 離地圖上的東西這麼近的點算「對得上地圖」
MAP_MATCH_OK = 0.75  # 對得上的比例：這以上 OK、MAP_MATCH_BAD 以下 NG（對手、人、球都會拉低一點）
MAP_MATCH_BAD = 0.50
NEAR_ROBOT = 0.25  # 車框外這麼近、不是地圖上的東西：costmap 會標成貼著車子的障礙物（起點被圍住 → 規劃不出來）
NEAR_ROBOT_WARN = 1.0  # /scan_obstacles 在車框外 NEAR_ROBOT 內平均每圈超過這麼多點 → 注意
CLUSTER_LINK = 0.3  # 場地裡不是地圖的點，相隔這麼近的算同一群
LONG_CLUSTER = 1.0  # 一群拉得比這個長：像一道牆或弧線（LiDAR 傾斜打到地板？）
# AMCL ★：跟 roboRIO 的 LidarPoseGate 一樣（σxy ≤ 0.15 m、σθ ≤ 8° 才收）
MAX_SIGMA_XY = 0.15
MAX_SIGMA_THETA = math.radians(8.0)
START_TOL_XY = 0.15  # 離起始框多近算「在起始框」
START_TOL_THETA = math.radians(10.0)
RIO_POSE_TOL_XY = 0.10  # AMCL 跟 roboRIO 的 /rio/pose 差多少以內 OK
RIO_POSE_TOL_THETA = math.radians(5.0)
# costmap 的值（nav_msgs/OccupancyGrid：Nav2 把 254 LETHAL 換成 100、253 INSCRIBED 換成 99）
COST_LETHAL = 100
COST_INSCRIBED = 99


class Report:
    """一項一行：OK、NG、注意（不算失敗，但要看一下）、沒接（roboRIO、LiDAR 沒接上；不是程式壞了）、--（因為沒接，沒辦法
    檢查）；前面空白的是說明。echo = 一邊加一邊印（賽前檢查）。"""

    def __init__(self, echo=False):
        self.lines = []
        self.ng = 0
        self.warnings = 0
        self.missing = []  # 沒接的東西（'roboRIO'、'LiDAR'）
        self.skipped = 0
        self.echo = echo

    def _add(self, line):
        self.lines.append(line)
        if self.echo:
            print(line, flush=True)

    def title(self, text):
        self._add(f'==== {text} ====')

    def section(self, text):
        self._add(f'---- {text} ----')

    def ok(self, text):
        self._add('OK   ' + text)

    def bad(self, text):
        self.ng += 1
        self._add('NG   ' + text)

    def warn(self, text):
        self.warnings += 1
        self._add('注意 ' + text)

    def absent(self, what, text):
        """what 沒接（'roboRIO'、'LiDAR'）：比賽前一定要接好，但不是程式的問題。"""
        if what not in self.missing:
            self.missing.append(what)
        self._add('沒接 ' + text)

    def skip(self, text):
        """因為沒接，這項沒辦法檢查。"""
        self.skipped += 1
        self._add('--   ' + text)

    def info(self, text):
        self._add('     ' + text)

    def check(self, cond, text):
        (self.ok if cond else self.bad)(text)

    def failed(self):
        """結束碼 1：有 NG，或有東西沒接（還不能上場）。"""
        return bool(self.ng or self.missing)

    def tally(self):
        parts = []
        if self.missing:
            parts.append(f'沒接 {"、".join(self.missing)}' + (f'（{self.skipped} 項因此沒檢查）' if self.skipped else ''))
        if self.ng:
            parts.append(f'{self.ng} 項 NG' + (f'、{self.warnings} 項注意' if self.warnings else ''))
        else:
            parts.append(('其他全部 OK' if self.missing else '全部 OK')
                         + (f'（{self.warnings} 項注意）' if self.warnings else ''))
        return '；'.join(parts)

    def text(self):
        return '\n'.join(self.lines)


# ---------------- 讀 Pi 的狀態（跟視覺 Pi 一樣） ----------------
def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def read_temps(root='/sys'):
    """每個溫度感測器 {名稱: °C}（thermal_zone*）。"""
    out = {}
    for zone in sorted(glob.glob(os.path.join(root, 'class', 'thermal', 'thermal_zone*'))):
        name, temp = _read(os.path.join(zone, 'type')), _read(os.path.join(zone, 'temp'))
        if name and temp and temp.lstrip('-').isdigit():
            out[name] = int(temp) / 1000.0
    return out


def passive_trip(root='/sys'):
    """最低的 passive trip point（°C）：超過就開始降頻。讀不到時 None。"""
    trips = []
    for path in glob.glob(os.path.join(root, 'class', 'thermal', 'thermal_zone*', 'trip_point_*_type')):
        temp = _read(path[:-len('type')] + 'temp')
        if _read(path) == 'passive' and temp and temp.isdigit():
            trips.append(int(temp) / 1000.0)
    return min(trips) if trips else None


def read_cpufreq(root='/sys'):
    """每組 CPU（policy）：{'policy', 'cpus'（'0 1 2 3'）, 'cur', 'max', 'hw_max'（MHz）, 'governor'}。"""
    out = []
    for p in sorted(glob.glob(os.path.join(root, 'devices', 'system', 'cpu', 'cpufreq', 'policy*'))):
        khz = {k: _read(os.path.join(p, f)) for k, f in
               (('cur', 'scaling_cur_freq'), ('max', 'scaling_max_freq'), ('hw_max', 'cpuinfo_max_freq'))}
        if not all(v and v.isdigit() for v in khz.values()):
            continue
        d = {k: int(v) // 1000 for k, v in khz.items()}
        d.update(policy=os.path.basename(p), cpus=_read(os.path.join(p, 'related_cpus')) or '',
                 governor=_read(os.path.join(p, 'scaling_governor')) or '')
        out.append(d)
    return out


def cpu_range(cpus):
    """'4 5' → '4-5'。"""
    ids = cpus.split()
    return ids[0] if len(ids) == 1 else f'{ids[0]}-{ids[-1]}' if ids else '?'


def throttled(policies):
    """被壓低頻率的說明（空的 = 沒有）：scaling_max 比硬體最高低（過熱時 thermal 會壓低它），或 performance 模式下
    目前的頻率比 scaling_max 低。"""
    out = []
    for p in policies:
        if p['max'] < p['hw_max']:
            out.append(f'CPU {cpu_range(p["cpus"])} 最高只能 {p["max"]} MHz（硬體 {p["hw_max"]}）')
        elif p['governor'] == 'performance' and p['cur'] < p['max']:
            out.append(f'CPU {cpu_range(p["cpus"])} 現在 {p["cur"]} MHz（最高 {p["max"]}）')
    return out


def usb_devices(root='/sys'):
    """USB 裝置：[{'vendor', 'product', 'name', 'speed'（Mb/s）}]。"""
    out = []
    for d in sorted(glob.glob(os.path.join(root, 'bus', 'usb', 'devices', '*'))):
        vendor = _read(os.path.join(d, 'idVendor'))
        if not vendor:
            continue
        try:
            speed = float(_read(os.path.join(d, 'speed')) or 0)
        except ValueError:
            speed = 0.0
        out.append({'vendor': vendor, 'product': _read(os.path.join(d, 'idProduct')) or '',
                    'name': _read(os.path.join(d, 'product')) or '', 'speed': speed})
    return out


def lidar_devices(devices):
    """USB 上的 RPLIDAR C1（CP210x 10c4:ea60）。"""
    return [d for d in devices if (d['vendor'], d['product']) == LIDAR_USB]


def program_name(cmdline):
    """行程的程式名稱：python3 <執行檔> → 執行檔的檔名（Python 的節點）；其他 → 第一個參數的檔名（C++ 的節點）。
    ros2 run、ros2 launch 的外層是 'ros2'。"""
    if not cmdline:
        return ''
    first = os.path.basename(cmdline[0])
    if first.startswith('python') and len(cmdline) > 1:
        return os.path.basename(cmdline[1])
    return first


def process_programs(root='/proc'):
    """每個行程的程式名稱（program_name）的 Counter（讀 /proc/<pid>/cmdline；不用 psutil，這片 Pi 沒裝）。"""
    out = Counter()
    for pid in os.listdir(root):
        if not pid.isdigit():
            continue
        try:
            with open(os.path.join(root, pid, 'cmdline'), 'rb') as f:
                data = f.read()
        except OSError:
            continue
        if data:
            out[program_name([a.decode(errors='replace') for a in data.rstrip(b'\0').split(b'\0')])] += 1
    return out


def format_duration(sec):
    sec = int(sec)
    if sec >= 3600:
        return f'{sec // 3600} 小時 {sec % 3600 // 60} 分'
    return f'{sec // 60} 分 {sec % 60} 秒' if sec >= 60 else f'{sec} 秒'


def temperature_check(r, temps, trip=None, margin=10.0):
    """最高的溫度：到降頻點（trip）NG，差 margin 度以內注意。"""
    if not temps:
        r.warn('讀不到溫度')
        return
    zone, t = max(temps.items(), key=lambda kv: kv[1])
    limit = trip or DEFAULT_TRIP_C
    text = f'溫度最高 {t:.1f} °C（{zone}；{limit:.0f} °C 開始降頻）'
    if t >= limit:
        r.bad(text + '：風扇有沒有在轉？')
    elif t >= limit - margin:
        r.warn(text)
    else:
        r.ok(text)


def cpufreq_text(policies):
    return ('CPU ' + '、'.join(f'{cpu_range(p["cpus"])} {p["cur"]}' for p in policies)
            + f' MHz（{"／".join(sorted({p["governor"] for p in policies}))}）')


def cpufreq_check(r, policies):
    if not policies:
        r.warn('讀不到 CPU 頻率')
        return
    slow = throttled(policies)
    r.check(not slow, cpufreq_text(policies) + ('：降頻了，' + '；'.join(slow) if slow else ''))


def disk_check(r, free_bytes):
    gb = free_bytes / 2**30
    text = f'SD 卡剩 {gb:.1f} GB'
    if gb < 1:
        r.bad(text + '：錄不了 rosbag（record_bag.sh 不到 1 GB 就不錄），把 ~/bags 搬到電腦')
    elif gb < 3:
        r.warn(text + '：rosbag 錄不了幾場（一場約 100–200 MB，含兩個 costmap），把 ~/bags 搬到電腦')
    else:
        r.ok(text)


# ---------------- 服務、log ----------------
LAUNCH_LINE = re.compile(
    r'^\[[\w.]+-\d+\] \[(?P<level>[A-Z]+)\] \[(?P<stamp>[\d.]+)\] \[(?P<node>[\w./]+)\]: (?P<msg>.*)$')
DEATH = re.compile(r'\[(?P<node>[\w.]+)-\d+\]: process has died')
WATCHDOG_STATE = re.compile(
    r'\[(?P<stamp>[\d.]+)\] \[lifecycle_watchdog\]: (?P<node>\w+)：(?P<old>\w+) → (?P<new>\w+)')
LOST_CONTACT = '次問不到'  # lifecycle_watchdog「X：active → None（連續 4 次問不到：…）」、nav_bridge「AMCL 不見了（連續 4 次問不到…）」


def _short_death(line):
    """'[ERROR] [amcl-7]: process has died [pid 8939, exit code -11, cmd …]' → 拿掉 cmd 那一大段。"""
    return line.split(', cmd', 1)[0] + (']' if ', cmd' in line else '')


def node_deaths(journal_text):
    """這次啟動後每個節點掛掉幾次：Counter({'sllidar_node': 12, …})、最後一次的那一行。"""
    count, last = Counter(), {}
    for line in journal_text.splitlines():
        m = DEATH.search(line)
        if m:
            count[m['node']] += 1
            last[m['node']] = line
    return count, last


def service_check(r, name, props, journal_text, now, lidar_connected=True):
    """props：systemctl show 的 ActiveState、UnitFileState、NRestarts、ActiveEnterTimestampMonotonic（µs）；
    journal_text：這次啟動以後的 log；now：time.monotonic()（跟 systemd 的 monotonic 是同一個時鐘）。
    沒接 LiDAR 時 sllidar_node 每 5 秒結束、launch 重開，不算掛掉。回傳服務跑了幾秒（沒在跑 None）。"""
    state = props.get('ActiveState', '?')
    up_sec = None
    if state == 'active':
        since = props.get('ActiveEnterTimestampMonotonic', '')
        if since.isdigit() and int(since):
            up_sec = now - int(since) / 1e6
        r.ok(f'{name} 在跑' + (f'，已經跑了 {format_duration(up_sec)}' if up_sec is not None else ''))
    else:
        r.bad(f'{name} 沒在跑（{state}）：sudo systemctl start {name}；起不來的話看 journalctl -u {name}')
    if props.get('UnitFileState') != 'enabled':
        r.warn(f'{name} 開機不會自動啟動（{props.get("UnitFileState", "?")}）：sudo systemctl enable {name}')
    restarts = props.get('NRestarts', '0')
    if restarts.isdigit() and int(restarts):
        r.warn(f'systemd 重開過整套程式 {restarts} 次（ros2 launch 掛掉過）：看 journalctl -u {name}')
    deaths, last = node_deaths(journal_text)
    lidar_deaths = deaths.pop('sllidar_node', 0)
    if deaths:
        worst = max(deaths, key=lambda n: deaths[n])
        r.bad(f'這次啟動後節點掛掉過 {sum(deaths.values())} 次（launch 會自己重開）：'
              + '、'.join(f'{n} {c} 次' for n, c in deaths.most_common()) + f'；{worst} 最後一次 {_short_death(last[worst])}')
    elif state == 'active':
        r.ok('這次啟動後沒有節點掛掉過' + ('（sllidar_node 因為沒接 LiDAR 一直重開，不算）' if lidar_deaths and
                                     not lidar_connected else ''))
    if lidar_deaths and lidar_connected:
        r.warn(f'sllidar_node 結束過 {lidar_deaths} 次（launch 5 秒後重開）：LiDAR 的 USB 鬆過？開機時還沒接上？'
               f'最後一次 {_short_death(last["sllidar_node"])}')
    return up_sec


def remove_ipc_check(r, busctl_output):
    """systemd-logind 的 RemoveIPC（busctl get-property … RemoveIPC 的輸出：'b false'／'b true'；讀不到 None）。true 的話 ros2
    最後一個 ssh 登出 10 秒後，logind 會刪掉 ros2 的共享記憶體，服務的 DDS 就斷了（11/12 查到的，systemd/90-tel-logind.conf）。"""
    value = (busctl_output or '').strip()
    if value == 'b false':
        r.ok('logind 的 RemoveIPC 關了（ssh 登出不會刪掉服務的共享記憶體）')
    elif value == 'b true':
        r.bad('logind 的 RemoveIPC 開著：筆電的 ssh 登出 10 秒後節點會全部斷掉（「連續 4 次問不到」）。「Pi：安裝環境」裝 '
              'systemd/90-tel-logind.conf，再 sudo reboot')
    else:
        r.warn(f'讀不到 logind 的 RemoveIPC（{value or "busctl 沒有輸出"}）')


def _clock(stamp):
    """ROS 時間（s）→ 'HH:MM:SS'（Pi 的時鐘；沒有 RTC 電池，日期不一定準，看先後就好）。"""
    return time.strftime('%H:%M:%S', time.localtime(float(stamp)))


def lost_contact_check(r, journal_text, now_states):
    """log 裡的「連續 4 次問不到」（HANDOFF「待確認」lifecycle_watchdog 那一項：全部節點一起問不到、不會恢復，原因還沒
    確定，11/11 決定實車測試時注意）。節點真的掛掉（process has died）造成的不算（上面已經算過）。now_states：現在問到的
    lifecycle 狀態 {名稱: 'active'…／None}：現在都問得到 → 注意（恢復了，記下時間）；還有問不到的 → NG（重開服務）。"""
    deaths, _ = node_deaths(journal_text)
    lost = []
    for line in journal_text.splitlines():
        if LOST_CONTACT not in line:
            continue
        m = LAUNCH_LINE.match(line)
        stamp = m['stamp'] if m else None
        w = WATCHDOG_STATE.search(line)
        node = w['node'] if w else ('amcl' if 'AMCL' in line else '?')
        if deaths.get(node):
            continue  # 真的掛掉、launch 重開的（重開前一定問不到）
        lost.append((stamp, node))
    if not lost:
        r.ok('log 裡沒有「連續 4 次問不到」')
        return
    when = '、'.join(f'{_clock(s) if s else "?"} {n}' for s, n in lost[:6]) + (f' …一共 {len(lost)} 次' if len(lost) > 6 else '')
    still = [n for n in LIFECYCLE_NODES if n in now_states and now_states[n] is None]
    advice = '記下時間、那時在做什麼（HANDOFF「待確認」lifecycle_watchdog 那一項）'
    if still:
        r.bad(f'log 裡有「連續 4 次問不到」（{when}），現在 {"、".join(still)} 還是問不到：sudo systemctl restart '
              f'{SERVICE}；' + advice)
    else:
        r.warn(f'log 裡有「連續 4 次問不到」（{when}），現在都問得到了：' + advice)


def watchdog_states(journal_text):
    """lifecycle_watchdog 的 log「名稱：舊 → 新」最後記的狀態 {名稱: 狀態}（get_state 沒回應時參考：卡在 activating 的
    controller_server 不會回答，watchdog 從 transition_event 看得到）。"""
    out = {}
    for m in WATCHDOG_STATE.finditer(journal_text):
        out[m['node']] = m['new']
    return out


def lag_warnings(journal_text):
    """nav_bridge「停了 N ms」的 WARN：(次數, 最久幾 ms)。"""
    ms = [int(m) for m in re.findall(r'\[nav_bridge\]: nav_bridge 停了 (\d+) ms', journal_text)]
    return len(ms), max(ms, default=0)


# ---------------- 節點、lifecycle ----------------
def node_check(r, names, programs, lidar_connected=True, avoid_balls=True):
    """names：ros2 node list（自己以外，含重複）；programs：行程的程式名稱（program_name）的 Counter。
    定位避障的節點各剛好一個；沒有測試用的；foxglove_bridge 開著 → 注意（比賽時不要開）。"""
    names = [n for n in names if not HELPER_NODE.match(n)]
    counts = Counter(names)
    want = list(CORE_NODES) + ([OBSTACLES_NODE] if avoid_balls else [])
    # laser_filters 的每個濾波器都用同一個名字（scan_filter）開節點（開機時那 5 行「Publisher already registered」），本來就有
    # 好幾個：只看程式的數量（scan_to_scan_filter_chain 一個）
    dup = sorted(n for n, c in counts.items() if c > 1 and n not in MULTI_NAME_NODES)
    missing = [n for n in want if n not in counts]
    want_procs = dict(NODE_PROGRAMS, **({'scan_obstacles': 1} if avoid_balls else {}))
    wrong_procs = {p: programs.get(p, 0) for p, n in want_procs.items() if programs.get(p, 0) != n}
    tests = sorted({n.lstrip('/') for n in counts if n in TEST_NODES} | {p for p in TEST_PROGRAMS if programs.get(p)})
    if dup:
        r.bad(f'有重複的節點：{"、".join(dup)}（有沒關掉的？只重開服務關不掉服務以外開的，要自己 kill；sudo reboot 最快）')
    if missing:
        r.bad(f'沒有 {"、".join(missing)}：看 journalctl -u {SERVICE}（剛開機的話等 20 秒再跑一次）')
    if wrong_procs:
        r.bad('程式的數量不對：' + '、'.join(f'{p} {n} 個（要 {want_procs[p]} 個）' for p, n in wrong_procs.items()))
    if tests:
        r.bad(f'測試用的程式還開著：{"、".join(tests)}（假的 roboRIO、假的掃描、假的 Nav2，比賽時要關掉；sudo reboot 最快）')
    if not (dup or missing or wrong_procs or tests):
        r.ok(f'nav_bridge、LiDAR 前處理、定位、Nav2、對手追蹤的 {len(want)} 個節點各一個，沒有重複、沒有測試用的')
    lidar = counts.get(LIDAR_NODE, 0) or programs.get('sllidar_node', 0)
    if lidar_connected and not lidar:
        r.bad('LiDAR 接上了，但 sllidar_node 沒在跑：看 journalctl 找 sllidar（剛接上的話等 5 秒再跑一次）')
    if programs.get('foxglove_bridge') or '/foxglove_bridge' in counts:
        r.warn('foxglove_bridge 開著：比賽時關掉（傳掃描、costmap 很吃 CPU 和網路）')
    others = sorted(set(counts) - set(want) - set(TEST_NODES) - {LIDAR_NODE, OBSTACLES_NODE, '/foxglove_bridge'})
    if others:
        r.info('其他節點：' + '、'.join(others))


def lifecycle_check(r, states, rio_connected, watchdog=None):
    """states：get_state 問到的 {名稱: 'active'…}（None = 沒回應）；watchdog：watchdog_states（沒回應時參考）。
    定位（map_server、amcl）和 keepout 遮罩兩個節點沒有 roboRIO 也要 active。Nav2 其他的要等 TF odom → base_link（nav_bridge
    收到 /rio/odom 才發）：沒接 roboRIO 時 lifecycle_manager_navigation 停在 controller_server（activating）是正常的。"""
    watchdog = watchdog or {}

    def text(n):
        s = states.get(n)
        if s is not None:
            return f'{n} {s}'
        w = watchdog.get(n)
        return f'{n} 沒回應' + (f'（lifecycle_watchdog 最後看到 {w}）' if w else '')

    active = [n for n in LIFECYCLE_NODES if states.get(n) == 'active']
    if len(active) == len(LIFECYCLE_NODES):
        r.ok(f'定位、Nav2 的 {len(LIFECYCLE_NODES)} 個 lifecycle 節點都 active')
        return True
    need_now = [n for n in LIFECYCLE_NODES if n not in NAV2_WAIT_TF and states.get(n) != 'active']
    waiting = [n for n in NAV2_WAIT_TF if states.get(n) != 'active']
    if need_now:
        r.bad('沒有 active：' + '、'.join(text(n) for n in need_now) + f'（這幾個不用 roboRIO：看 journalctl -u {SERVICE}；'
              '剛開機的話等 20 秒再跑一次）')
    elif not rio_connected:
        stuck = waiting[0]
        r.skip(f'沒接 roboRIO：Nav2 停在 {text(stuck)}，等 TF odom → base_link（nav_bridge 收到 roboRIO 的 /rio/odom 才有）；'
               '接上 roboRIO 就會開好')
    if waiting and rio_connected:
        r.bad('Nav2 沒開好：' + '、'.join(text(n) for n in waiting) + '（roboRIO 有在送 /rio/odom 嗎？看 journalctl 的 '
              'lifecycle_manager_navigation、costmap 的 WARN）')
    if waiting and not rio_connected and need_now:
        r.info('另外 Nav2 等 TF 的：' + '、'.join(text(n) for n in waiting) + '（沒接 roboRIO 時正常）')
    if active:
        r.info('active：' + '、'.join(active))
    return False


# ---------------- NT（跟視覺 Pi 一樣） ----------------
def heartbeat_check(r, values, sec):
    """values：另一個 NT client 從 roboRIO 收到的 /pi/heartbeat（(時間 s, 值)），收了 sec 秒。要約 10 Hz、一直往上加
    （兩個 nav_bridge 同時在送的話會跳來跳去）、間隔不到 0.5 s（roboRIO 0.5 s 沒變就當這片離線）。"""
    if not values:
        r.bad(f'{sec:g} 秒沒收到 /pi/heartbeat：nav_bridge 沒連上 roboRIO、或沒開')
        return
    rate = len(values) / sec
    steps = [b - a for (_, a), (_, b) in zip(values, values[1:])]
    gap = max((tb - ta for (ta, _), (tb, _) in zip(values, values[1:])), default=sec)
    text = f'roboRIO 收到的 heartbeat {rate:.1f} 次/秒，最長間隔 {gap * 1000:.0f} ms'
    if any(s <= 0 for s in steps):
        r.bad(text + f'：數字沒有一直往上加（兩個 nav_bridge 在送？）{[v for _, v in values][:12]}')
    else:
        r.check(8.0 <= rate <= 12.0 and gap < 0.5, text)


def rate_check(r, label, count, sec, expected, need=0.8):
    """sec 秒收到 count 筆，要有 expected Hz 的 need 倍。"""
    rate = count / sec
    r.check(rate >= need * expected, f'{label} {rate:.0f} Hz（應該約 {expected:g} Hz）')


def clock_drift_check(r, fresh, bridge):
    """NT 時鐘漂移（重新對時之後剩下的誤差）。fresh：剛連上的 NT client 算的「NT server 時間 − ROS 時間」（s）；bridge：
    nav_bridge 發的 /tel/server_time_offset（同一個量，用它修正後的時差）。fresh − bridge：正的 = nav_bridge 算的
    NT server 時間慢了（送出的擷取時間太早）。"""
    if fresh is None:
        r.warn('新的 NT client 還沒跟 roboRIO 對好時，量不到 NT 時鐘漂移')
        return
    if bridge is None:
        r.bad('沒收到 nav_bridge 的 /tel/server_time_offset（還沒跟 roboRIO 對好時），量不到 NT 時鐘漂移')
        return
    drift_ms = (fresh - bridge) * 1000.0
    text = f'NT 時鐘漂移 {round(drift_ms, 1) + 0.0:+.1f} ms（nav_bridge 修正後的 NT server 時間跟剛對時的差多少）'
    fix = ('：重新對時跟不上或沒在做？看下一行和 log 的「NT 重新對時」；重開 nav_bridge 會馬上重新對時'
           f'（sudo systemctl restart {SERVICE}）')
    if abs(drift_ms) > CLOCK_DRIFT_BAD_MS:
        r.bad(text + f'，超過 {CLOCK_DRIFT_BAD_MS:g} ms' + fix)
    elif abs(drift_ms) >= CLOCK_DRIFT_WARN_MS:
        r.warn(text + fix)
    else:
        r.ok(text)


def resync_check(r, status):
    """nav_bridge 的 /tel/server_time_resync（nt_time.py 的 ServerTimeResync.status；沒收到時 None）：印連上之後累積修正了
    多少（ms、ppm = 兩邊時鐘本身漂多快）；3 個週期沒量到 → 注意。"""
    if status is None:
        r.warn('沒收到 nav_bridge 的 /tel/server_time_resync：重新對時沒在做（還沒跟 roboRIO 對好時？）')
        return
    text = f'NT 重新對時：連上 roboRIO {format_duration(status["since_s"])}，累積修正 {status["correction_ms"]:+.1f} ms'
    if status.get('ppm') is not None:
        text += f'（約 {status["ppm"]:+.1f} ppm：兩邊時鐘本身漂的速度）'
    text += f'；量了 {status["samples"]} 次' + ''.join(
        f'、{label} {status[k]} 次' for k, label in (('rejected', '跳太多不採用'), ('failed', '沒量到')) if status.get(k))
    last, limit = status.get('last_sample_s'), 3 * status.get('period_s', 30.0)
    if (last if last is not None else status['since_s']) > limit:
        r.warn(text + f'：{format_duration(last if last is not None else status["since_s"])}沒量到'
               '（tel-nav-sync 連不上？看 log 的「NT 重新對時」）')
    else:
        r.info(text + (f'，上次 {last:.0f} s 前' if last is not None else '，還沒量完第一次'))


# ---------------- LiDAR、掃描 ----------------
def scan_rate_check(r, label, stamps, expected=SCAN_HZ, need=0.85):
    """stamps：收到的每一圈的收到時間（monotonic，s）。頻率 =（圈數 − 1）÷ 第一圈到最後一圈；不到 1 秒的算 0。回傳 Hz。"""
    span = stamps[-1] - stamps[0] if len(stamps) >= 2 else 0.0
    rate = (len(stamps) - 1) / span if span >= 1.0 else 0.0
    gap = max((b - a for a, b in zip(stamps, stamps[1:])), default=None)
    text = f'{label} {rate:.1f} Hz（應該約 {expected:g} Hz）' + (f'，最長間隔 {gap * 1000:.0f} ms' if gap is not None else '')
    r.check(rate >= need * expected, text)
    return rate


def scan_points(ranges, angle_min, angle_increment, pose, range_min=0.0, range_max=math.inf):
    """量到的點（有限、range_min ≤ r ≤ range_max）→ pose（laser 在那個座標系的 (x, y, yaw)）座標系的 (xs, ys)。"""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r)) + pose[2]
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    return pose[0] + r[ok] * np.cos(a[ok]), pose[1] + r[ok] * np.sin(a[ok])


def compose(a, b):
    """平面位姿相乘：a ∘ b（b 在 a 的座標系裡）。"""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def frame_distance(xs, ys, half=(nav_spec.HALF_FRAME_LENGTH, nav_spec.HALF_FRAME_WIDTH)):
    """base_link 的點到車框（長方形）的距離；在車框裡是 0。"""
    dx = np.maximum(np.abs(np.asarray(xs, dtype=float)) - half[0], 0.0)
    dy = np.maximum(np.abs(np.asarray(ys, dtype=float)) - half[1], 0.0)
    return np.hypot(dx, dy)


def scan_valid_check(r, counts):
    """counts：每一圈 (點數, 量到的點數)（/scan）。"""
    total = sum(n for n, _ in counts)
    valid = sum(v for _, v in counts)
    frac = valid / total if total else 0.0
    text = f'/scan 每圈 {statistics.median([n for n, _ in counts]):.0f} 點，有量到的 {frac:.0%}'
    if frac >= 0.8:
        r.info(text)
    else:
        r.warn(text + '：很多點量不到（鏡面、黑色的東西、太遠？LiDAR 被擋住、鏡頭髒了？）')


def map_match_check(r, dists, near=MAP_NEAR):
    """dists：每一點離地圖上的東西多遠（m；只算落在地圖範圍裡的點，好幾圈合起來）。對得上的比例（≤ near）：AMCL 位姿錯、
    地圖跟場地不一樣、LiDAR 的安裝角度（yaw）不對時會很低。"""
    d = np.asarray(dists, dtype=float)
    if d.size == 0:
        r.bad('沒有落在地圖裡的點：AMCL 位姿在場地外？')
        return None
    frac = float(np.mean(d <= near))
    med = float(np.median(d[d <= near])) if np.any(d <= near) else math.nan
    text = (f'掃描對得上地圖：{frac:.0%} 的點離地圖上的東西 {near * 100:.0f} cm 內（對得上的那些中位數 {med * 100:.1f} cm）'
            if np.any(d <= near) else f'掃描對不上地圖：沒有一點離地圖上的東西 {near * 100:.0f} cm 內')
    fix = ('：AMCL 位姿不對（車子剛搬過？開賽時 /rio/initial_pose 會重設）、地圖跟場地不一樣（field_spec.py）、或 LiDAR 的'
           '安裝角度不對（lidar_mount.yaml 的 yaw）')
    if frac >= MAP_MATCH_OK:
        r.ok(text)
    elif frac >= MAP_MATCH_BAD:
        r.warn(text + '（場上有人、對手、球的話會比較低）' + fix)
    else:
        r.bad(text + fix)
    return frac


def near_robot_check(r, per_scan, margin=NEAR_ROBOT):
    """per_scan：/scan_obstacles（已經扣掉地圖、車子自己的點）每一圈在車框外 margin 內的點數。這些會被 costmap 標成貼著
    車子的障礙物：起點被圍住時 Theta* 規劃不出來、MPPI 不敢動（第 4 部分遇過）。"""
    if not per_scan:
        r.skip('/scan_obstacles 一圈都沒收到，沒檢查車子旁邊的點')
        return
    avg = statistics.mean(per_scan)
    worst = max(per_scan)
    text = f'/scan_obstacles 車框外 {margin * 100:.0f} cm 內的點：平均每圈 {avg:.1f} 點、最多 {worst} 點（{len(per_scan)} 圈）'
    if avg <= NEAR_ROBOT_WARN:
        r.ok(text)
    else:
        r.warn(text + '：有東西靠著車子？（人、箱子；AMCL 歪了的話牆也會跑進來）costmap 會把它標成障礙物，開賽第一段'
               '可能規劃不出來（roboRIO 改走直線）')


def self_band_check(r, per_scan, margin=map_points.SELF_MARGIN):
    """per_scan：/scan_filtered 每一圈在車框外 margin 內、不是地圖上的點數（scan_obstacles 當成車子自己扣掉的：模組、線、
    保險桿的雜訊）。只印出來（實車量 map_points.SELF_MARGIN 用）。"""
    if not per_scan:
        return
    r.info(f'車框外 {margin * 100:.0f} cm 內的點（scan_obstacles 當成車子自己扣掉）：平均每圈 {statistics.mean(per_scan):.1f} 點'
           f'、最多 {max(per_scan)} 點')


def clusters(xs, ys, link=CLUSTER_LINK, cell=0.05):
    """場地裡不是地圖的點分群：點先放進 cell 的格子（好幾圈疊起來不會太多），相隔 link 內的格子算同一群。
    回傳 [(中心 x, 中心 y, 點數, 最遠兩點的距離)]，點多的在前。"""
    xs, ys = np.asarray(xs, dtype=float), np.asarray(ys, dtype=float)
    if xs.size == 0:
        return []
    keys = np.stack([np.floor(xs / cell), np.floor(ys / cell)], axis=1).astype(int)
    uniq, inv, cnt = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inv = np.asarray(inv).reshape(-1)
    centers = (uniq + 0.5) * cell
    n = len(uniq)
    parent = list(range(n))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i in range(n):
        d = np.hypot(centers[i + 1:, 0] - centers[i, 0], centers[i + 1:, 1] - centers[i, 1])
        for j in np.nonzero(d <= link)[0] + i + 1:
            a, b = find(i), find(int(j))
            if a != b:
                parent[b] = a
    groups = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(i)
    out = []
    for members in groups.values():
        c = centers[members]
        w = cnt[members]
        cx, cy = float(np.average(c[:, 0], weights=w)), float(np.average(c[:, 1], weights=w))
        span = float(max((np.hypot(*(c[a] - c[b])) for a in range(len(c)) for b in range(a + 1, len(c))), default=0.0))
        out.append((cx, cy, int(w.sum()), span + cell))
    return sorted(out, key=lambda g: -g[2])


def field_points_check(r, xs, ys, scans):
    """xs、ys：好幾圈（scans 圈）合起來、場地（作業區）裡、不是地圖上的東西、不是車子自己的點（map 座標）。列出每一群
    （對手、人、球）；拉得很長的（像一道牆、地上的弧線）→ 注意：掃描平面歪了打到地板（計畫書：傾斜 1° 時 1.7 m 外就打到）。"""
    groups = clusters(xs, ys)
    if not groups:
        r.ok('場地裡沒有地圖上沒有的東西（上半場開賽前應該是這樣）')
        return groups
    text = '、'.join(f'({x:.2f}, {y:.2f}) 每圈 {n / scans:.0f} 點' + (f' 長 {s:.1f} m' if s >= 0.3 else '')
                    for x, y, n, s in groups[:5]) + (f' …一共 {len(groups)} 群' if len(groups) > 5 else '')
    long_ = [g for g in groups if g[3] >= LONG_CLUSTER]
    if long_:
        r.warn(f'場地裡有 {len(long_)} 群拉得很長的點（像一道牆或弧線，最長 {max(g[3] for g in long_):.1f} m）：LiDAR 傾斜'
               f'打到地板？場地上放了東西？（全部：{text}）')
    else:
        r.info(f'場地裡地圖上沒有的東西 {len(groups)} 群（對手、人、球；上半場開賽前應該沒有）：{text}')
    return groups


def in_field(xs, ys, margin=0.1):
    """作業區（紅線外多 margin）裡的點。"""
    xs, ys = np.asarray(xs, dtype=float), np.asarray(ys, dtype=float)
    return ((xs >= margin) & (xs <= field_spec.WORK_AREA_DEPTH + margin) & (ys >= margin)
            & (ys <= field_spec.WORK_AREA_WIDTH - margin))


def costmap_check(r, grid, info, pose, boxes=None, radius=0.35):
    """grid：global costmap（numpy (高, 寬)，OccupancyGrid 的值：100 = LETHAL、99 = INSCRIBED、-1 不知道）；info：
    (原點 x, 原點 y, 解析度)；pose：車子在 map 的 (x, y, θ)。車中心那格 ≥ 99：Theta* 說起點是障礙物，規劃不出來 → NG。
    radius 內 LETHAL、但不是地圖上的東西（牆、板子、柱子）、也不在紅線的 keepout 裡的格子：LiDAR 標上去的障礙物 → 注意。"""
    ox, oy, res = info
    h, w = grid.shape
    i, j = int((pose[0] - ox) // res), int((pose[1] - oy) // res)
    if not (0 <= i < w and 0 <= j < h):
        r.bad(f'車子 ({pose[0]:.2f}, {pose[1]:.2f}) 在 global costmap 外面：AMCL 位姿不對？')
        return
    center = int(grid[j, i])
    n = int(math.ceil(radius / res))
    jj, ii = np.mgrid[max(0, j - n):min(h, j + n + 1), max(0, i - n):min(w, i + n + 1)]
    cx, cy = ox + (ii + 0.5) * res, oy + (jj + 0.5) * res
    near = np.hypot(cx - pose[0], cy - pose[1]) <= radius
    lethal = near & (grid[jj, ii] >= COST_LETHAL) & (cx < nav_spec.KEEPOUT_X)
    if np.any(lethal):
        d = map_points.distance_to_boxes(cx[lethal], cy[lethal], map_points.box_array(boxes))
        extra = int(np.sum(d > 2 * res))
    else:
        extra = 0
    text = f'global costmap：車中心那格 {center}（≥ {COST_INSCRIBED} = 起點在障礙物裡）'
    if center >= COST_INSCRIBED:
        r.bad(text + '：Theta* 會說起點是障礙物、規劃不出來（roboRIO 改走直線）。車子太貼牆、或旁邊有 LiDAR 標的障礙物')
    else:
        r.ok(text)
    if extra:
        r.warn(f'車子 {radius * 100:.0f} cm 內有 {extra} 格 LiDAR 標的障礙物（不是地圖上的牆）：有東西靠著車子，或掃描有假點'
               '（第 4 部分起始框規劃失敗就是這樣）')
    return center, extra


def amcl_check(r, pose, sigmas, start_poses=None):
    """pose：最近的 /amcl_pose (x, y, θ)；sigmas：(σx, σy, σθ)。σ 太大 LidarPoseGate 不收；0 = AMCL 開好之後還沒更新過
    （車子沒動過：AMCL 只在移動 2 cm 以上才更新）。印離哪個起始框最近。"""
    start_poses = start_poses or field_spec.START_POSES
    sxy, sth = max(sigmas[0], sigmas[1]), sigmas[2]
    text = f'AMCL 位姿 ({pose[0]:.2f}, {pose[1]:.2f}, {math.degrees(pose[2]):.1f}°)，σ {sxy * 100:.1f} cm、{math.degrees(sth):.1f}°'
    name, start = min(start_poses.items(), key=lambda kv: math.hypot(kv[1][0] - pose[0], kv[1][1] - pose[1]))
    dxy = math.hypot(start[0] - pose[0], start[1] - pose[1])
    dth = abs(math.remainder(start[2] - pose[2], 2 * math.pi))
    label = {'right': '右邊', 'left': '左邊'}.get(name, name)
    where = f'離{label}起始框 {dxy * 100:.0f} cm、{math.degrees(dth):.0f}°'
    if sxy < 0.001 and sth < 0.001:  # AMCL 開好之後第一筆的共變異數是 0
        r.info(text + f'（AMCL 開好之後還沒更新過：車子沒動過）；{where}')
    elif sxy > MAX_SIGMA_XY or sth > MAX_SIGMA_THETA:
        r.warn(text + f'：σ 太大，roboRIO 的 LidarPoseGate 不收（{MAX_SIGMA_XY * 100:.0f} cm、{math.degrees(MAX_SIGMA_THETA):.0f}°）；'
               f'{where}。開賽時 roboRIO 送 /rio/initial_pose 會重設')
    else:
        r.ok(text + f'；{where}')
    if dxy > START_TOL_XY or dth > START_TOL_THETA:
        r.info('不在起始框：車子還沒擺好？（AMCL 只在車子自己開的時候跟著動，用手搬不會；開賽時 /rio/initial_pose 會重設）')


def rio_pose_check(r, amcl, rio):
    """AMCL 跟 roboRIO 的 /rio/pose（融合後的位姿；開賽前是儀表板選的起點）差多少。"""
    dxy = math.hypot(amcl[0] - rio[0], amcl[1] - rio[1])
    dth = abs(math.remainder(amcl[2] - rio[2], 2 * math.pi))
    text = (f'AMCL 跟 roboRIO 的 /rio/pose ({rio[0]:.2f}, {rio[1]:.2f}, {math.degrees(rio[2]):.1f}°) 差 {dxy * 100:.1f} cm、'
            f'{math.degrees(dth):.1f}°')
    if dxy <= RIO_POSE_TOL_XY and dth <= RIO_POSE_TOL_THETA:
        r.ok(text)
    else:
        r.warn(text + '：開賽時 roboRIO 送 /rio/initial_pose 會把 AMCL 重設到它的起點；差很多的話看儀表板選的起始框'
               '（左右）跟車子擺的一不一樣')
