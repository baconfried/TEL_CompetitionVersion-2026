"""賽前檢查（scripts/prematch_check.sh、VS Code「Pi：賽前檢查」）：接上 roboRIO、LiDAR、開機一分鐘後、上場前在 Pi 上跑一次，
每項印 OK／NG／注意，沒接 roboRIO、LiDAR 時印「沒接」（不是程式壞了），跟著沒辦法檢查的印「--」。最後一行總結；有 NG
或有東西沒接時結束碼是 1。約 10 秒。判斷在 checks.py（照視覺 Pi 的 tel_vision_bringup/prematch_check.py 寫的，第 6 部分）。

  服務     tel-nav.service 在跑、開機會啟動；這次啟動後有沒有節點掛掉重開過（沒接 LiDAR 時 sllidar_node 一直重開不算）
  節點     nav_bridge、LiDAR 前處理、定位、Nav2、對手追蹤各剛好一個（ros2 node list 和行程都看）；沒有測試用的（fake_rio、
           fake_scan、fake_nav2、*_test_rio）；foxglove_bridge 開著 → 注意；印 avoid_balls、對手追蹤的半場
  lifecycle  map_server、amcl、Nav2 的 6 個都 active（沒接 roboRIO 時 Nav2 停在 controller_server 等 TF 是正常的，印「--」）；
           log 裡有沒有「連續 4 次問不到」（HANDOFF「待確認」lifecycle_watchdog 那一項）；nav_bridge「停了 N ms」幾次
  NT       nav_bridge 的 nt_server 是 roboRIO、/tel/nt_connected；另一個 NT client（tel-nav-check，只收不送）直接連 roboRIO：
           /pi/heartbeat 約 10 Hz、一直往上加；/rio/odom 約 100 Hz、/rio/pose 約 50 Hz；NT 時鐘漂移、重新對時（跟視覺 Pi
           一樣）；印 /rio/phase、/pi/nav/status
  LiDAR    USB 上有 RPLIDAR C1（CP210x）、/dev/rplidar；/scan 約 10 Hz、每圈量到幾成；/scan_filtered、/scan_obstacles 的頻率
  掃描     沒有假點（要 TF map → laser：AMCL＋roboRIO 的里程計）：掃描對得上地圖幾成；/scan_obstacles 車框外 25 cm 內的點
           （costmap 會標成貼著車子的障礙物）；車框外 6 cm 內的點（車子自己的雜訊）；場地裡地圖上沒有的東西（拉得很長 =
           LiDAR 傾斜打到地板？）；global costmap 車中心那格（起點在障礙物裡 = Theta* 規劃不出來）
  AMCL     最近的 /amcl_pose：σ（LidarPoseGate 收不收）、離哪個起始框多近；跟 roboRIO 的 /rio/pose 差多少
  Pi       溫度（到降頻點 NG、差 10 °C 注意）、CPU 有沒有降頻、SD 卡剩多少（錄 rosbag）

程式看不到的（風扇、線、電源、LiDAR 鏡頭）在 README.md「賽前檢查」。
"""

import argparse
import json
import math
import os
import shutil
import socket
import subprocess
import sys
import time

import ntcore
import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.parameter import parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float64, String
from tf2_ros import Buffer, TransformListener

from tel_nav_bridge.nt_time import NtClock

from . import checks, map_points

SERVICE = checks.SERVICE
DEFAULT_SERVER = '10.69.98.2'
NT_SAMPLE_SEC = 2.0
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
MAX_SCANS = 30  # 掃描的假點最多看最近幾圈
MAP_EXTENT_MARGIN = 0.4  # 落在作業區＋九宮格板（地圖）外面這麼遠的點不算（場外的人、桌子）


def systemctl_show(service, props):
    out = subprocess.run(['systemctl', 'show', service, '--property=' + ','.join(props)],
                         capture_output=True, text=True).stdout
    return dict(line.split('=', 1) for line in out.splitlines() if '=' in line)


def journal(invocation_id):
    """服務這次啟動以後的 log（ros2 在 systemd-journal 群組，不用 sudo）。"""
    if not invocation_id:
        return ''
    return subprocess.run(['journalctl', '_SYSTEMD_INVOCATION_ID=' + invocation_id, '-o', 'cat', '--no-pager'],
                          capture_output=True, text=True, errors='replace').stdout


def spin_for(node, sec):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def ros_time(node):
    return node.get_clock().now().nanoseconds / 1e9


def get_params(node, target, names, timeout=2.0):
    """節點上的參數 {名稱: 值}（沒有的是 None）；節點不在、沒回應時 None。"""
    client = AsyncParameterClient(node, target)
    if not client.wait_for_services(timeout_sec=timeout):
        return None
    future = client.get_parameters(names)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done() or future.result() is None:
        return None
    return {n: parameter_value_to_python(v) for n, v in zip(names, future.result().values)}


def lifecycle_states(node, names, timeout=2.0):
    """每個節點的 get_state：{名稱: 'active'…}；沒有服務、沒回應的是 None（卡在 activating 的 controller_server 不會回答）。"""
    clients = {n: node.create_client(GetState, f'/{n}/get_state') for n in names}
    # 服務要 DDS 探索到才叫得到：一邊 spin 一邊等，全部出現或 3 秒（11/12：負載高時 0.5 s 還找不到 amcl、map_server）
    end = time.monotonic() + 3.0
    while time.monotonic() < end and not all(c.service_is_ready() for c in clients.values()):
        rclpy.spin_once(node, timeout_sec=0.05)
    futures = {n: c.call_async(GetState.Request()) for n, c in clients.items() if c.service_is_ready()}
    end = time.monotonic() + timeout
    while time.monotonic() < end and not all(f.done() for f in futures.values()):
        rclpy.spin_once(node, timeout_sec=0.05)
    out = {}
    for n in names:
        f = futures.get(n)
        out[n] = f.result().current_state.label if f is not None and f.done() and f.result() is not None else None
    for c in clients.values():
        node.destroy_client(c)
    return out


def nt_sample(server, ros_now, wait=time.sleep, sec=NT_SAMPLE_SEC, connect_timeout=3.0):
    """用另一個 NT client（tel-nav-check，只收不送）連 server，收 sec 秒（wait(秒)：等的時候做什麼，例如 spin ROS）。
    連不上時 None。server_minus_ros：收完時用這個 client 剛對的時算「NT server 時間 − ROS 時間」（s），跟 nav_bridge 的
    /tel/server_time_offset 同一個算法（跟視覺 Pi 的一樣）。"""
    inst = ntcore.NetworkTableInstance.create()
    try:
        opts = ntcore.PubSubOptions(sendAll=True, pollStorage=500, periodic=0.01)
        hb = inst.getIntegerTopic('/pi/heartbeat').subscribe(-1, opts)
        odom = inst.getDoubleArrayTopic('/rio/odom').subscribe([], opts)
        pose = inst.getDoubleArrayTopic('/rio/pose').subscribe([], opts)
        lidar = inst.getDoubleArrayTopic('/pi/lidar/pose').subscribe([], opts)
        phase = inst.getStringArrayTopic('/rio/phase').subscribe([], opts)
        status = inst.getDoubleArrayTopic('/pi/nav/status').subscribe([], opts)
        inst.startClient4('tel-nav-check')
        inst.setServer(server)
        end = time.monotonic() + connect_timeout
        while not inst.isConnected() and time.monotonic() < end:
            time.sleep(0.05)
        if not inst.isConnected():
            return None
        time.sleep(0.3)  # 連上時先收到的是現在的值，不算
        for s in (hb, odom, pose, lidar):
            s.readQueue()
        wait(sec)
        clock = NtClock(inst.getServerTimeOffset, ntcore._now)
        poses = pose.readQueue()
        return {'heartbeat': [(v.time / 1e6, v.value) for v in hb.readQueue()],
                'odom': len(odom.readQueue()),
                'poses': len(poses),
                'rio_pose': list(poses[-1].value) if poses else list(pose.get()),
                'lidar': len(lidar.readQueue()),
                'phase': list(phase.get()),
                'status': list(status.get()),
                'server_minus_ros': clock.server_minus(ros_now())}
    finally:
        inst.stopClient()
        ntcore.NetworkTableInstance.destroy(inst)


def yaw_of(t):
    q = t.transform.rotation
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pose_of(t):
    return (t.transform.translation.x, t.transform.translation.y, yaw_of(t))


def lookup(buf, target, source, stamp=None):
    try:
        return pose_of(buf.lookup_transform(target, source, Time() if stamp is None else Time.from_msg(stamp),
                                            timeout=Duration(seconds=0.0)))
    except Exception:  # noqa: BLE001  （tf2 的各種例外：還沒有、太舊、外插）
        return None


class Collector:
    """spin 的時候收的東西。"""

    def __init__(self, node):
        self.node = node
        self.connected, self.offsets, self.resync = [], [], []
        self.phase = self.half = None
        # costmap 標記用的：avoid_balls true 是 /scan_obstacles、false 是 /scan_no_balls（兩個都收，之後看參數）
        self.scans = {'/scan': [], '/scan_filtered': [], '/scan_obstacles': [], '/scan_no_balls': []}
        self.amcl = None
        self.grid = None
        self.grid_info = None
        node.create_subscription(Bool, '/tel/nt_connected', lambda m: self.connected.append(m.data), 10)
        node.create_subscription(Float64, '/tel/server_time_offset', lambda m: self.offsets.append(m.data), 10)
        node.create_subscription(String, '/tel/server_time_resync', lambda m: self.resync.append(json.loads(m.data)), 10)
        node.create_subscription(String, '/tel/phase', lambda m: setattr(self, 'phase', m.data), LATCHED)
        node.create_subscription(String, '/tel/half', lambda m: setattr(self, 'half', m.data), LATCHED)
        for topic in self.scans:
            node.create_subscription(LaserScan, topic, lambda m, t=topic: self._scan(t, m), qos_profile_sensor_data)
        node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: setattr(self, 'amcl', m), LATCHED)
        node.create_subscription(OccupancyGrid, '/global_costmap/costmap', self._grid, LATCHED)
        node.create_subscription(OccupancyGridUpdate, '/global_costmap/costmap_updates', self._grid_update, 10)

    def _scan(self, topic, msg):
        lst = self.scans[topic]
        lst.append((time.monotonic(), msg))
        del lst[:-MAX_SCANS * 3]

    def _grid(self, m):
        self.grid_info = (m.info.origin.position.x, m.info.origin.position.y, m.info.resolution)
        self.grid = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)

    def _grid_update(self, u):
        if self.grid is None:
            return
        self.grid[u.y:u.y + u.height, u.x:u.x + u.width] = np.array(u.data, dtype=np.int16).reshape(u.height, u.width)


def scan_checks(r, col, buf, obstacles_topic, half):
    """掃描的假點、costmap（要 TF map → laser）。回傳有沒有 TF。"""
    base_laser = lookup(buf, 'base_link', 'laser')
    if base_laser is None:
        r.bad('查不到 TF base_link → laser（laser_tf 靜態 TF，config/lidar_mount.yaml）')
        return False
    filtered = [m for _, m in col.scans['/scan_filtered'][-MAX_SCANS:]]
    placed = [(m, lookup(buf, 'map', 'laser', m.header.stamp)) for m in filtered]
    placed = [(m, p) for m, p in placed if p is not None]
    if not placed:
        r.skip('沒接 roboRIO：沒有 TF map → laser（要 roboRIO 的里程計＋AMCL），掃描沒辦法跟地圖比')
        return False
    boxes = map_points.box_array()
    x_max = max(b[2] for b in boxes) + MAP_EXTENT_MARGIN
    dists, self_band, fx, fy = [], [], [], []
    for m, p in placed:
        xs, ys = checks.scan_points(m.ranges, m.angle_min, m.angle_increment, p, range_min=m.range_min)
        bx, by = checks.scan_points(m.ranges, m.angle_min, m.angle_increment, base_laser, range_min=m.range_min)
        d = map_points.distance_to_boxes(xs, ys, boxes)
        inside = (xs >= -MAP_EXTENT_MARGIN) & (xs <= x_max) & (ys >= -MAP_EXTENT_MARGIN) & \
            (ys <= checks.field_spec.WORK_AREA_WIDTH + MAP_EXTENT_MARGIN)
        dists.append(d[inside])
        fd = checks.frame_distance(bx, by)
        not_map = d > map_points.DEFAULT_MARGIN
        self_band.append(int(np.sum(not_map & (fd > 0) & (fd <= map_points.SELF_MARGIN))))
        keep = not_map & (fd > map_points.SELF_MARGIN) & checks.in_field(xs, ys)
        fx.append(xs[keep])
        fy.append(ys[keep])
    checks.map_match_check(r, np.concatenate(dists))
    obstacles = [m for _, m in col.scans[obstacles_topic][-MAX_SCANS:]]
    near = []
    for m in obstacles:
        bx, by = checks.scan_points(m.ranges, m.angle_min, m.angle_increment, base_laser, range_min=m.range_min)
        fd = checks.frame_distance(bx, by)
        near.append(int(np.sum((fd > 0) & (fd <= checks.NEAR_ROBOT))))
    checks.near_robot_check(r, near)
    checks.self_band_check(r, self_band)
    checks.field_points_check(r, np.concatenate(fx), np.concatenate(fy), len(placed))
    if half == 'SECOND':
        r.info('（下半場：對手會在場地裡）')
    robot = lookup(buf, 'map', 'base_link')
    if col.grid is None:
        r.bad('沒收到 /global_costmap/costmap：planner_server 沒開好？')
    elif robot is None:
        r.bad('查不到 TF map → base_link，沒辦法看 costmap')
    else:
        checks.costmap_check(r, col.grid, col.grid_info, robot)
    return True


def ros_checks(r, node, server, journal_text, lidar_usb):
    lidar_connected = bool(lidar_usb)
    col = Collector(node)
    buf = Buffer(cache_time=Duration(seconds=15.0))
    TransformListener(buf, node)
    spin_for(node, 2.0)  # 收 latched 的、/tel/nt_connected（1 Hz）、掃描、TF
    bridge = get_params(node, '/nav_bridge', ['nt_server'])
    states = lifecycle_states(node, checks.LIFECYCLE_NODES)
    # NT（收的時候一邊 spin、收掃描）：lifecycle 要知道有沒有接 roboRIO（Nav2 等 TF 是不是正常的）
    sample = nt_sample(server, lambda: ros_time(node), wait=lambda sec: spin_for(node, sec))
    rio_connected = sample is not None
    # ros2 node list：20 幾個節點的 DDS 探索要幾秒才找齊（11/12 在 Pi 上 3 秒時還缺 amcl 等）；到這裡已經 5 秒以上，還缺的話
    # 最多再等 4 秒
    want = set(checks.CORE_NODES)
    end = time.monotonic() + 4.0
    while True:
        names = [ns.rstrip('/') + '/' + n for n, ns in node.get_node_names_and_namespaces() if n != node.get_name()]
        if want <= set(names) or time.monotonic() >= end:
            break
        spin_for(node, 0.5)
    programs = checks.process_programs()
    # 服務的 avoid_balls（costmap 標記用 /scan_obstacles 還是 /scan_no_balls）：opponent_tracker 的 publish_no_balls；問不到的話看
    # 哪個 topic 有資料
    tracker = get_params(node, '/opponent_tracker', ['publish_no_balls', 'halves'], timeout=3.0)
    if tracker is not None:
        avoid_balls = not tracker.get('publish_no_balls', False)
    else:
        avoid_balls = not (col.scans['/scan_no_balls'] and not col.scans['/scan_obstacles'])
    obstacles_topic = '/scan_obstacles' if avoid_balls else '/scan_no_balls'

    r.section('節點')
    checks.node_check(r, names, programs, lidar_connected, avoid_balls)
    r.info(f'設定：avoid_balls {"true（Nav2 繞開球，costmap 用 /scan_obstacles）" if avoid_balls else "false（Nav2 不繞球，costmap 用 /scan_no_balls）"}'
           + (f'；對手追蹤的半場 {tracker.get("halves")}' if tracker else '（問不到 opponent_tracker 的參數，看哪個掃描有資料）'))

    r.section('lifecycle')
    checks.lifecycle_check(r, states, rio_connected, checks.watchdog_states(journal_text))
    checks.lost_contact_check(r, journal_text, states)
    lags, worst = checks.lag_warnings(journal_text)
    if lags:
        r.info(f'nav_bridge 停過 {lags} 次（100 Hz 的迴圈晚到 0.1 s 以上，最久 {worst} ms；剛開機、nav_bridge 重開後一次是正常的）')

    r.section(f'NT（roboRIO {server}）')
    bridge_server = (bridge or {}).get('nt_server')
    if bridge_server is None:
        r.bad('讀不到 nav_bridge 的 nt_server（nav_bridge 沒開？）')
    elif bridge_server != server:
        r.bad(f'nav_bridge 連的是 {bridge_server}，不是 {server}（測試用的設定？服務的 start_nav.sh 不要加 nt_server:=）')
    if sample is None:
        r.absent('roboRIO', f'roboRIO：這片 Pi 連不到 {server}:5810 的 NT server（roboRIO 開了沒、網路線、這片 Pi 的 IP '
                 '10.69.98.11/24）')
        r.skip('heartbeat、/rio/odom、/rio/pose、NT 時鐘漂移：沒接 roboRIO，沒檢查')
        if col.connected and col.connected[-1]:
            r.bad('可是 nav_bridge 說連上了（/tel/nt_connected 是 true）：nt_server 是別的位址？')
    else:
        if not col.connected:
            r.bad('nav_bridge 沒在送 /tel/nt_connected（nav_bridge 沒開？）')
        else:
            r.check(col.connected[-1], 'nav_bridge 連上 roboRIO 了' if col.connected[-1] else
                    'nav_bridge 還沒連上 roboRIO（這個檢查連得上）：nav_bridge 的 nt_server 對嗎？看 log')
        checks.heartbeat_check(r, sample['heartbeat'], NT_SAMPLE_SEC)
        checks.rate_check(r, 'roboRIO 送的 /rio/odom', sample['odom'], NT_SAMPLE_SEC, 100.0)
        checks.rate_check(r, 'roboRIO 送的 /rio/pose', sample['poses'], NT_SAMPLE_SEC, 50.0)
        checks.clock_drift_check(r, sample['server_minus_ros'], col.offsets[-1] if col.offsets else None)
        checks.resync_check(r, col.resync[-1] if col.resync else None)
        r.info(f'/rio/phase {sample["phase"] or "（還沒送）"}；/pi/nav/status {sample["status"] or "（還沒送）"}；'
               f'{NT_SAMPLE_SEC:g} 秒送了 /pi/lidar/pose {sample["lidar"]} 筆（AMCL 只在車子動的時候更新，停著是 0）')

    r.section('LiDAR')
    publishers = sorted({i.node_name for i in node.get_publishers_info_by_topic('/scan')})
    scan_msgs = col.scans['/scan']
    if lidar_connected:
        dev = lidar_usb[0]
        r.check(os.path.exists('/dev/rplidar'), f'LiDAR 接上了：{dev["name"] or "CP210x"}（USB {dev["speed"]:g}M）' +
                ('，/dev/rplidar' if os.path.exists('/dev/rplidar') else '，可是沒有 /dev/rplidar（udev 規則：install.sh）'))
    else:
        r.absent('LiDAR', 'LiDAR：USB 上沒有 RPLIDAR C1（CP210x 10c4:ea60）、沒有 /dev/rplidar：USB 線、LiDAR 有沒有在轉')
    fake = [p for p in publishers if p != 'sllidar_node']
    if fake:
        r.info(f'/scan 是 {"、".join(fake)} 發的（不是 LiDAR：測試用的合成掃描或 rosbag）' +
               ('，下面照樣檢查' if not lidar_connected else ''))
    if not scan_msgs:
        if lidar_connected:
            r.bad('LiDAR 接上了，但沒收到 /scan：sllidar_node 有沒有在跑（journalctl 找 sllidar）')
        else:
            r.skip('/scan 的頻率、掃描的假點、AMCL：沒接 LiDAR，沒檢查')
        return
    checks.scan_rate_check(r, '/scan', [t for t, _ in scan_msgs])
    checks.scan_valid_check(r, [(len(m.ranges), int(np.sum(np.isfinite(m.ranges) & (np.asarray(m.ranges) >= m.range_min))))
                                for _, m in scan_msgs])
    checks.scan_rate_check(r, '/scan_filtered（laser_filters）', [t for t, _ in col.scans['/scan_filtered']])
    obstacles = col.scans[obstacles_topic]
    if obstacles or rio_connected:
        checks.scan_rate_check(r, f'{obstacles_topic}（costmap 標記用）', [t for t, _ in obstacles])
    else:
        r.skip(f'{obstacles_topic}：沒接 roboRIO（沒有 TF map → laser），沒有資料')

    r.section('掃描的假點')
    scan_checks(r, col, buf, obstacles_topic, col.half)

    r.section('AMCL')
    m = col.amcl
    if m is None:
        if rio_connected:
            r.bad('沒收到 /amcl_pose：AMCL 沒開好？（看上面 lifecycle）')
        else:
            r.skip('沒接 roboRIO：AMCL 要 roboRIO 的里程計（TF odom → base_link）才會算位姿')
        return
    p = m.pose.pose
    pose = (p.position.x, p.position.y,
            math.atan2(2.0 * (p.orientation.w * p.orientation.z), 1.0 - 2.0 * p.orientation.z ** 2))
    cov = m.pose.covariance
    sig = tuple(math.sqrt(max(0.0, c)) for c in (cov[0], cov[7], cov[35]))
    checks.amcl_check(r, pose, sig)
    if sample is not None and len(sample['rio_pose']) >= 3:
        checks.rio_pose_check(r, pose, sample['rio_pose'][:3])


def main(argv=None):
    p = argparse.ArgumentParser(description='定位避障 Pi 的賽前檢查')
    p.add_argument('--nt-server', default=DEFAULT_SERVER,
                   help=f'roboRIO（NT server）的位址（預設 {DEFAULT_SERVER}）；沒有 roboRIO、用假的 roboRIO 測時給 127.0.0.1')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace', line_buffering=True)
    r = checks.Report(echo=True)
    r.title(f'定位避障 Pi 賽前檢查（{socket.gethostname()}）')
    lidar_usb = checks.lidar_devices(checks.usb_devices())

    r.section('服務')
    props = systemctl_show(SERVICE, ('ActiveState', 'UnitFileState', 'NRestarts', 'ActiveEnterTimestampMonotonic',
                                     'InvocationID'))
    # 服務沒在跑（測試時停掉了）：上一次的 log 不算（停服務時卡在 activating 的 controller_server 會 abort）
    journal_text = journal(props.get('InvocationID')) if props.get('ActiveState') == 'active' else ''
    up = checks.service_check(r, SERVICE, props, journal_text, time.monotonic(), bool(lidar_usb))
    checks.remove_ipc_check(r, subprocess.run(
        ['busctl', 'get-property', 'org.freedesktop.login1', '/org/freedesktop/login1', 'org.freedesktop.login1.Manager',
         'RemoveIPC'], capture_output=True, text=True).stdout)
    if up is not None and up < 30:
        r.info(f'服務剛開 {up:.0f} 秒：Nav2、AMCL 可能還沒開好，NG 的話等 30 秒再跑一次')

    print('     （收節點、掃描、roboRIO 的資料，約 8 秒；沒接 roboRIO 時多等 3 秒）', flush=True)
    rclpy.init()
    node = rclpy.create_node('prematch_check')
    try:
        ros_checks(r, node, args.nt_server, journal_text, lidar_usb)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    r.section('Pi')
    checks.temperature_check(r, checks.read_temps(), checks.passive_trip())
    checks.cpufreq_check(r, checks.read_cpufreq())
    checks.disk_check(r, shutil.disk_usage(os.path.expanduser('~')).free)
    r.title(f'賽前檢查：{r.tally()}')
    if r.missing:
        print(f'{"、".join(r.missing)} 接好之後再跑一次（「--」的那幾項要接上才檢查得到）')
    print('程式看不到的（風扇、線、電源、LiDAR）照 README.md「賽前檢查」的清單看一遍')
    return 1 if r.failed() else 0


if __name__ == '__main__':
    sys.exit(main())
