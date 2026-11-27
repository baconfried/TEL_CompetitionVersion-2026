"""checks.py：賽前檢查的判斷（假的 /sys 資料夾、假的 log、合成的掃描）。"""

import ast
import math
import os
from collections import Counter

import numpy as np

from tel_nav_bringup import checks, field_spec, map_points
from tel_nav_bringup.checks import Report

HERE = os.path.dirname(os.path.abspath(__file__))


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)


def lines_with(r, prefix):
    return [line for line in r.lines if line.startswith(prefix)]


# ---------------- Report ----------------
def test_report_absent_and_tally():
    r = Report()
    r.ok('a')
    assert r.tally() == '全部 OK' and not r.failed()
    r.absent('roboRIO', 'roboRIO：連不到')
    r.skip('heartbeat：沒接 roboRIO，沒檢查')
    r.skip('時鐘漂移')
    r.absent('LiDAR', 'LiDAR：USB 上沒有')
    r.absent('roboRIO', '又一次')
    assert r.lines[1].startswith('沒接 roboRIO') and r.lines[2].startswith('--   ')
    assert r.tally() == '沒接 roboRIO、LiDAR（2 項因此沒檢查）；其他全部 OK' and r.failed() and r.ng == 0
    r.warn('w')
    assert r.tally().endswith('其他全部 OK（1 項注意）')
    r.bad('x')
    assert r.tally() == '沒接 roboRIO、LiDAR（2 項因此沒檢查）；1 項 NG、1 項注意'
    r = Report()
    r.warn('w')
    assert r.tally() == '全部 OK（1 項注意）' and not r.failed()


# ---------------- 讀 /sys（跟視覺 Pi 一樣） ----------------
def test_temps_and_trip(tmp_path):
    z0 = tmp_path / 'class/thermal/thermal_zone0'
    write(z0 / 'type', 'soc-thermal\n')
    write(z0 / 'temp', '48076\n')
    write(z0 / 'trip_point_0_type', 'passive\n')
    write(z0 / 'trip_point_0_temp', '85000\n')
    write(z0 / 'trip_point_1_type', 'passive\n')
    write(z0 / 'trip_point_1_temp', '75000\n')
    write(z0 / 'trip_point_2_type', 'critical\n')
    write(z0 / 'trip_point_2_temp', '115000\n')
    assert checks.read_temps(str(tmp_path)) == {'soc-thermal': 48.076}
    assert checks.passive_trip(str(tmp_path)) == 75.0
    assert checks.passive_trip(str(tmp_path / 'nothing')) is None
    for temp, prefix in ((45.0, 'OK'), (66.0, '注意'), (75.0, 'NG')):
        r = Report()
        checks.temperature_check(r, {'soc-thermal': temp, 'gpu-thermal': 40.0}, 75.0)
        assert r.lines[0].startswith(prefix), r.lines


def make_policy(root, name, cpus, cur, mx, hw, gov='performance'):
    p = root / 'devices/system/cpu/cpufreq' / name
    for f, v in (('related_cpus', cpus), ('scaling_cur_freq', cur), ('scaling_max_freq', mx),
                 ('cpuinfo_max_freq', hw), ('scaling_governor', gov)):
        write(p / f, f'{v}\n')


def test_cpufreq_and_throttle(tmp_path):
    make_policy(tmp_path, 'policy0', '0 1 2 3', 1800000, 1800000, 1800000)
    make_policy(tmp_path, 'policy4', '4 5', 2352000, 2352000, 2352000)
    pols = checks.read_cpufreq(str(tmp_path))
    r = Report()
    checks.cpufreq_check(r, pols)
    assert r.ng == 0 and 'CPU 0-3 1800、4-5 2352 MHz（performance）' in r.lines[0]
    make_policy(tmp_path, 'policy6', '6 7', 1608000, 1608000, 2256000)
    r = Report()
    checks.cpufreq_check(r, checks.read_cpufreq(str(tmp_path)))
    assert r.ng == 1 and '6-7 最高只能 1608' in r.lines[0]


def test_lidar_usb(tmp_path):
    for name, vendor, product, label in (('1-1', '10c4', 'ea60', 'CP2102N USB to UART Bridge Controller'),
                                         ('usb1', '1d6b', '0002', 'EHCI Host Controller')):
        d = tmp_path / 'bus/usb/devices' / name
        write(d / 'idVendor', vendor)
        write(d / 'idProduct', product)
        write(d / 'speed', '12')
        write(d / 'product', label)
    found = checks.lidar_devices(checks.usb_devices(str(tmp_path)))
    assert len(found) == 1 and found[0]['name'].startswith('CP2102N')
    assert checks.lidar_devices(checks.usb_devices(str(tmp_path / 'none'))) == []


def test_program_name():
    assert checks.program_name(['/usr/bin/python3', '/home/ros2/ros2_ws/install/tel_nav_bridge/lib/tel_nav_bridge/nav_bridge',
                                '--ros-args']) == 'nav_bridge'
    assert checks.program_name(['/opt/ros/jazzy/lib/nav2_amcl/amcl', '--ros-args']) == 'amcl'
    assert checks.program_name(['/usr/bin/python3', '/opt/ros/jazzy/bin/ros2', 'launch', 'x']) == 'ros2'
    assert checks.program_name([]) == ''


def test_process_programs(tmp_path):
    write(tmp_path / '101/cmdline', '/usr/bin/python3\0/home/ros2/ros2_ws/install/tel_nav_bridge/lib/tel_nav_bridge/nav_bridge\0'
          '--ros-args\0')
    write(tmp_path / '102/cmdline', '/opt/ros/jazzy/lib/nav2_map_server/map_server\0--ros-args\0')
    write(tmp_path / '103/cmdline', '/opt/ros/jazzy/lib/nav2_map_server/map_server\0')
    write(tmp_path / '104/cmdline', '')  # 核心的執行緒：沒有 cmdline
    write(tmp_path / 'self/cmdline', 'x\0')
    assert checks.process_programs(str(tmp_path)) == Counter({'nav_bridge': 1, 'map_server': 2})


def test_disk():
    r = Report()
    for gb in (0.5, 2.0, 7.4):
        checks.disk_check(r, gb * 2**30)
    assert [line[:2] for line in r.lines] == ['NG', '注意', 'OK']


def test_nav2_nodes_match_launch():
    """checks 的 NAV2_NODES、LOCALIZATION_NODES 跟 nav.launch.py 一樣（launch 檔要 ROS 才 import 得了，直接讀原始碼）。"""
    path = os.path.join(HERE, '..', 'launch', 'nav.launch.py')
    tree = ast.parse(open(path, encoding='utf-8').read())
    values = {t.id: ast.literal_eval(n.value) for n in tree.body if isinstance(n, ast.Assign)
              for t in n.targets if isinstance(t, ast.Name) and t.id in ('NAV2_NODES', 'LOCALIZATION_NODES')}
    assert tuple(values['NAV2_NODES']) == checks.NAV2_NODES
    assert tuple(values['LOCALIZATION_NODES']) == checks.LOCALIZATION_NODES


# ---------------- 服務、log ----------------
PROPS = {'ActiveState': 'active', 'UnitFileState': 'enabled', 'NRestarts': '0',
         'ActiveEnterTimestampMonotonic': '1000000000'}
SLLIDAR_DIED = ("[ERROR] [sllidar_node-2]: process has died [pid 1, exit code 255, cmd '/home/ros2/x']\n"
                '[INFO] [sllidar_node-3]: process started with pid [2]\n')


def test_service_check():
    r = Report()
    up = checks.service_check(r, checks.SERVICE, PROPS, 'ok\n', 1000.0 + 7920)
    assert r.ng == 0 and r.warnings == 0 and '已經跑了 2 小時 12 分' in r.lines[0] and up == 7920
    # 沒接 LiDAR：sllidar_node 一直重開不算
    r = Report()
    checks.service_check(r, checks.SERVICE, PROPS, SLLIDAR_DIED * 5, 2000.0, lidar_connected=False)
    assert r.ng == 0 and r.warnings == 0 and '因為沒接 LiDAR 一直重開，不算' in r.lines[1]
    # 接了 LiDAR 還結束 → 注意（USB 鬆了？）
    r = Report()
    checks.service_check(r, checks.SERVICE, PROPS, SLLIDAR_DIED, 2000.0, lidar_connected=True)
    assert r.ng == 0 and r.warnings == 1 and 'sllidar_node 結束過 1 次' in lines_with(r, '注意')[0]
    # 別的節點掛掉 → NG
    died = "[ERROR] [amcl-7]: process has died [pid 3, exit code -11, cmd 'x']\n" * 2
    r = Report()
    checks.service_check(r, checks.SERVICE, dict(PROPS, UnitFileState='disabled', NRestarts='2'), died + SLLIDAR_DIED,
                         2000.0, lidar_connected=False)
    assert r.ng == 1 and r.warnings == 2
    assert 'amcl 2 次' in lines_with(r, 'NG')[0] and 'exit code -11]' in lines_with(r, 'NG')[0]
    r = Report()
    assert checks.service_check(r, checks.SERVICE, {'ActiveState': 'inactive', 'UnitFileState': 'enabled'}, '', 0) is None
    assert r.ng == 1


WATCHDOG_LOG = """\
[lifecycle_watchdog-12] [INFO] [1793375521.2] [lifecycle_watchdog]: map_server：None → active
[lifecycle_watchdog-12] [INFO] [1793375521.3] [lifecycle_watchdog]: amcl：None → active
[lifecycle_watchdog-12] [INFO] [1793375525.0] [lifecycle_watchdog]: controller_server：None → activating
"""
LOST = ('[lifecycle_watchdog-12] [INFO] [1793375600.5] [lifecycle_watchdog]: amcl：active → None'
        '（連續 4 次問不到：當掉了、正在 activate 等 TF，或 DDS 收不到）\n'
        '[nav_bridge-1] [WARN] [1793375600.9] [nav_bridge]: AMCL 不見了（連續 4 次問不到：當掉了，或 DDS 收不到）：'
        'launch 會重開它\n')


def test_watchdog_states():
    assert checks.watchdog_states(WATCHDOG_LOG) == {'map_server': 'active', 'amcl': 'active',
                                                    'controller_server': 'activating'}
    assert checks.watchdog_states(WATCHDOG_LOG + LOST)['amcl'] == 'None'


def test_lost_contact_check():
    states = dict.fromkeys(checks.LIFECYCLE_NODES, 'active')
    r = Report()
    checks.lost_contact_check(r, WATCHDOG_LOG, states)
    assert r.lines == ['OK   log 裡沒有「連續 4 次問不到」']
    # 問不到、後來恢復了 → 注意
    r = Report()
    checks.lost_contact_check(r, WATCHDOG_LOG + LOST, states)
    assert r.warnings == 1 and r.ng == 0 and 'amcl' in r.lines[0] and '現在都問得到了' in r.lines[0]
    # 現在還問不到 → NG，叫你重開服務
    r = Report()
    checks.lost_contact_check(r, WATCHDOG_LOG + LOST, dict(states, amcl=None, map_server=None))
    assert r.ng == 1 and 'map_server、amcl 還是問不到' in r.lines[0] and 'systemctl restart' in r.lines[0]
    # 真的掛掉、launch 重開的（重開前一定問不到）不算
    died = "[ERROR] [amcl-7]: process has died [pid 3, exit code -9, cmd 'x']\n"
    r = Report()
    checks.lost_contact_check(r, WATCHDOG_LOG + died + LOST, states)
    assert r.ng == 0 and r.warnings == 0


def test_remove_ipc_check():
    for out, prefix in (('b false\n', 'OK'), ('b true\n', 'NG'), ('', '注意'), (None, '注意')):
        r = Report()
        checks.remove_ipc_check(r, out)
        assert r.lines[0].startswith(prefix), (out, r.lines)


def test_lag_warnings():
    text = ('[nav_bridge-1] [WARN] [1.0] [nav_bridge]: nav_bridge 停了 135 ms（100 Hz 的迴圈晚到：…）\n'
            '[nav_bridge-1] [WARN] [2.0] [nav_bridge]: nav_bridge 停了 335 ms（100 Hz 的迴圈晚到：…）\n')
    assert checks.lag_warnings(text) == (2, 335)
    assert checks.lag_warnings('') == (0, 0)


# ---------------- 節點、lifecycle ----------------
ALL_NODES = list(checks.CORE_NODES) + ['/scan_filter'] * 5 + ['/scan_obstacles', '/sllidar_node',
                                                                '/local_costmap/local_costmap',
                                       '/global_costmap/global_costmap', '/transform_listener_impl_aaaa5555',
                                       '/bt_navigator_navigate_to_pose_rclcpp_node', '/launch_ros_1234',
                                       '/_ros2cli_daemon_98_x']
PROCS = Counter(dict(checks.NODE_PROGRAMS, scan_obstacles=1, sllidar_node=1, ros2=1))


def test_node_check_ok():
    r = Report()
    checks.node_check(r, ALL_NODES, PROCS)
    assert r.ng == 0 and r.warnings == 0, r.lines
    assert '17 個節點各一個' in r.lines[0]
    assert r.lines[1] == '     其他節點：/global_costmap/global_costmap、/local_costmap/local_costmap'
    # avoid_balls:=false：scan_obstacles 不開
    r = Report()
    checks.node_check(r, [n for n in ALL_NODES if n != '/scan_obstacles'], PROCS - Counter(scan_obstacles=1),
                      avoid_balls=False)
    assert r.ng == 0, r.lines
    # 沒接 LiDAR：sllidar_node 剛好在重開、不在也沒關係
    r = Report()
    checks.node_check(r, [n for n in ALL_NODES if n != '/sllidar_node'], PROCS - Counter(sllidar_node=1),
                      lidar_connected=False)
    assert r.ng == 0, r.lines


def test_node_check_problems():
    names = ALL_NODES + ['/nav_bridge', '/fake_scan', '/foxglove_bridge']
    names.remove('/amcl')
    procs = PROCS + Counter({'nav_bridge': 1, 'fake_scan': 1, 'nav2_test_rio': 1})
    r = Report()
    checks.node_check(r, names, procs)
    ng = lines_with(r, 'NG')
    assert len(ng) == 4, r.lines  # 重複、少了 amcl、nav_bridge 兩個、測試用的
    assert '/nav_bridge' in ng[0] and '/amcl' in ng[1] and 'nav_bridge 2 個（要 1 個）' in ng[2]
    assert 'fake_scan、nav2_test_rio' in ng[3] and r.warnings == 1
    # 接了 LiDAR 但 sllidar_node 不在
    r = Report()
    checks.node_check(r, [n for n in ALL_NODES if n != '/sllidar_node'], PROCS - Counter(sllidar_node=1))
    assert r.ng == 1 and 'sllidar_node 沒在跑' in lines_with(r, 'NG')[0]


def test_lifecycle_all_active():
    r = Report()
    assert checks.lifecycle_check(r, dict.fromkeys(checks.LIFECYCLE_NODES, 'active'), True)
    assert r.ng == 0 and r.lines == ['OK   定位、Nav2 的 8 個 lifecycle 節點都 active']


def test_lifecycle_no_rio():
    """沒接 roboRIO：Nav2 停在 controller_server（get_state 沒回應，watchdog 看到 activating），其他等 TF 的 inactive。"""
    states = dict.fromkeys(checks.LIFECYCLE_NODES, 'active')
    states.update(controller_server=None, planner_server='inactive', velocity_smoother='inactive',
                  bt_navigator='inactive')
    r = Report()
    assert not checks.lifecycle_check(r, states, False, checks.watchdog_states(WATCHDOG_LOG))
    assert r.ng == 0 and r.skipped == 1, r.lines
    assert r.lines[0].startswith('--   沒接 roboRIO：Nav2 停在 controller_server 沒回應（lifecycle_watchdog 最後看到 activating）')
    # 接了 roboRIO 還這樣 → NG
    r = Report()
    checks.lifecycle_check(r, states, True, checks.watchdog_states(WATCHDOG_LOG))
    assert r.ng == 1 and 'Nav2 沒開好' in r.lines[0]
    # 不用 roboRIO 的（AMCL）沒 active → NG（不管有沒有接 roboRIO）
    r = Report()
    checks.lifecycle_check(r, dict(states, amcl='unconfigured'), False)
    assert r.ng == 1 and 'amcl unconfigured' in lines_with(r, 'NG')[0] and r.skipped == 0


# ---------------- NT ----------------
def test_heartbeat_check():
    good = [(i * 0.1, 100 + i) for i in range(20)]
    r = Report()
    checks.heartbeat_check(r, good, 2.0)
    assert r.ng == 0, r.lines
    mixed = [(i * 0.05, (100 + i // 2) if i % 2 else (5 + i // 2)) for i in range(40)]
    r = Report()
    checks.heartbeat_check(r, mixed, 2.0)
    assert r.ng == 1 and '兩個 nav_bridge' in r.lines[0]
    r = Report()
    checks.heartbeat_check(r, [], 2.0)
    assert r.ng == 1


def test_clock_drift_and_resync():
    bridge = 812.25 - 1793384812.1
    for drift_ms, prefix in ((1.2, 'OK'), (7.0, '注意'), (-10.5, 'NG')):
        r = Report()
        checks.clock_drift_check(r, bridge + drift_ms / 1000, bridge)
        assert r.lines[0].startswith(prefix), (drift_ms, r.lines)
        assert (prefix == 'OK') != ('tel-nav.service' in r.lines[0])
    r = Report()
    checks.clock_drift_check(r, bridge, None)
    assert r.ng == 1
    status = {'correction_ms': -25.04, 'since_s': 600.0, 'ppm': -41.7, 'last_sample_s': 12.0, 'samples': 20,
              'rejected': 0, 'failed': 0, 'period_s': 30.0}
    r = Report()
    checks.resync_check(r, status)
    assert r.warnings == 0 and '累積修正 -25.0 ms（約 -41.7 ppm' in r.lines[0]
    r = Report()
    checks.resync_check(r, dict(status, last_sample_s=95.0))
    assert r.warnings == 1


# ---------------- 掃描 ----------------
RIGHT = field_spec.START_POSES['right']


def synthetic_scan(pose, n=720, extra=()):
    """laser 在 pose（map）時，場地（field_map 的長方形）的合成掃描：每道光束打到最近的長方形；extra：多放的長方形
    （x0, y0, x1, y1）。回傳 (ranges, angle_min, angle_increment)。"""
    boxes = list(map_points.box_array()) + [tuple(b) for b in extra]
    inc = 2 * math.pi / n
    angles = -math.pi + inc * np.arange(n)
    ranges = np.full(n, np.inf)
    for k, a in enumerate(angles):
        dx, dy = math.cos(a + pose[2]), math.sin(a + pose[2])
        best = np.inf
        for x0, y0, x1, y1 in boxes:  # 光束跟長方形的交點（slab method）
            t0, t1 = 0.0, 20.0
            for o, d, lo, hi in ((pose[0], dx, x0, x1), (pose[1], dy, y0, y1)):
                if abs(d) < 1e-12:
                    if not lo <= o <= hi:
                        t0, t1 = 1.0, 0.0
                    continue
                a0, a1 = sorted(((lo - o) / d, (hi - o) / d))
                t0, t1 = max(t0, a0), min(t1, a1)
            if t0 <= t1 and t0 > 0.05:
                best = min(best, t0)
        ranges[k] = best if best < 12.0 else np.inf
    return ranges, -math.pi, inc


def test_scan_points_and_map_match():
    ranges, a0, inc = synthetic_scan(RIGHT)
    xs, ys = checks.scan_points(ranges, a0, inc, RIGHT)
    d = map_points.distance_to_boxes(xs, ys, map_points.box_array())
    assert np.isfinite(ranges).mean() > 0.95 and np.median(d) < 0.01
    r = Report()
    assert checks.map_match_check(r, d) > 0.95 and r.lines[0].startswith('OK')
    # AMCL 位姿錯了 20 cm：大部分的點對不上
    xs2, ys2 = checks.scan_points(ranges, a0, inc, (RIGHT[0] + 0.2, RIGHT[1] + 0.15, RIGHT[2] + 0.1))
    r = Report()
    checks.map_match_check(r, map_points.distance_to_boxes(xs2, ys2, map_points.box_array()))
    assert r.ng == 1 and 'AMCL 位姿不對' in r.lines[0]
    r = Report()
    checks.map_match_check(r, [])
    assert r.ng == 1


def test_scan_rate_check():
    r = Report()
    assert abs(checks.scan_rate_check(r, '/scan', [i * 0.1 for i in range(31)]) - 10.0) < 1e-9
    assert r.lines[0].startswith('OK   /scan 10.0 Hz') and '最長間隔 100 ms' in r.lines[0]
    r = Report()
    checks.scan_rate_check(r, '/scan', [i * 0.2 for i in range(20)])
    assert r.ng == 1
    r = Report()
    assert checks.scan_rate_check(r, '/scan', [0.0, 0.1]) == 0.0 and r.ng == 1  # 不到 1 秒


def test_near_robot_and_self_band():
    r = Report()
    checks.near_robot_check(r, [0, 0, 1, 0])
    assert r.lines[0].startswith('OK') and '最多 1 點' in r.lines[0]
    r = Report()
    checks.near_robot_check(r, [5, 6, 4])
    assert r.warnings == 1
    r = Report()
    checks.near_robot_check(r, [])
    assert r.skipped == 1
    r = Report()
    checks.self_band_check(r, [12, 14, 13])
    assert '車框外 6 cm 內' in r.lines[0] and '平均每圈 13.0 點' in r.lines[0]
    xs = np.array([0.0, 0.27, 0.40, -0.25])
    ys = np.array([0.0, 0.0, 0.40, -0.30])
    assert np.allclose(checks.frame_distance(xs, ys), [0.0, 0.02, math.hypot(0.15, 0.15), 0.05])


def test_clusters_and_field_points():
    rng = np.random.default_rng(0)
    # 一台對手（0.5 m 方形的一面）、一顆球、一道 2 m 長的弧線（打到地板）
    opp = (np.full(30, 2.05) + rng.normal(0, 0.01, 30), np.linspace(1.95, 2.45, 30))
    ball = (np.full(5, 3.5) + rng.normal(0, 0.005, 5), np.full(5, 1.0) + rng.normal(0, 0.005, 5))
    th = np.linspace(-0.6, 0.6, 80)
    arc = (0.3 + 1.7 * np.cos(th), 0.3 + 1.7 * np.sin(th) + 1.2)
    groups = checks.clusters(np.r_[opp[0], ball[0]], np.r_[opp[1], ball[1]])
    assert len(groups) == 2 and groups[0][2] == 30 and abs(groups[0][1] - 2.2) < 0.05 and groups[0][3] < 0.7
    r = Report()
    checks.field_points_check(r, np.r_[opp[0], ball[0]], np.r_[opp[1], ball[1]], scans=1)
    assert r.warnings == 0 and '2 群' in r.lines[0]
    r = Report()
    checks.field_points_check(r, np.r_[opp[0], arc[0]], np.r_[opp[1], arc[1]], scans=1)
    assert r.warnings == 1 and '打到地板' in r.lines[0]
    r = Report()
    assert checks.field_points_check(r, [], [], scans=3) == [] and r.lines[0].startswith('OK')
    assert list(checks.in_field([0.05, 2.0, 5.05, 5.2], [2.0, 2.0, 2.0, 2.0])) == [False, True, True, False]


def test_costmap_check():
    res, ox, oy = 0.02, -0.5, -0.5
    grid = np.zeros((252, 431), dtype=np.int16)
    # 牆（地圖上的）：y < 0 一排 LETHAL；牆邊膨脹到 0.25 m 是 99
    def cell(x, y):
        return int((y - oy) // res), int((x - ox) // res)
    for x in np.arange(-0.5, 5.0, res):
        grid[cell(x, -0.01)] = 100
        for d in np.arange(0.0, 0.25, res):
            j, i = cell(x, d + 0.005)
            grid[j, i] = max(grid[j, i], 99)
    r = Report()
    assert checks.costmap_check(r, grid, (ox, oy, res), RIGHT) == (0, 0)
    assert r.ng == 0 and r.warnings == 0, r.lines
    # LiDAR 在車子旁邊標了一格障礙物（不是牆）
    j, i = cell(0.55, 0.30)
    grid[j, i] = 100
    r = Report()
    assert checks.costmap_check(r, grid, (ox, oy, res), RIGHT)[1] == 1 and r.warnings == 1
    # 車中心在膨脹區裡 → NG
    grid[cell(0.30, 0.30)] = 99
    r = Report()
    checks.costmap_check(r, grid, (ox, oy, res), RIGHT)
    assert r.ng == 1 and 'Theta*' in r.lines[0]
    r = Report()
    checks.costmap_check(r, grid, (ox, oy, res), (20.0, 2.0, 0.0))
    assert r.ng == 1 and '外面' in r.lines[0]


def test_amcl_and_rio_pose():
    r = Report()
    checks.amcl_check(r, (0.31, 0.29, 0.01), (0.01, 0.012, 0.005))
    assert r.lines[0].startswith('OK') and '離右邊起始框 1 cm、1°' in r.lines[0] and len(r.lines) == 1
    r = Report()
    checks.amcl_check(r, (0.30, 3.70, 0.0), (0.0, 0.0002, 0.0))
    assert r.ng == 0 and r.warnings == 0 and '還沒更新過' in r.lines[0] and '左邊起始框' in r.lines[0]
    r = Report()
    checks.amcl_check(r, (2.5, 2.0, 1.0), (0.3, 0.2, 0.2))
    assert r.warnings == 1 and 'LidarPoseGate 不收' in r.lines[0] and '不在起始框' in r.lines[1]
    r = Report()
    checks.rio_pose_check(r, (0.31, 0.29, 0.01), (0.30, 0.30, 0.0))
    assert r.lines[0].startswith('OK')
    r = Report()
    checks.rio_pose_check(r, (0.30, 0.30, 0.0), (0.30, 3.70, 0.0))
    assert r.warnings == 1 and '左右' in r.lines[0]
