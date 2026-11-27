"""checks.py：端到端測試、賽前檢查的判斷（假的 /sys 資料夾、收到的資料）。"""

import math
from collections import Counter

from tel_vision_bringup import checks
from tel_vision_bringup.checks import Report


def write(path, text):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)


def lines_with(r, prefix):
    return [line for line in r.lines if line.startswith(prefix)]


# ---------------- 讀 /sys ----------------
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
    z1 = tmp_path / 'class/thermal/thermal_zone1'
    write(z1 / 'type', 'npu-thermal\n')
    write(z1 / 'temp', '51000\n')
    assert checks.read_temps(str(tmp_path)) == {'soc-thermal': 48.076, 'npu-thermal': 51.0}
    assert checks.passive_trip(str(tmp_path)) == 75.0
    assert checks.passive_trip(str(tmp_path / 'nothing')) is None


def make_policy(root, name, cpus, cur, mx, hw, gov='performance'):
    p = root / 'devices/system/cpu/cpufreq' / name
    for f, v in (('related_cpus', cpus), ('scaling_cur_freq', cur), ('scaling_max_freq', mx),
                 ('cpuinfo_max_freq', hw), ('scaling_governor', gov)):
        write(p / f, f'{v}\n')


def test_cpufreq_and_throttle(tmp_path):
    make_policy(tmp_path, 'policy0', '0 1 2 3', 1800000, 1800000, 1800000)
    make_policy(tmp_path, 'policy4', '4 5', 2352000, 2352000, 2352000)
    pols = checks.read_cpufreq(str(tmp_path))
    assert [p['cur'] for p in pols] == [1800, 2352]
    assert checks.throttled(pols) == []
    r = Report()
    checks.cpufreq_check(r, pols)
    assert r.ng == 0 and 'CPU 0-3 1800、4-5 2352 MHz（performance）' in r.lines[0]
    # 過熱時 thermal 壓低 scaling_max；performance 模式下目前的比最高低也算
    make_policy(tmp_path, 'policy6', '6 7', 1608000, 1608000, 2256000)
    make_policy(tmp_path, 'policy4', '4 5', 2016000, 2352000, 2352000)
    slow = checks.throttled(checks.read_cpufreq(str(tmp_path)))
    assert len(slow) == 2 and '6-7 最高只能 1608' in slow[1]
    # ondemand 之類的，閒著時本來就比較低
    make_policy(tmp_path, 'policy4', '4 5', 408000, 2352000, 2352000, 'schedutil')
    assert len(checks.throttled(checks.read_cpufreq(str(tmp_path)))) == 1


def test_usb_realsense(tmp_path):
    for name, vendor, product, speed, label in (
            ('2-1', '8086', '0b5c', '5000', 'Intel(R) RealSense(TM) Depth Camera 455'),
            ('1-1', '8086', '0aaa', '12', 'Bluetooth'),
            ('usb2', '1d6b', '0003', '5000', 'xHCI Host Controller')):
        d = tmp_path / 'bus/usb/devices' / name
        write(d / 'idVendor', vendor)
        write(d / 'idProduct', product)
        write(d / 'speed', speed)
        write(d / 'product', label)
    write(tmp_path / 'bus/usb/devices/2-1.0/bInterfaceClass', '09')  # 介面（Pi 上叫 2-1:1.0），沒有 idVendor
    cams = checks.realsense_devices(checks.usb_devices(str(tmp_path)))
    assert len(cams) == 1 and cams[0]['speed'] == 5000 and cams[0]['product'] == '0b5c'


def test_program_name():
    assert checks.program_name(['/usr/bin/python3', '/home/ros2/ros2_ws/install/tel_vision/lib/tel_vision/yolo_aim',
                                '--ros-args']) == 'yolo_aim'
    assert checks.program_name(['/opt/ros/jazzy/lib/realsense2_camera/realsense2_camera_node']) == \
        'realsense2_camera_node'
    assert checks.program_name(['/usr/bin/python3', '/opt/ros/jazzy/bin/ros2', 'run', 'tel_vision', 'fake_camera']) \
        == 'ros2'
    assert checks.program_name([]) == ''


def test_temperature_levels():
    for temp, prefix in ((45.0, 'OK'), (66.0, '注意'), (75.0, 'NG')):
        r = Report()
        checks.temperature_check(r, {'soc-thermal': temp, 'npu-thermal': 40.0}, 75.0)
        assert r.lines[0].startswith(prefix), r.lines


# ---------------- 端到端：LED ----------------
PHASES = [(0.0, 'DISABLED'), (2.0, 'DRIVE'), (5.0, 'IDLE'), (5.02, 'AIM'), (7.0, 'SHOOT'), (11.5, 'DONE'),
          (13.0, 'DRIVE'), (16.0, 'IDLE'), (16.02, 'AIM'), (18.0, 'SHOOT')]
MATCH_IDS = [(0.0, 0), (2.0, 1), (13.0, 2)]


def matches(end=20.0):
    return checks.split_matches(MATCH_IDS, PHASES, end)


def test_split_matches():
    ms = matches()
    assert [(m.id, m.start, m.end) for m in ms] == [(1, 2.0, 13.0), (2, 13.0, 20.0)]
    # DRIVE 比 match_id 早一點點收到也算這一場
    assert ms[1].first('DRIVE') == 13.0 and ms[0].first('AIM') == 5.02
    early = checks.split_matches([(0.0, 0), (2.05, 1)], [(2.0, 'DRIVE'), (5.0, 'AIM')], 9.0)
    assert early[0].first('DRIVE') == 2.0


def test_led_every_match_ok():
    designated = [(0.5, -1), (2.01, -1), (2.2, 2), (13.01, -1), (13.18, 2)]
    r = Report()
    checks.led_section(r, designated, matches(), 2, True, [(2.2, {'status': 'vote', 'latency': 0.06})])
    assert r.ng == 0, r.lines
    assert any('第 1 場：開始後 0.20 s 判斷出 2，到 AIM 時是 2' in line for line in r.lines)


def test_led_wrong_cell_is_ng():
    r = Report()
    checks.led_section(r, [(2.01, -1), (2.2, 2), (8.0, 0)], matches(), 2, False, [(2.2, {'status': 'vote'})])
    assert any('送了錯的格 1 次' in line for line in lines_with(r, 'NG'))


def test_led_late_or_undecided():
    # --aim-pose：第 2 場到 AIM 時還是 −1
    r = Report()
    checks.led_section(r, [(2.01, -1), (2.2, 2), (13.01, -1), (17.0, 2)], matches(), 2, True, [(2.2, {})])
    assert r.ng == 1 and '第 2 場到 AIM 時還沒判斷出 2' in lines_with(r, 'NG')[0]
    # 繞圈轉：一場判斷出來就好
    r = Report()
    checks.led_section(r, [(2.01, -1), (13.01, -1), (17.0, 2)], matches(), 2, False, [(2.2, {})])
    assert r.ng == 0
    r = Report()
    checks.led_section(r, [(2.01, -1), (13.01, -1)], matches(), 2, False, [(2.2, {})])
    assert r.ng == 1 and '一場都沒判斷出' in lines_with(r, 'NG')[0]


def test_led_previous_value_does_not_count():
    # 上一場的 2 在這一場開始之後才收到：要等這一場的 −1 之後才算
    r = Report()
    checks.led_section(r, [(2.01, -1), (2.2, 2), (13.005, 2), (13.01, -1)], matches(), 2, True, [(2.2, {})])
    assert any('第 2 場：沒判斷出來' in line for line in r.lines)


def test_led_skip_no_drive():
    # rio 模式：第 2 場是 roboRIO 手動期間按射擊（一開始就是 AIM），到 AIM 時還是 −1 也不算
    ms = checks.split_matches([(0.0, 0), (2.0, 1), (70.0, 2)],
                              [(0.0, 'DISABLED'), (2.0, 'DRIVE'), (5.0, 'AIM'), (25.0, 'DONE'), (61.0, 'IDLE'),
                               (70.0, 'AIM'), (71.0, 'SHOOT')], 80.0)
    designated = [(2.01, -1), (2.2, 2), (70.01, -1), (70.3, 2)]
    r = Report()
    checks.led_section(r, designated, ms, 2, True, [(2.2, {})], skip_no_drive=True)
    assert r.ng == 0, r.lines
    assert any('第 2 場' in line and '不算' in line for line in r.lines)
    r = Report()
    checks.led_section(r, designated, ms, 2, True, [(2.2, {})])
    assert r.ng == 1 and '第 2 場到 AIM 時還沒判斷出 2' in lines_with(r, 'NG')[0]


def test_rio_section():
    ms = checks.split_matches([(0.0, 0), (10.0, 1)], [(5.0, 'DISABLED'), (10.0, 'DRIVE'), (14.0, 'AIM')], 90.0)
    connected = [(5.0 + i, True) for i in range(80)] + [(85.0, False)]
    poses = [(10.0 + i * 0.02, 0.02) for i in range(int(74 / 0.02))]
    r = Report()
    checks.rio_section(r, connected, poses, [(5.0, 'DISABLED'), (10.0, 'DRIVE'), (14.0, 'AIM')], ms)
    assert r.ng == 0, r.lines
    assert any('50.0 Hz' in line for line in r.lines) and any('之後 20 ms' in line for line in r.lines)
    # 位姿來自未來（時間換算錯）、只收到一半、中途斷線
    bad = [(10.0 + i * 0.04, -0.05) for i in range(int(74 / 0.04))]
    dropped = connected[:30] + [(35.5, False)] + connected[30:]
    r = Report()
    checks.rio_section(r, dropped, bad, [], ms)
    assert r.ng == 3, r.lines
    r = Report()
    checks.rio_section(r, [(1.0, False)], [], [], [])
    assert r.ng == 1 and '一直沒連上' in lines_with(r, 'NG')[0]


def test_led_nothing_lit_and_no_match():
    r = Report()
    checks.led_section(r, [(2.01, -1), (13.01, -1)], matches(), -1, False, [(2.2, {'status': 'dim'})])
    assert r.ng == 0
    r = Report()
    checks.led_section(r, [], [], 2, False)
    assert r.ng == 1 and '一場都沒開始' in r.lines[1]


# ---------------- 端到端：YOLO ----------------
def frame(status, yaw_deg=0.0, pred_deg=0.0, target=6):
    return {'status': status, 'target': target, 'matched': 12, 'yaw': math.radians(yaw_deg),
            'pred_yaw': math.radians(pred_deg), 'ms': [1.9, 21.8, 1.1, 1.0], 'latency': 0.089}


def test_yolo_ok_and_yaw_error():
    debug = [(5.1 + 0.03 * i, frame('found', 1.0 - 2.0, 1.0)) for i in range(50)]
    phases = [(0.0, 'DRIVE'), (5.02, 'AIM')]
    r = Report()
    checks.yolo_section(r, debug, [(5.2, 6, 0.01)], phases, True, yaw_error_deg=2.0)
    assert r.ng == 0, r.lines
    assert any('進 AIM 到第一幀結果：80 ms' in line for line in r.lines)
    r = Report()
    checks.yolo_section(r, debug, [(5.2, 6, 0.01)], phases, True, yaw_error_deg=0.0)
    assert r.ng == 1 and '偏角 − 照位姿算的' in lines_with(r, 'NG')[0]


def test_yolo_missing():
    r = Report()
    checks.yolo_section(r, [], [], [], True)
    assert r.ng == 1
    r = Report()
    checks.yolo_section(r, [], [], [], False)
    assert r.ng == 0
    r = Report()
    debug = [(1.0, frame('none'))] * 8 + [(1.0, frame('found'))] * 2
    checks.yolo_section(r, debug, [], [], True)
    assert r.ng == 2  # 找到 20%、一筆都沒送


# ---------------- 端到端：log、CPU ----------------
LAUNCH_LOG = """\
[INFO] [launch]: Default logging verbosity is set to INFO
[vision_bridge-1] [WARN] [1793375521.257824830] [vision_bridge]: 還沒連上 roboRIO（127.0.0.1）
[led_detector-2] [INFO] [1793375521.3] [led_detector]: 過去 5 秒：影像 80 張（vote 40）；指定格 2
[led_detector-2] [INFO] [1793375526.3] [led_detector]: 過去 5 秒：影像 150 張（vote 150）；指定格 2
[led_detector-2] [INFO] [1793375531.3] [led_detector]: 過去 5 秒：影像 149 張（vote 149）；指定格 2
[led_detector-2] [INFO] [1793375536.3] [led_detector]: 過去 5 秒：影像 151 張（vote 151）；指定格 2
"""


def test_launch_log_ok():
    r = Report()
    checks.launch_log_section(r, LAUNCH_LOG, 30.0)
    assert r.ng == 0 and r.warnings == 0, r.lines
    assert any('每 5 秒收到 150 張影像（中位數，最少 149' in line for line in r.lines)
    assert any('WARN ×1：vision_bridge：還沒連上 roboRIO' in line for line in r.lines)


def test_launch_log_until():
    # fake_rio 結束之後 vision_bridge 一定會說斷線：只看 until 之前的
    text = LAUNCH_LOG + '[vision_bridge-1] [WARN] [1793375540.5] [vision_bridge]: 跟 roboRIO 斷線（ntcore 會自己重連）\n'
    r = Report()
    checks.launch_log_section(r, text, 30.0, until=1793375540.0)
    assert not any('斷線' in line for line in r.lines) and r.ng == 0
    r = Report()
    checks.launch_log_section(r, text, 30.0)
    assert any('WARN ×1：vision_bridge：跟 roboRIO 斷線' in line for line in r.lines)


def test_launch_log_shutdown_ignored():
    # rio 的 --stop-at：launch 收到 SIGINT 之後，yolo_aim 正在 NPU 推論時被打斷的 Traceback、ERROR 不算
    text = LAUNCH_LOG + (
        "[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)\n"
        "[INFO] [yolo_aim-3]: sending signal 'SIGINT' to process[yolo_aim-3]\n"
        "[yolo_aim-3] E Catch exception when running RKNN model.\n"
        "[yolo_aim-3] E Traceback (most recent call last):\n"
        "[yolo_aim-3] KeyboardInterrupt\n"
        "[yolo_aim-3] [ERROR] [1793375537.2] [yolo_aim]: NPU 推論失敗\n"
        "[INFO] [yolo_aim-3]: process has finished cleanly [pid 8886]\n")
    r = Report()
    checks.launch_log_section(r, text, 30.0)
    assert r.ng == 0, r.lines
    assert any('收到 SIGINT 之後' in line for line in r.lines)


def test_launch_log_crash_and_drops():
    text = LAUNCH_LOG.replace('150 張', '60 張').replace('149 張', '61 張') + (
        "[ERROR] [yolo_aim-3]: process has died [pid 8939, exit code -11, cmd '/home/ros2/ros2_ws/install/x']\n"
        '[yolo_aim-3] Traceback (most recent call last):\n'
        '[yolo_aim-3] [ERROR] [1793375540.1] [yolo_aim]: 模型載入失敗，不跑 YOLO：bad\n')
    r = Report()
    checks.launch_log_section(r, text, 30.0)
    ng = lines_with(r, 'NG')
    assert len(ng) == 4, r.lines
    assert ng[0] == 'NG   節點掛掉：[ERROR] [yolo_aim-3]: process has died [pid 8939, exit code -11]'
    assert '掉很多' in ng[-1]


def test_fake_rio_summary():
    text = ('[ 59.00] heartbeat 10 次/秒\n---- 總結 ----\nOK  client 名稱：tel-vision\nNG  heartbeat 沒在跳\n'
            '--  沒收到 aim（沒有開 fake_vision 的話正常）\n    目標 6：10 筆\n')
    r = Report()
    checks.fake_rio_section(r, text)
    assert r.ng == 1 and r.lines[1] == 'OK   client 名稱：tel-vision'
    assert r.lines[3] == '     沒收到 aim（沒有開 fake_vision 的話正常）'
    r = Report()
    checks.fake_rio_section(r, '[  1.00] heartbeat 0 次/秒\n')
    assert r.ng == 1


def policies(cur=2352):
    return [{'policy': 'policy4', 'cpus': '4 5', 'cur': cur, 'max': 2352, 'hw_max': 2352, 'governor': 'performance'}]


def test_cpu_section():
    # 前 2 秒還沒有階段（fake_rio 還沒開）：不算，那時的 90 °C 也不算
    samples = [(float(t), None if t < 2 else 'AIM' if t >= 5 else 'DRIVE',
                {'yolo_aim': 50.0 if t >= 5 else 5.0, 'led_detector': 40.0}, 25.0,
                {'soc-thermal': 90.0 if t < 2 else 50.0 + t}, policies(), {'yolo_aim': 260.0}) for t in range(10)]
    r = Report()
    checks.cpu_section(r, samples, 75.0)
    assert r.ng == 0, r.lines
    text = '\n'.join(r.lines)
    assert 'AIM／SHOOT（5 秒）：led_detector 40%、yolo_aim 50%' in text and '其他時間（3 秒）' in text
    assert '溫度最高 59.0 °C' in text and 'CPU 頻率最低 4-5 2352 MHz' in text
    samples[6] = samples[6][:5] + (policies(1800),) + samples[6][6:]
    r = Report()
    checks.cpu_section(r, samples, 75.0)
    assert r.ng == 1 and '降頻過 1 次' in lines_with(r, 'NG')[0]


# ---------------- 賽前檢查 ----------------
def test_service_check():
    props = {'ActiveState': 'active', 'UnitFileState': 'enabled', 'NRestarts': '0',
             'ActiveEnterTimestampMonotonic': '1000000000'}
    r = Report()
    checks.service_check(r, 'tel-vision.service', props, 'ok\n', 1000.0 + 7920)
    assert r.ng == 0 and r.warnings == 0 and '已經跑了 2 小時 12 分' in r.lines[0]
    r = Report()
    died = "[ERROR] [led_detector-3]: process has died [pid 1, exit code -6, cmd 'x']\n"
    checks.service_check(r, 'tel-vision.service', dict(props, UnitFileState='disabled', NRestarts='2'), died, 2000.0)
    assert r.ng == 1 and r.warnings == 2
    r = Report()
    checks.service_check(r, 'tel-vision.service', {'ActiveState': 'inactive', 'UnitFileState': 'enabled'}, '', 0.0)
    assert r.ng == 1


def test_remove_ipc_check():
    for out, prefix in (('b false\n', 'OK'), ('b true\n', 'NG'), ('', '注意'), (None, '注意')):
        r = Report()
        checks.remove_ipc_check(r, out)
        assert r.lines[0].startswith(prefix), (out, r.lines)
        assert len(r.lines) == 1


NODE_PROCS = Counter({'vision_bridge': 1, 'realsense2_camera_node': 1, 'led_detector': 1, 'yolo_aim': 1, 'ros2': 1})


def test_node_check_ok():
    r = Report()
    checks.node_check(r, ['/vision_bridge', '/camera/camera', '/led_detector', '/yolo_aim', '/yolo_aim_pose',
                          '/launch_ros_1234', '/_ros2cli_daemon_98_x'], NODE_PROCS)
    assert r.ng == 0 and r.warnings == 0 and len(r.lines) == 1, r.lines
    # yolo_aim 收位姿的節點沒了（背景執行緒掛掉）：NG
    r = Report()
    checks.node_check(r, ['/vision_bridge', '/camera/camera', '/led_detector', '/yolo_aim'], NODE_PROCS)
    assert r.ng == 1 and 'yolo_aim_pose' in lines_with(r, 'NG')[0], r.lines


def test_node_check_problems():
    r = Report()
    checks.node_check(r, ['/vision_bridge', '/vision_bridge', '/led_detector', '/yolo_aim', '/fake_camera',
                          '/foxglove_bridge'], NODE_PROCS + Counter({'vision_bridge': 1, 'fake_camera': 1}))
    ng = lines_with(r, 'NG')
    assert len(ng) == 4, r.lines  # 重複、少了 camera、vision_bridge 兩個、測試用的
    assert 'fake_camera' in ng[3] and r.warnings == 1


def test_heartbeat_check():
    good = [(i * 0.1, 100 + i) for i in range(20)]
    r = Report()
    checks.heartbeat_check(r, good, 2.0)
    assert r.ng == 0, r.lines
    # 兩個 vision_bridge 同時在送：數字跳來跳去
    mixed = [(i * 0.05, (100 + i // 2) if i % 2 else (5 + i // 2)) for i in range(40)]
    r = Report()
    checks.heartbeat_check(r, mixed, 2.0)
    assert r.ng == 1 and '兩個 vision_bridge' in r.lines[0]
    r = Report()
    checks.heartbeat_check(r, good[:5] + [(1.5, 105)], 2.0)  # 中間停了快 1 秒
    assert r.ng == 1
    r = Report()
    checks.heartbeat_check(r, [], 2.0)
    assert r.ng == 1


def test_clock_drift_check():
    bridge = 812.25 - 1793384812.1  # NT server 時間 − ROS 時間（s）
    for drift_ms, prefix in ((1.2, 'OK'), (-4.9, 'OK'), (7.0, '注意'), (-9.9, '注意'), (10.5, 'NG'), (-500.0, 'NG')):
        r = Report()
        checks.clock_drift_check(r, bridge + drift_ms / 1000, bridge)
        assert r.lines[0].startswith(prefix), (drift_ms, r.lines)
        assert (prefix == 'OK') != ('sudo systemctl restart tel-vision.service' in r.lines[0])
    r = Report()
    checks.clock_drift_check(r, bridge - 0.0003, bridge)
    assert 'NT 時鐘漂移 -0.3 ms' in r.lines[0]
    r = Report()
    checks.clock_drift_check(r, bridge - 0.00002, bridge)
    assert r.ng == 0 and 'NT 時鐘漂移 +0.0 ms' in r.lines[0]
    r = Report()
    checks.clock_drift_check(r, None, bridge)
    assert r.ng == 0 and r.warnings == 1
    r = Report()
    checks.clock_drift_check(r, bridge, None)
    assert r.ng == 1 and '/tel/server_time_offset' in r.lines[0]



def test_resync_check():
    status = {'correction_ms': -25.04, 'since_s': 600.0, 'ppm': -41.7, 'last_sample_s': 12.0, 'samples': 20,
              'rejected': 0, 'failed': 0, 'period_s': 30.0}
    r = Report()
    checks.resync_check(r, status)
    assert r.ng == 0 and r.warnings == 0, r.lines
    assert '連上 roboRIO 10 分 0 秒，累積修正 -25.0 ms（約 -41.7 ppm' in r.lines[0] and '上次 12 s 前' in r.lines[0]
    # 有不採用、沒量到的；太久沒量到 → 注意
    r = Report()
    checks.resync_check(r, dict(status, last_sample_s=95.0, rejected=1, failed=3))
    assert r.warnings == 1 and '跳太多不採用 1 次、沒量到 3 次' in r.lines[0] and '1 分 35 秒沒量到' in r.lines[0]
    # 剛連上：還沒量完第一次、還不算 ppm
    r = Report()
    checks.resync_check(r, dict(status, since_s=0.8, ppm=None, last_sample_s=None, samples=0, correction_ms=0.0))
    assert r.warnings == 0 and '還沒量完第一次' in r.lines[0] and 'ppm' not in r.lines[0]
    r = Report()
    checks.resync_check(r, None)
    assert r.warnings == 1 and '/tel/server_time_resync' in r.lines[0]

def test_param_mismatches():
    expected = {'rgb_camera.exposure': 50, 'rgb_camera.white_balance': 4600.0, 'rgb_camera.enable_auto_exposure': False,
                'rgb_camera.color_profile': '1280x720x30', 'enable_depth': False}
    actual = {'rgb_camera.exposure': 50, 'rgb_camera.white_balance': 4600, 'rgb_camera.enable_auto_exposure': False,
              'rgb_camera.color_profile': '1280x720x30', 'enable_depth': 0}
    assert checks.param_mismatches(expected, actual) == [('enable_depth', False, 0)]
    actual.update({'rgb_camera.exposure': 156, 'enable_depth': False})
    del actual['rgb_camera.color_profile']
    assert checks.param_mismatches(expected, actual) == [('rgb_camera.exposure', 50, 156),
                                                        ('rgb_camera.color_profile', '1280x720x30', None)]


def test_model_check():
    cases = (
        (None, False, '', 'NG'),
        ('', False, '', '注意'),
        ('/home/ros2/models/frc/fuelV1-yolo11n.rknn', True, '', 'NG'),
        ('/home/ros2/models/test/synth-test.rknn', True, '', 'NG'),
        ('/home/ros2/models/tel-v1.rknn', False, '', 'NG'),
        ('/home/ros2/models/tel-v1.rknn', True, '[yolo_aim-4] [INFO] [1.0] [yolo_aim]: 模型 /home/ros2/models/x.rknn', 'OK'),
        ('/home/ros2/models/tel-v1.rknn', True, '[yolo_aim-4] [ERROR] [1.0] [yolo_aim]: 模型載入失敗，不跑 YOLO：x', 'NG'),
        ('/home/ros2/models/tel-v1.rknn', True, '', '注意'),
    )
    for path, exists, journal, prefix in cases:
        r = Report()
        checks.model_check(r, path, exists, journal)
        assert r.lines[0].startswith(prefix), (path, journal, r.lines)


def test_disk_and_tally():
    r = Report()
    for gb in (0.5, 2.0, 7.4):
        checks.disk_check(r, gb * 2**30)
    assert [line[:2] for line in r.lines] == ['NG', '注意', 'OK']
    assert r.tally() == '1 項 NG、1 項注意'
    r = Report()
    r.ok('x')
    assert r.tally() == '全部 OK'
