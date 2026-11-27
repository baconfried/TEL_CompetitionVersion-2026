"""賽前檢查（scripts/prematch_check.sh、VS Code「Pi：賽前檢查」）：接上 roboRIO、開機後、上場前在 Pi 上跑一次，
每項印 OK／NG／注意，有 NG 時結束碼是 1。約 10 秒。判斷在 checks.py。

  服務   tel-vision.service 在跑、開機會啟動；這次啟動後有沒有節點掛掉重開過（journal）；logind 的 RemoveIPC 關了
         （開著的話筆電的 ssh 登出 10 秒後，系統會刪掉服務的共享記憶體，節點互相收不到；systemd/90-tel-logind.conf）
  節點   vision_bridge、realsense（camera/camera）、led_detector、yolo_aim 各剛好一個（ros2 node list 和行程都看）；沒有
         測試用的（fake_rio、fake_camera、fake_vision、e2e_collect）；foxglove_bridge、debug_image 開著 → 注意（吃 CPU）
  NT     vision_bridge 的 nt_server 是 roboRIO（不是測試用的 127.0.0.1）、/tel/nt_connected 是 true；再用另一個 NT client
         （tel-vision-check，只收不送）直接連 roboRIO：/pi/vision/heartbeat 約 10 Hz、一直往上加（兩個 vision_bridge 同時在
         送會亂跳）；/rio/pose 約 50 Hz；NT 時鐘漂移（這個 client 剛對時算的「NT server 時間 − ROS 時間」跟 vision_bridge 的
         /tel/server_time_offset 比：vision_bridge 每 30 s 重新對時，這是修正後剩下的誤差，正常只差幾 ms），再印
         /tel/server_time_resync 的累積修正（ms、ppm = 兩邊時鐘本身漂多快）；
         印 /rio/phase、/pi/vision/designated 現在的值
  相機   USB 上有 RealSense、是 USB 3；camera_info 約 30 Hz；曝光、增益、白平衡等跟 config/realsense.yaml 一樣
  YOLO   yolo_aim 的 model_path：空的 → 注意（還沒有 TEL 模型）；FRC、合成資料的測試模型 → NG；檔案不在、載入失敗 → NG
  Pi     溫度（到降頻點 75 °C NG、65 °C 注意）、CPU 有沒有降頻、SD 卡剩多少

程式看不到的（風扇、線、鏡頭、電源）在 README.md「賽前檢查」。
"""

import argparse
import json
import os
import shutil
import socket
import subprocess
import sys
import time
from collections import Counter

import ntcore
import psutil
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.parameter import parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Bool, Float64, String

from tel_vision_bridge.nt_time import NtClock

from . import checks

SERVICE = 'tel-vision.service'
DEFAULT_SERVER = '10.69.98.2'
CAMERA_INFO = '/camera/camera/color/camera_info'
# camera_info 很小，用 best effort 收（realsense 用 reliable 或 best effort 送都收得到）
BEST_EFFORT = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
NT_SAMPLE_SEC = 2.0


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
    """現在的 ROS 時間（s），跟 vision_bridge 算 /tel/server_time_offset 用的一樣。"""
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


def nt_sample(server, ros_now, wait=time.sleep, sec=NT_SAMPLE_SEC, connect_timeout=3.0):
    """用另一個 NT client 連 server，收 sec 秒（wait(秒)：等的時候做什麼，例如 spin ROS）。連不上時 None。
    server_minus_ros：收完時用這個 client 剛對的時算「NT server 時間 − ROS 時間」（s，ros_now() = ROS 時間；還沒對好時
    None），跟 vision_bridge 的 /tel/server_time_offset 同一個算法。"""
    inst = ntcore.NetworkTableInstance.create()
    try:
        opts = ntcore.PubSubOptions(sendAll=True, pollStorage=500, periodic=0.02)
        hb = inst.getIntegerTopic('/pi/vision/heartbeat').subscribe(-1, opts)
        pose = inst.getDoubleArrayTopic('/rio/pose').subscribe([], opts)
        phase = inst.getStringArrayTopic('/rio/phase').subscribe([], opts)
        designated = inst.getIntegerTopic('/pi/vision/designated').subscribe(-99, opts)
        inst.startClient4('tel-vision-check')
        inst.setServer(server)
        end = time.monotonic() + connect_timeout
        while not inst.isConnected() and time.monotonic() < end:
            time.sleep(0.05)
        if not inst.isConnected():
            return None
        time.sleep(0.3)  # 連上時先收到的是現在的值，不算
        hb.readQueue()
        pose.readQueue()
        wait(sec)
        clock = NtClock(inst.getServerTimeOffset, ntcore._now)
        return {'heartbeat': [(v.time / 1e6, v.value) for v in hb.readQueue()],
                'poses': len(pose.readQueue()),
                'phase': list(phase.get()),
                'designated': designated.get(),
                'server_minus_ros': clock.server_minus(ros_now())}
    finally:
        inst.stopClient()
        ntcore.NetworkTableInstance.destroy(inst)


def realsense_yaml():
    path = os.path.join(get_package_share_directory('tel_vision_bringup'), 'config', 'realsense.yaml')
    with open(path, encoding='utf-8') as f:
        return yaml.safe_load(f)['/**']['ros__parameters']


def ros_checks(r, node, server, journal_text):
    connected, infos, offsets, resync = [], [], [], []
    node.create_subscription(Bool, '/tel/nt_connected', lambda m: connected.append(m.data), 10)
    node.create_subscription(Float64, '/tel/server_time_offset', lambda m: offsets.append(m.data), 10)
    node.create_subscription(String, '/tel/server_time_resync', lambda m: resync.append(json.loads(m.data)), 10)
    node.create_subscription(CameraInfo, CAMERA_INFO, lambda m: infos.append((time.monotonic(), m.width, m.height)),
                             BEST_EFFORT)
    spin_for(node, 2.5)  # ros2 node list 找到其他節點、收 /tel/nt_connected（1 Hz）、camera_info
    names = [ns.rstrip('/') + '/' + n for n, ns in node.get_node_names_and_namespaces()
             if n != node.get_name()]
    programs = Counter(checks.program_name(p.info['cmdline'] or []) for p in psutil.process_iter(['cmdline']))

    r.section('節點')
    checks.node_check(r, names, programs)
    params = {n: get_params(node, n, p) if n in names else None for n, p in (
        ('/vision_bridge', ['nt_server']), ('/led_detector', ['debug_image']),
        ('/yolo_aim', ['model_path', 'debug_image']))}
    debug = [n.lstrip('/') for n in ('/led_detector', '/yolo_aim') if (params[n] or {}).get('debug_image')]
    if debug:
        r.warn(f'{"、".join(debug)} 的 debug_image 開著：比賽時關掉（多花 CPU）')

    r.section(f'NT（roboRIO {server}）')
    bridge_server = (params['/vision_bridge'] or {}).get('nt_server')
    if bridge_server is None:
        r.bad('讀不到 vision_bridge 的 nt_server（vision_bridge 沒開？）')
    elif bridge_server != server:
        r.bad(f'vision_bridge 連的是 {bridge_server}，不是 {server}（測試用的設定？服務的 start_vision.sh 不要加 nt_server:=）')
    if not connected:
        r.bad('vision_bridge 沒在送 /tel/nt_connected（vision_bridge 沒開？）')
    else:
        r.check(connected[-1], 'vision_bridge 連上 roboRIO 了' if connected[-1] else
                'vision_bridge 還沒連上 roboRIO：roboRIO 開了沒、網路線、Pi 的 IP（10.69.98.12/24）')
    # 收 NT 時一邊 spin：拿來比的 /tel/server_time_offset（1 Hz）跟新 client 對的時是同一時間的
    sample = nt_sample(server, lambda: ros_time(node), wait=lambda sec: spin_for(node, sec))
    if sample is None:
        r.bad(f'這片 Pi 連不到 {server}:5810 的 NT server（roboRIO 沒開、網路線、IP 不對）')
    else:
        checks.heartbeat_check(r, sample['heartbeat'], NT_SAMPLE_SEC)
        checks.rate_check(r, 'roboRIO 送的 /rio/pose', sample['poses'], NT_SAMPLE_SEC, 50.0)
        checks.clock_drift_check(r, sample['server_minus_ros'], offsets[-1] if offsets else None)
        checks.resync_check(r, resync[-1] if resync else None)
        r.info(f'/rio/phase {sample["phase"] or "（還沒送）"}；/pi/vision/designated {sample["designated"]}')

    r.section('相機（RealSense）')
    cams = checks.realsense_devices(checks.usb_devices())
    if not cams:
        r.bad('USB 上找不到 RealSense：線有沒有插好（插藍色的 USB 3 孔）')
    else:
        cam = cams[0]
        usb3 = cam['speed'] >= 5000
        r.check(usb3, f'{cam["name"] or "RealSense"}：USB {"3" if usb3 else "2"}（{cam["speed"]:g}M）'
                + ('' if usb3 else '：換藍色的 USB 3 孔或線（USB 2 頻寬不夠）'))
        if len(infos) >= 2:
            rate = (len(infos) - 1) / (infos[-1][0] - infos[0][0])
            r.check(rate >= 25.0, f'影像 {infos[-1][1]}×{infos[-1][2]}，camera_info {rate:.0f} Hz（應該約 30 Hz）')
        else:
            r.bad(f'沒收到 {CAMERA_INFO}：realsense 節點有開但沒在送影像？看 journalctl -u {SERVICE}')
        expected = realsense_yaml()
        actual = get_params(node, '/camera/camera', list(expected)) if '/camera/camera' in names else None
        diff = None if actual is None else checks.param_mismatches(expected, actual)
        if diff is None:
            r.bad('讀不到 realsense 節點（/camera/camera）的參數')
        elif all(a is None for _, _, a in diff) and len(diff) == len(expected):
            r.bad('realsense 節點上沒有 config/realsense.yaml 的參數：相機剛接上還沒開好（等幾秒再跑一次），'
                  '或參數名稱不對（ros2 param list /camera/camera）')
        elif diff:
            r.bad('realsense 節點的參數跟 config/realsense.yaml 不一樣（設定被拒絕？看 journal）：'
                  + '；'.join(f'{k} 應該 {v}，現在 {a}' for k, v, a in diff))
        else:
            shown = [f'{k.removeprefix("rgb_camera.")} {expected[k]}'
                     for k in ('rgb_camera.exposure', 'rgb_camera.gain', 'rgb_camera.white_balance') if k in expected]
            r.ok(f'曝光、增益、白平衡等跟 config/realsense.yaml 一樣（{"、".join(shown)}）')

    r.section('YOLO')
    path = (params['/yolo_aim'] or {}).get('model_path')
    checks.model_check(r, path, bool(path) and os.path.isfile(path), journal_text)


def main(argv=None):
    p = argparse.ArgumentParser(description='視覺 Pi 的賽前檢查')
    p.add_argument('--nt-server', default=DEFAULT_SERVER,
                   help=f'roboRIO（NT server）的位址（預設 {DEFAULT_SERVER}）；沒有 roboRIO、用 fake_rio 測時給 127.0.0.1')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace', line_buffering=True)
    r = checks.Report(echo=True)
    r.title(f'視覺 Pi 賽前檢查（{socket.gethostname()}）')

    r.section('服務')
    props = systemctl_show(SERVICE, ('ActiveState', 'UnitFileState', 'NRestarts', 'ActiveEnterTimestampMonotonic',
                                     'InvocationID'))
    journal_text = journal(props.get('InvocationID'))
    checks.service_check(r, SERVICE, props, journal_text, time.monotonic())
    checks.remove_ipc_check(r, subprocess.run(
        ['busctl', 'get-property', 'org.freedesktop.login1', '/org/freedesktop/login1', 'org.freedesktop.login1.Manager',
         'RemoveIPC'], capture_output=True, text=True).stdout)

    rclpy.init()
    node = rclpy.create_node('prematch_check')
    try:
        ros_checks(r, node, args.nt_server, journal_text)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    r.section('Pi')
    checks.temperature_check(r, checks.read_temps(), checks.passive_trip())
    checks.cpufreq_check(r, checks.read_cpufreq())
    checks.disk_check(r, shutil.disk_usage(os.path.expanduser('~')).free)
    r.title(f'賽前檢查：{r.tally()}')
    print('程式看不到的（風扇、線、鏡頭、電源）照 README.md「賽前檢查」的清單看一遍')
    return 1 if r.ng else 0
