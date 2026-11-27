"""VisionNtLink 跟一個本機的 NT server（假的 roboRIO）實際收送。沒有 pyntcore 時跳過。"""

import socket
import time

import pytest

ntcore = pytest.importorskip('ntcore')

from tel_vision_bridge.nt_link import VisionNtLink  # noqa: E402


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


def wait_for(cond, timeout=5.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


@pytest.fixture
def rio_and_link(tmp_path):
    server = ntcore.NetworkTableInstance.create()
    port = free_port()
    server.startServer(str(tmp_path / 'nt.json'), '127.0.0.1', free_port(), port)
    client = ntcore.NetworkTableInstance.create()
    link = VisionNtLink('127.0.0.1', port=port, inst=client)
    assert wait_for(lambda: link.connected() and link.clock.synced()), '連不上本機的 NT server'
    yield server, link
    link.close()
    server.stopServer()
    ntcore.NetworkTableInstance.destroy(client)
    ntcore.NetworkTableInstance.destroy(server)


def test_client_name_and_initial_designated(rio_and_link):
    server, link = rio_and_link
    names = [c.remote_id for c in server.getConnections()]
    assert any(n.startswith('tel-vision') for n in names), names
    led = server.getIntegerTopic('/pi/vision/designated').subscribe(-99)
    assert wait_for(lambda: led.get() == -1)


def test_heartbeat_increments(rio_and_link):
    server, link = rio_and_link
    hb = server.getIntegerTopic('/pi/vision/heartbeat').subscribe(
        0, ntcore.PubSubOptions(sendAll=True, pollStorage=20))
    for _ in range(5):
        link.send_heartbeat()
        time.sleep(0.02)
    assert wait_for(lambda: hb.get() == 5)


def test_designated_dedup_and_invalid(rio_and_link):
    server, link = rio_and_link
    led = server.getIntegerTopic('/pi/vision/designated').subscribe(-99)
    assert link.send_designated(-1) is None  # 開機已經送過 −1
    assert wait_for(lambda: led.get() == -1)
    assert link.send_designated(2) == 2
    assert link.send_designated(2) is None
    assert wait_for(lambda: led.get() == 2)
    assert link.send_designated(7) == -1  # 不認得的值 → −1
    assert link.send_designated('x') is None  # 還是 −1，不重送
    assert wait_for(lambda: led.get() == -1)


def test_aim_every_sample_with_server_time(rio_and_link):
    server, link = rio_and_link
    aim = server.getDoubleArrayTopic('/pi/vision/aim').subscribe(
        [], ntcore.PubSubOptions(sendAll=True, pollStorage=50))
    time.sleep(0.2)
    now_srv = ntcore._now() / 1e6  # server 自己的時間就是 NT server 時間
    for i in range(10):
        assert link.send_aim(6, 0.01 * i, age_sec=0.040)
    assert not link.send_aim(12, 0.0, 0.0)
    assert not link.send_aim(-1, 0.0, 0.0)
    got = []
    assert wait_for(lambda: got.extend(v.value for v in aim.readQueue()) or len(got) >= 10)
    assert len(got) == 10
    assert [a[0] for a in got] == [6.0] * 10
    assert [round(a[1], 3) for a in got] == [round(0.01 * i, 3) for i in range(10)]
    for a in got:
        # 擷取時間 ≈ 送出當下的 NT server 時間 − 40 ms（同一台電腦，時鐘差很小）
        assert a[2] == pytest.approx(now_srv - 0.040, abs=0.05)


def test_value_right_after_heartbeat_is_not_delayed(rio_and_link):
    # flush() 5 ms 內第二次不送：heartbeat 剛 flush 完馬上送偏角、指定格，也要很快到（publisher 的 periodic 0.005）
    server, link = rio_and_link
    aim = server.getDoubleArrayTopic('/pi/vision/aim').subscribe(
        [], ntcore.PubSubOptions(sendAll=True, pollStorage=50))
    led = server.getIntegerTopic('/pi/vision/designated').subscribe(
        -99, ntcore.PubSubOptions(sendAll=True, pollStorage=20))
    time.sleep(0.2)
    led.readQueue()
    delays = []
    for i in range(10):
        link.send_heartbeat()
        # 隔 2 ms：heartbeat 已經送出去、又還沒過 5 ms。緊接著送的話，Pi 上會跟 heartbeat 一起送出去，測不出來
        time.sleep(0.002)
        start = time.monotonic()
        assert link.send_aim(6, 0.01 * i, age_sec=0.040)
        assert link.send_designated(i % 3) == i % 3  # 0、1、2 輪流：每次都跟上次不一樣
        got_aim = got_led = False

        def both():
            nonlocal got_aim, got_led
            got_aim |= bool(aim.readQueue())
            got_led |= bool(led.readQueue())
            return got_aim and got_led

        assert wait_for(both, timeout=1.0)
        delays.append(time.monotonic() - start)
        time.sleep(0.03)
    # 預設的 periodic（0.1 s）要等約 160 ms；Windows 的計時器 15 ms 一格，留一點餘裕
    assert max(delays) < 0.06, [round(d * 1000) for d in delays]


def test_designated_after_server_restart(tmp_path):
    # roboRIO 重開、這片沒重開：斷線前送過 2、斷線時送 −1（重連時 ntcore 會重送 −1），重開後又判斷出 2 也要送得出去。
    # ntcore 拿斷線前送出去的 2 比，不加 keepDuplicates 的話這個 2 送不出去，roboRIO 讀到 −1、不射 TEL
    port, port3 = free_port(), free_port()

    def start_server():
        s = ntcore.NetworkTableInstance.create()
        s.startServer(str(tmp_path / 'nt.json'), '127.0.0.1', port3, port)
        return s, s.getIntegerTopic('/pi/vision/designated').subscribe(
            -99, ntcore.PubSubOptions(sendAll=True, pollStorage=20))

    client = ntcore.NetworkTableInstance.create()
    server, led = start_server()
    link = VisionNtLink('127.0.0.1', port=port, inst=client)
    got = []

    def collect(n):
        return wait_for(lambda: got.extend(v.value for v in led.readQueue()) or len(got) >= n)

    try:
        assert wait_for(lambda: link.connected() and link.clock.synced())
        time.sleep(0.2)
        assert link.send_designated(2) == 2
        assert collect(2) and got == [-1, 2]  # 開機送的 −1（連上時送出）、2
        server.stopServer()
        ntcore.NetworkTableInstance.destroy(server)
        # 舊的 subscriber 物件要在開新的 server 之前放掉：新的 instance 會用到一樣的 handle 編號，晚一點才回收的話會把
        # 新 server 上的 subscriber 一起關掉
        led = None
        assert wait_for(lambda: not link.connected())
        assert link.send_designated(-1) == -1
        server, led = start_server()
        assert wait_for(lambda: link.connected(), timeout=10.0)
        got.clear()
        assert collect(1) and got == [-1]  # 重連時 ntcore 重送的那一筆
        time.sleep(0.2)
        got.clear()
        led.readQueue()
        assert link.send_designated(2) == 2
        assert collect(1) and got == [2]
    finally:
        link.close()
        server.stopServer()
        ntcore.NetworkTableInstance.destroy(client)
        ntcore.NetworkTableInstance.destroy(server)


def test_receives_every_pose_phase_and_target(rio_and_link):
    server, link = rio_and_link
    pose_pub = server.getDoubleArrayTopic('/rio/pose').publish(
        ntcore.PubSubOptions(sendAll=True, periodic=0.02))
    phase_pub = server.getStringArrayTopic('/rio/phase').publish()
    aimt_pub = server.getIntegerTopic('/rio/aim/target').publish()
    time.sleep(0.2)  # 等 client 的訂閱傳到 server
    for i in range(30):
        pose_pub.set([0.1 * i, 2.0, 0.5, 100.0 + 0.02 * i])
    phase_pub.set(['FIRST', 'DRIVE', ''])
    phase_pub.set(['FIRST', 'AIM', 'CENTER_TOP'])  # 同一個迴圈內連續變兩次也要都收到
    aimt_pub.set(6)
    server.flush()

    poses, phases, targets = [], [], []

    def collect():
        poses.extend(link.read_poses())
        phases.extend(link.read_phases())
        targets.extend(link.read_aim_targets())
        return len(poses) >= 30 and len(phases) >= 2 and targets

    assert wait_for(collect)
    assert len(poses) == 30
    assert [p[3] for p in poses] == pytest.approx([100.0 + 0.02 * i for i in range(30)])
    assert poses[5][:3] == pytest.approx((0.5, 2.0, 0.5))
    assert phases[-2:] == [['FIRST', 'DRIVE', ''], ['FIRST', 'AIM', 'CENTER_TOP']]
    assert targets[-1] == 6
    # 時間換算：roboRIO 送來的時間有多舊
    assert link.clock.age_of_server_time(ntcore._now() / 1e6) == pytest.approx(0.0, abs=0.05)


def test_resync_with_local_server(rio_and_link):
    server, link = rio_and_link
    link.resync.settle_sec = 0.2
    names, result = set(), []

    def measured():
        names.update(c.remote_id for c in server.getConnections())
        r = link.poll_resync(time.monotonic())
        if r is not None:
            result.append(r)
        return result

    assert wait_for(measured)
    assert any(n.startswith('tel-vision-sync') for n in names), names
    assert result[0]['ok'] and abs(result[0]['step_us']) < 5000  # 同一台電腦：差不到 5 ms
    assert link.resync_status(time.monotonic())['samples'] == 1
    assert link.clock.age_of_server_time(ntcore._now() / 1e6) == pytest.approx(0.0, abs=0.05)
    assert wait_for(lambda: not any(c.remote_id.startswith('tel-vision-sync') for c in server.getConnections()))
