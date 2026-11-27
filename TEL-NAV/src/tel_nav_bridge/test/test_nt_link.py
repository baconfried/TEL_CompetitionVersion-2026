"""NavNtLink 跟一個本機的 NT server（假的 roboRIO）實際收送。沒有 pyntcore 時跳過。"""

import socket
import time

import pytest

ntcore = pytest.importorskip('ntcore')

from tel_nav_bridge.nt_link import NavNtLink  # noqa: E402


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


def queue_sub(server, topic, default=()):
    return server.getDoubleArrayTopic(topic).subscribe(list(default), ntcore.PubSubOptions(sendAll=True, pollStorage=100))


@pytest.fixture
def rio_and_link(tmp_path):
    server = ntcore.NetworkTableInstance.create()
    port = free_port()
    server.startServer(str(tmp_path / 'nt.json'), '127.0.0.1', free_port(), port)
    client = ntcore.NetworkTableInstance.create()
    link = NavNtLink('127.0.0.1', port=port, inst=client)
    assert wait_for(lambda: link.connected() and link.clock.synced()), '連不上本機的 NT server'
    yield server, link
    link.close()
    server.stopServer()
    ntcore.NetworkTableInstance.destroy(client)
    ntcore.NetworkTableInstance.destroy(server)


def test_client_name_and_initial_status(rio_and_link):
    server, link = rio_and_link
    names = [c.remote_id for c in server.getConnections()]
    assert any(n.startswith('tel-nav') for n in names), names
    status = server.getDoubleArrayTopic('/pi/nav/status').subscribe([])
    assert wait_for(lambda: list(status.get()) == [0.0, 0.0])  # 開機：沒有目標、待命


def test_heartbeat_increments(rio_and_link):
    server, link = rio_and_link
    hb = server.getIntegerTopic('/pi/heartbeat').subscribe(0, ntcore.PubSubOptions(sendAll=True, pollStorage=20))
    for _ in range(5):
        link.send_heartbeat()
        time.sleep(0.02)
    assert wait_for(lambda: hb.get() == 5)


def test_lidar_pose_every_sample_with_capture_time(rio_and_link):
    server, link = rio_and_link
    sub = queue_sub(server, '/pi/lidar/pose')
    time.sleep(0.2)
    now_srv = ntcore._now() / 1e6  # server 自己的時間就是 NT server 時間
    for i in range(10):
        assert link.send_lidar_pose(1.0 + 0.1 * i, 2.0, -2.9, 0.03, 0.04, 0.02, age_sec=0.050)
    got = []
    assert wait_for(lambda: got.extend(v.value for v in sub.readQueue()) or len(got) >= 10)
    assert len(got) == 10
    assert [round(a[0], 3) for a in got] == [round(1.0 + 0.1 * i, 3) for i in range(10)]
    for a in got:
        assert a[1:6] == pytest.approx([2.0, -2.9, 0.03, 0.04, 0.02])
        # 擷取時間 ≈ 送出當下的 NT server 時間 − 50 ms（同一台電腦，時鐘差很小）
        assert a[6] == pytest.approx(now_srv - 0.050, abs=0.05)


def test_cmd_vel_time_always_changes(rio_and_link):
    server, link = rio_and_link
    # 一口氣送：時間也要每一筆都不一樣（沒 sendAll 的 topic 5 ms 內 set 兩次只會送最後一個，這裡只看時間）
    times = [link.send_cmd_vel(0.0, 0.0, 0.0, 6) for _ in range(20)]
    assert all(b > a for a, b in zip(times, times[1:]))
    sub = queue_sub(server, '/pi/nav/cmd_vel')
    time.sleep(0.2)
    sub.readQueue()
    times = []
    for _ in range(20):  # Nav2 是 20 Hz；這裡 10 ms 一筆，每一筆都要馬上送出去
        times.append(link.send_cmd_vel(1.0, -0.5, 0.25, 7))
        time.sleep(0.01)
    got = []
    # roboRIO 沒用 sendAll（只看最新值），這裡用 sendAll 看每一筆都有送出去
    assert wait_for(lambda: got.extend(v.value for v in sub.readQueue()) or len(got) >= 20)
    assert [a[3] for a in got] == pytest.approx(times, abs=1e-9)
    assert all(a[:3] == pytest.approx([1.0, -0.5, 0.25]) and a[4] == 7.0 for a in got)
    assert got[-1][3] == pytest.approx(ntcore._now() / 1e6, abs=0.05)  # 時間是送出時的 NT server 時間


def test_value_right_after_another_flush_is_not_delayed(rio_and_link):
    # flush() 5 ms 內第二次不送：heartbeat 剛 flush 完馬上送速度指令、位姿，也要很快到（publisher 的 periodic 0.005）
    server, link = rio_and_link
    cmd = queue_sub(server, '/pi/nav/cmd_vel')
    lidar = queue_sub(server, '/pi/lidar/pose')
    time.sleep(0.2)
    delays = []
    for _ in range(10):
        link.send_heartbeat()
        start = time.monotonic()
        link.send_cmd_vel(1.0, 0.0, 0.0, 3)
        link.send_lidar_pose(1.0, 2.0, 0.0, 0.03, 0.03, 0.02, 0.05)
        got_cmd = got_lidar = False

        def both():
            nonlocal got_cmd, got_lidar
            got_cmd |= bool(cmd.readQueue())
            got_lidar |= bool(lidar.readQueue())
            return got_cmd and got_lidar

        assert wait_for(both, timeout=1.0)
        delays.append(time.monotonic() - start)
        time.sleep(0.03)
    # 預設的 periodic（0.1 s）要等約 160 ms；Windows 的計時器 15 ms 一格，留一點餘裕
    assert max(delays) < 0.06, [round(d * 1000) for d in delays]


def test_status_only_on_change(rio_and_link):
    server, link = rio_and_link
    sub = queue_sub(server, '/pi/nav/status')
    time.sleep(0.2)
    sub.readQueue()
    assert not link.send_status(0, 0)  # 開機已經送過
    assert link.send_status(3, 1)
    assert not link.send_status(3, 1)
    time.sleep(0.05)  # 沒 sendAll：5 ms 內連續兩個不同的值只會送最後一個（GoalTracker 讓「導航中」至少留 0.15 s）
    assert link.send_status(3, 2)
    got = []
    assert wait_for(lambda: got.extend(v.value for v in sub.readQueue()) or len(got) >= 2)
    assert [list(a) for a in got] == [[3.0, 1.0], [3.0, 2.0]]


def test_opponents_with_capture_time(rio_and_link):
    server, link = rio_and_link
    sub = server.getDoubleArrayTopic('/pi/opponents').subscribe([])
    time.sleep(0.2)
    now_srv = ntcore._now() / 1e6
    assert link.send_opponents(0.08, [1, 3.0, 2.0, 0.5, 0.0, 1])
    assert wait_for(lambda: len(sub.get()) == 7)
    a = sub.get()
    assert a[0] == pytest.approx(now_srv - 0.08, abs=0.05)
    assert list(a[1:]) == [1.0, 3.0, 2.0, 0.5, 0.0, 1.0]


def test_receives_every_odom_goal_initial_pose_and_phase(rio_and_link):
    server, link = rio_and_link
    odom_pub = server.getDoubleArrayTopic('/rio/odom').publish(ntcore.PubSubOptions(sendAll=True, periodic=0.01))
    goal_pub = server.getDoubleArrayTopic('/rio/nav/goal').publish(ntcore.PubSubOptions(sendAll=True))
    init_pub = server.getDoubleArrayTopic('/rio/initial_pose').publish(ntcore.PubSubOptions(sendAll=True))
    phase_pub = server.getStringArrayTopic('/rio/phase').publish()
    time.sleep(0.2)  # 等 client 的訂閱傳到 server
    for i in range(15):
        odom_pub.set([0.01 * i, 0.0, 0.1, 0.5, -0.25, 0.75, 100.0 + 0.01 * i])
    # roboRIO 換目標：同一個迴圈送「取消舊的」和「新目標」
    goal_pub.set([1.0, 4.0, 2.0, 0.3])
    goal_pub.set([1.0])
    goal_pub.set([2.0, 3.0, 1.5, 0.2])
    init_pub.set([1.0, 2.0, 0.0, 99.5])
    phase_pub.set(['FIRST', 'DRIVE', ''])
    phase_pub.set(['FIRST', 'AIM', 'CENTER_TOP'])
    server.flush()

    odom, goals, inits, phases = [], [], [], []

    def collect():
        odom.extend(link.read_odom())
        goals.extend(link.read_goals())
        inits.extend(link.read_initial_poses())
        phases.extend(link.read_phases())
        return len(odom) >= 15 and len(goals) >= 3 and inits and len(phases) >= 2

    assert wait_for(collect)
    assert len(odom) == 15
    assert [o[6] for o in odom] == pytest.approx([100.0 + 0.01 * i for i in range(15)])
    assert odom[3][:6] == pytest.approx((0.03, 0.0, 0.1, 0.5, -0.25, 0.75))
    assert goals == [[1.0, 4.0, 2.0, 0.3], [1.0], [2.0, 3.0, 1.5, 0.2]]
    assert inits == [pytest.approx((1.0, 2.0, 0.0, 99.5))]
    assert phases[-2:] == [['FIRST', 'DRIVE', ''], ['FIRST', 'AIM', 'CENTER_TOP']]
    # 時間換算：roboRIO 送來的時間有多舊
    assert link.clock.age_of_server_time(ntcore._now() / 1e6) == pytest.approx(0.0, abs=0.05)


def test_status_and_cleared_cmd_after_server_restart(tmp_path):
    # roboRIO 重開機：斷線前送過 [1, 1]，重開後又是 [1, 1]（編號從 1 重來）也要送得出去（keepDuplicates）；
    # 斷線時清掉的速度指令（編號 0）是重連時 ntcore 重送的那一筆
    port, port3 = free_port(), free_port()

    def start_server():
        s = ntcore.NetworkTableInstance.create()
        s.startServer(str(tmp_path / 'nt.json'), '127.0.0.1', port3, port)
        return s, queue_sub(s, '/pi/nav/status'), queue_sub(s, '/pi/nav/cmd_vel')

    client = ntcore.NetworkTableInstance.create()
    server, status, cmd = start_server()
    link = NavNtLink('127.0.0.1', port=port, inst=client)
    got = []

    def collect(n, sub):
        return wait_for(lambda: got.extend(list(v.value) for v in sub.readQueue()) or len(got) >= n)

    try:
        assert wait_for(lambda: link.connected() and link.clock.synced())
        time.sleep(0.2)
        link.send_status(1, 1)
        t = link.send_cmd_vel(1.0, 0.0, 0.3, 1)
        assert collect(2, status) and got[-1] == [1.0, 1.0]
        server.stopServer()
        ntcore.NetworkTableInstance.destroy(server)
        # 舊的 subscriber 物件要在開新的 server 之前放掉：新的 instance 會用到一樣的 handle 編號，晚一點才回收的話會把
        # 新 server 上的 subscriber 一起關掉（fake_rio 重開機也是先 self.rio = None 再開）
        status = cmd = None
        assert wait_for(lambda: not link.connected())
        link.send_status(0, 0)
        link.clear_cmd_vel()
        server, status, cmd = start_server()
        assert wait_for(lambda: link.connected(), timeout=10.0)
        got.clear()
        assert collect(1, cmd)
        assert got[-1][:3] == [0.0, 0.0, 0.0] and got[-1][4] == 0.0 and got[-1][3] > t
        time.sleep(0.2)
        got.clear()
        status.readQueue()
        link.send_status(1, 1)
        assert collect(1, status) and got == [[1.0, 1.0]]
    finally:
        link.close()
        server.stopServer()
        ntcore.NetworkTableInstance.destroy(client)
        ntcore.NetworkTableInstance.destroy(server)


def test_reads_latest_rio_pose(rio_and_link):
    server, link = rio_and_link
    assert link.read_pose() is None  # 還沒收到
    pub = server.getDoubleArrayTopic('/rio/pose').publish(ntcore.PubSubOptions(sendAll=True))
    for i in range(5):
        pub.set([1.0 + i, 2.0, 0.5, 100.0 + i])
        server.flush()
        time.sleep(0.01)
    assert wait_for(lambda: link.read_pose() == (5.0, 2.0, 0.5, 104.0))
    pub.set([1.0])  # 長度不對
    server.flush()
    assert wait_for(lambda: link.read_pose() is None)
    pub.close()


def test_does_not_publish_vision_topics(rio_and_link):
    server, link = rio_and_link
    link.send_heartbeat()
    link.send_status(1, 1)
    time.sleep(0.3)
    topics = [t.getName() for t in server.getTopics()]
    assert not [t for t in topics if t.startswith('/pi/vision')], topics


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
    assert any(n.startswith('tel-nav-sync') for n in names), names
    assert result[0]['ok'] and abs(result[0]['step_us']) < 5000  # 同一台電腦：差不到 5 ms
    assert link.resync_status(time.monotonic())['samples'] == 1
    assert wait_for(lambda: not any(c.remote_id.startswith('tel-nav-sync') for c in server.getConnections()))
