"""不用 ROS 的端到端：fake_rio（照 roboRIO 的 DriveToShootingPointCommand 判斷）↔ 本機 NT ↔ NavNtLink＋GoalTracker
＋純 Python 的假 Nav2（跟 fake_nav2 一樣的規則）。nav_bridge 的 ROS 包裝要在 Pi 上用 e2e_test.sh 測，這裡測核心邏輯
接起來對不對（含 roboRIO 重開機）。約 10 秒。沒有 pyntcore 時跳過。"""

import argparse
import socket
import threading
import time

import pytest

ntcore = pytest.importorskip('ntcore')

from tel_nav_bridge import fake_rio  # noqa: E402
from tel_nav_bridge.match_state import MatchTracker  # noqa: E402
from tel_nav_bridge.nav_goal import ABORTED, CANCELED, SUCCEEDED, GoalTracker  # noqa: E402
from tel_nav_bridge.nt_link import NavNtLink  # noqa: E402

# fake_rio 的 MATCH 縮短版（每一種狀況都有，開車短一點）
STEPS = [
    ('wait_pi', 10.0),
    ('phase', 'DISABLED', 0.3),
    ('start',),
    ('drive', (8.0, 2.0, 0.0), 'RESTART', {'restart_after': 0.5}),
    ('wait_pi', 10.0),
    ('phase', 'DISABLED', 0.3),
    ('start',),
    ('drive', (1.0, 2.0, 0.3), 'ARRIVED', {}),
    ('drive', (0.05, 2.0, 0.0), 'ARRIVED', {}),
    ('drive', (5.0, 1.0, 0.0), 'ARRIVED', {'regoal_after': 0.5, 'regoal': (1.0, 1.5, 0.2)}),
    ('drive', (6.0, 2.0, 0.0), 'CANCELED', {'cancel_after': 0.4}),
    ('drive', (1.0, 2.0, 0.0), 'ARRIVED', {}),
    ('drive', (-1.0, 2.0, 0.0), 'FAILED', {}),
    ('phase', 'DONE', 0.3),
]


def free_port():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        return s.getsockname()[1]


class SimNav2:
    """跟 fake_nav2 一樣：x < 0 規劃失敗（0.3 s 後 ABORTED），否則 x / 2 秒到達；新目標搶先中止舊的；取消 → CANCELED。
    開的時候 20 Hz 出速度指令，到了出一次 0。回應、結果晚幾 ms 才到（跟 action 一樣是非同步的）。"""

    def __init__(self):
        self.active = None  # [Goal, 開始, 幾秒到]
        self.pending = []  # (時間, 'accepted' / 'result', Goal, 值)
        self.next_cmd = 0.0
        self.results = []  # (x, 結果)

    def send(self, goal, now):
        if self.active is not None:
            self._finish(ABORTED, now)
        self.active = [goal, now, fake_rio.fake_nav2_travel_sec(goal.x)]
        self.pending.append((now + 0.003, 'accepted', goal, True))
        self.next_cmd = now + 0.005

    def cancel(self, goal, now):
        if self.active is not None and self.active[0] is goal:
            self._finish(CANCELED, now)

    def _finish(self, result, now):
        goal = self.active[0]
        self.active = None
        self.results.append((goal.x, result))
        self.pending.append((now + 0.005, 'result', goal, result))

    def step(self, now):
        """回傳 (到時間的回應和結果, 這一刻的速度指令或 None)。"""
        cmd = None
        if self.active is not None:
            goal, start, travel = self.active
            if travel is None and now - start >= fake_rio.NAV2_FAIL_AFTER_SEC:
                self._finish(ABORTED, now)
            elif travel is not None and now - start >= travel:
                self._finish(SUCCEEDED, now)
                cmd = (0.0, 0.0, 0.0)
            elif travel is not None and now >= self.next_cmd:
                cmd = (1.0, 0.0, 0.3)
                self.next_cmd = now + 0.05
        due = [e for e in self.pending if e[0] <= now]
        self.pending = [e for e in self.pending if e[0] > now]
        return due, cmd


def bridge_loop(port, stop, nav2, errors):
    """nav_bridge 的 poll_nt、apply_goal_actions、on_cmd_vel、heartbeat、AMCL 位姿，沒有 ROS 的版本。"""
    try:
        nt = NavNtLink('127.0.0.1', port=port, inst=ntcore.NetworkTableInstance.create())
        goals, match = GoalTracker(), MatchTracker()
        connected, next_hb, next_pose, k = False, 0.0, 0.0, 0

        def apply(now):
            nt.send_status(*goals.status)
            for kind, goal in goals.take_actions():
                (nav2.send if kind == 'send' else nav2.cancel)(goal, now)
            nt.send_status(*goals.status)

        while not stop.is_set():
            now = time.monotonic()
            c = nt.connected()
            if c != connected:
                connected = c
                if not c:
                    goals.reset()
                    nt.clear_cmd_vel()
            for v in nt.read_phases():
                match.update(v)
            nt.read_odom()
            nt.read_initial_poses()
            values = nt.read_goals()
            if values:
                goals.on_nt_goals(values, now)
            goals.poll(now)
            apply(now)
            due, cmd = nav2.step(now)
            for _, kind, goal, value in due:
                if kind == 'accepted':
                    goals.on_goal_response(goal, value)
                else:
                    goals.on_result(goal, value, now)
                apply(now)
            gid = goals.cmd_goal_id()
            if cmd is not None and gid is not None:
                nt.send_cmd_vel(*cmd, gid)
            if now >= next_hb:
                nt.send_heartbeat()
                next_hb = now + 0.1
            if now >= next_pose:
                theta = fake_rio.FAKE_AMCL_THETAS[k % 2]
                k += 1
                nt.send_lidar_pose(*fake_rio.FAKE_AMCL_XY, theta, *fake_rio.FAKE_AMCL_SIGMAS, fake_rio.FAKE_SCAN_AGE_SEC)
                if match.half == 'SECOND':
                    nt.send_opponents(fake_rio.FAKE_OPPONENTS_AGE_SEC, fake_rio.FAKE_OPPONENTS)
                next_pose = now + 0.1
            nt.poll_resync(now)
            time.sleep(0.005)
        nt.close()
    except Exception as e:  # noqa: BLE001
        errors.append(e)
        raise


def test_core_logic_against_fake_rio(capsys):
    port = free_port()
    args = argparse.Namespace(listen='127.0.0.1', port=port, port3=free_port(), matches=1, restart=True)
    rio = fake_rio.FakeRio(args, steps=STEPS)
    stop, nav2, errors = threading.Event(), SimNav2(), []
    th = threading.Thread(target=bridge_loop, args=(port, stop, nav2, errors), daemon=True)
    th.start()
    try:
        rio.run()
    finally:
        stop.set()
        th.join(5.0)
    assert not errors
    rc = fake_rio.summarize(rio)
    out = capsys.readouterr().out
    print(out)
    assert rc == 0, out[out.find('---- 總結'):]
    assert [d.outcome for d in rio.drives] == [s[2] for s in STEPS if s[0] == 'drive']
    # 重開機前的目標 1 被取消（斷線 → Nav2 停下來）；重開後的目標 1 是新的
    assert nav2.results[0] == (8.0, CANCELED)
    assert (1.0, SUCCEEDED) in nav2.results
    assert (5.0, ABORTED) in nav2.results  # 換目標：被搶先中止
    assert (6.0, CANCELED) in nav2.results
    assert (-1.0, ABORTED) in nav2.results
