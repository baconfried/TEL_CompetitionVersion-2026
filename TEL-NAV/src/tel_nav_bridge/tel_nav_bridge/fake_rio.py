"""假的 roboRIO（NT server），沒有 roboRIO 時測 nav_bridge。不依賴 rclpy，Pi 和電腦上都能跑。

  Pi：  ros2 run tel_nav_bridge fake_rio          nav_bridge 用 nt_server:=127.0.0.1 連過來；另外開 fake_nav2
                                                  （假的 Nav2、AMCL、對手追蹤）。tel_nav_bringup 的 e2e_test.sh 一次開好
  電腦：python -m tel_nav_bridge.fake_rio（在 src/tel_nav_bridge 底下執行）；Pi 連筆電的 10.69.98.5:5810，
        Windows 防火牆要允許

照 roboRIO 的格式送 /rio/odom（100 Hz、sendAll，每個迴圈兩筆）、/rio/phase、/rio/initial_pose（每場開始）、
/rio/nav/goal。開車照 roboRIO 的 DriveToShootingPointCommand 判斷：送目標點 → NAV_WAIT（等第一個速度指令，最多
0.5 s）→ NAV（0.2 s 沒有新指令、回報失敗就改走直線；看過「導航中」之後的「到達」才算數）。「Pi 在線」跟 roboRIO
一樣看 /pi/heartbeat 0.5 s 內有沒有變。

一場（MATCH）把每一種狀況跑一次：一般到達、Nav2 馬上到達、同一個迴圈換目標、roboRIO 自己取消、取消後下一個迴圈
就來新目標、規劃失敗（目標在地圖外）。第 2、4… 場是下半場（SECOND，fake_nav2 這時才送對手）。

--matches N：跑幾場（預設 2）；跑完印總結，有不對的結束碼是 1。0 = 一直跑到 Ctrl+C（不印總結）。
--restart：第一場之前先模擬 roboRIO 重開機：目標 1 進行中把 NT server 關掉 1 秒再開，編號從 1 重來
           （nav_bridge 要把重開後的目標 1 當成新目標）。
--bridge-restart-file 檔案：最後建立這個檔案，e2e_test.sh 看到就把 nav_bridge 關掉（launch 2 秒後重開）；這裡等它
           重新上線。重開的 nav_bridge 會收到 NT 重送的舊值（開賽時的 /rio/initial_pose、最後的取消），fake_nav2
           檢查它沒有拿來重設 AMCL。

fake_nav2 送的位姿、對手是固定的值（FAKE_*，兩邊共用），這裡檢查收到的一樣、時間換算對。
"""

import argparse
import math
import os
import statistics
import sys
import tempfile
import time

import ntcore

LOOP_SEC = 0.02  # roboRIO 的迴圈
START_POSE = (0.6, 2.0, 0.0)  # 起始框（/rio/initial_pose）
INITIAL_POSE_AGE_SEC = 0.1  # /rio/initial_pose 的時間故意給 0.1 s 前（fake_nav2 檢查 /initialpose 的時間戳）
ODOM_AGES_SEC = (0.015, 0.005)  # 每個迴圈送兩筆里程計（100 Hz），各是 15、5 ms 前的
ODOM_TWIST = (0.5, -0.25, 0.75)  # vx, vy, ω（車身座標）

# fake_nav2 送的固定值
FAKE_AMCL_XY = (2.5, 1.5)
FAKE_AMCL_THETAS = (2.9, -2.9)  # 輪流送：θ 正負都測
FAKE_AMCL_SIGMAS = (0.03, 0.04, 0.02)
FAKE_SCAN_AGE_SEC = 0.05  # /amcl_pose 的時間戳 = 送出時的 ROS 時間 − 0.05 s（掃描的時間）
FAKE_OPPONENTS = [1, 3.0, 2.0, 0.5, 0.0, 1, 2, 4.0, 1.0, 0.0, 0.0, 0]
FAKE_OPPONENTS_AGE_SEC = 0.08
NAV2_FAIL_AFTER_SEC = 0.3


def fake_nav2_travel_sec(x):
    """fake_nav2 怎麼開：目標 x < 0（地圖外）規劃失敗，NAV2_FAIL_AFTER_SEC 後 ABORTED（回傳 None）；否則 x / 2 秒到達。"""
    return None if x < 0 else x / 2.0


# 一場的腳本：('phase', 階段, 秒數)、('start',)（送起始位姿）、('wait_pi', 最多幾秒)、
# ('drive', (x, y, θ), 預期的結果, 選項)。drive 的結果：ARRIVED（看過 1 之後收到 2）、FAILED（收到 3，改走直線）、
# CANCELED（腳本自己取消）、RESTART（腳本讓 roboRIO 重開機）；不對的有 NO_CMD、STALE、OFFLINE、TIMEOUT…
MATCH = [
    ('wait_pi', 10.0),
    ('phase', 'DISABLED', 2.0),
    ('start',),
    ('drive', (4.0, 2.0, 0.3), 'ARRIVED', {}),  # 一般：導航中 → 到達
    ('phase', 'AIM', 1.5),
    ('phase', 'SHOOT', 1.0),
    ('drive', (0.05, 2.0, 0.0), 'ARRIVED', {}),  # Nav2 馬上到達：roboRIO 也要先看到「導航中」
    ('drive', (5.0, 1.0, 0.0), 'ARRIVED', {'regoal_after': 1.0, 'regoal': (3.0, 1.5, 0.2)}),  # 同一個迴圈取消＋新目標
    ('drive', (6.0, 2.0, 0.0), 'CANCELED', {'cancel_after': 0.8}),  # roboRIO 自己取消
    ('drive', (2.0, 2.0, 0.0), 'ARRIVED', {}),  # 取消後下一個迴圈就來新目標
    ('drive', (-1.0, 2.0, 0.0), 'FAILED', {}),  # 規劃不出路徑：Nav2 回報失敗 → roboRIO 改走直線
    ('phase', 'AIM', 1.0),
    ('phase', 'SHOOT', 1.0),
    ('phase', 'DONE', 1.0),
]
RESTART = [
    ('wait_pi', 10.0),
    ('phase', 'DISABLED', 1.0),
    ('start',),
    ('drive', (8.0, 2.0, 0.0), 'RESTART', {'restart_after': 1.0}),  # 目標 1 進行中 roboRIO 重開機
]
RESTART_DOWN_SEC = 1.0
# Nav2 的結果：fake_nav2 用目標的 x 對照（其他都是 succeeded）。8.0：重開機時 nav_bridge 取消；5.0：換目標時被搶先
# 中止；6.0：roboRIO 取消後 20 ms 就來新目標，Nav2 先處理取消就是 canceled，新目標先到就是被搶先中止（aborted，
# 真的 Nav2 也一樣：SimpleActionServer 有排隊的目標時只看排隊的那個有沒有被取消）；-1.0：地圖外規劃失敗
EXPECTED_NAV2_RESULT = {8.0: {'canceled'}, 5.0: {'aborted'}, 6.0: {'canceled', 'aborted'}, -1.0: {'aborted'}}


def expected_nav2_result(x):
    return EXPECTED_NAV2_RESULT.get(x, {'succeeded'})

GRACE_SEC = 0.15  # 取消、換目標之後舊編號的速度指令還可以到幾秒（nav_bridge 20 ms 讀一次 NT，再加傳送）
STATUS_ACK_SEC = 0.25  # 送出新目標後幾秒內要收到「導航中」、取消後幾秒內要收到「待命」
SETTLE_SEC = 3.0  # roboRIO 重開機、nav_bridge 重開，重新連上後這麼久內的延遲不檢查（剛開的程式會停一下）


def script(matches, restart, bridge_restart=False):
    end = [('bridge_restart', 20.0), ('phase', 'DISABLED', 1.0)] if bridge_restart else []
    return (RESTART if restart else []) + MATCH * matches + end


def script_goals(matches, restart):
    """腳本會送的每一個目標點（照順序；換目標的新目標也算），fake_nav2 用來對照收到的。"""
    goals = []
    for step in script(matches, restart):
        if step[0] == 'drive':
            goals.append(step[1])
            if 'regoal' in step[3]:
                goals.append(step[3]['regoal'])
    return goals


def script_match_starts(matches, restart):
    """nav_bridge 的 /tel/match_id 最後應該是多少（重開機那一段也算一場）。"""
    return matches + (1 if restart else 0)


def odom_value(s):
    """開始後 s 秒的里程計：沿 +x、−y 直線開，θ = 把 x 包成 −π～π（fake_nav2 拿四元數算回來的角跟 x 比）。"""
    s %= 20.0
    x = 0.5 * s
    return [x, -0.2 * s, math.remainder(x, 2 * math.pi), *ODOM_TWIST]


class RioNt:
    """NT server 和 roboRIO 的 topic（選項跟 TEL-RIO 的 PerceptionIONetworkTables 一樣）。重開機 = 關掉再開一個新的。"""

    def __init__(self, listen, port, port3=1735):
        self.inst = ntcore.NetworkTableInstance.create()
        self.inst.startServer(os.path.join(tempfile.gettempdir(), 'fake_rio_nav_networktables.json'),
                              listen, port3, port)
        i = self.inst
        self.odom_pub = i.getDoubleArrayTopic('/rio/odom').publish(ntcore.PubSubOptions(sendAll=True, periodic=0.01))
        self.goal_pub = i.getDoubleArrayTopic('/rio/nav/goal').publish(ntcore.PubSubOptions(sendAll=True))
        self.init_pub = i.getDoubleArrayTopic('/rio/initial_pose').publish(ntcore.PubSubOptions(sendAll=True))
        self.phase_pub = i.getStringArrayTopic('/rio/phase').publish()
        queue = ntcore.PubSubOptions(sendAll=True, pollStorage=200)
        # roboRIO 只看最新值（get）；檢查用的另外用 sendAll 收每一筆
        self.status_sub = i.getDoubleArrayTopic('/pi/nav/status').subscribe([])
        self.cmd_sub = i.getDoubleArrayTopic('/pi/nav/cmd_vel').subscribe([])
        self.hb_q = i.getIntegerTopic('/pi/heartbeat').subscribe(0, queue)
        self.lidar_q = i.getDoubleArrayTopic('/pi/lidar/pose').subscribe([], queue)
        self.status_q = i.getDoubleArrayTopic('/pi/nav/status').subscribe([], queue)
        self.cmd_q = i.getDoubleArrayTopic('/pi/nav/cmd_vel').subscribe([], queue)
        self.opp_q = i.getDoubleArrayTopic('/pi/opponents').subscribe([], queue)

    def close(self):
        """關掉 server。publisher、subscriber 先關：刪掉的 instance 的 handle 編號會給下一個 instance 用（nt_link.py 的 close）。"""
        for h in (self.odom_pub, self.goal_pub, self.init_pub, self.phase_pub, self.status_sub, self.cmd_sub,
                  self.hb_q, self.lidar_q, self.status_q, self.cmd_q, self.opp_q):
            h.close()
        self.inst.stopServer()
        ntcore.NetworkTableInstance.destroy(self.inst)


class DriveRecord:
    def __init__(self, n, goal, expect, session):
        self.n, self.goal, self.expect, self.session = n, goal, expect, session
        self.ids = []
        self.outcome = None
        self.ack = False
        self.first_cmd_sec = None


class FakeRio:
    """args：main 的參數（listen、port、matches、restart；port3 沒有時 1735）。steps：自己給的腳本（測試用；預設照
    matches、restart 用 MATCH、RESTART）。"""

    def __init__(self, args, steps=None):
        self.args = args
        self.steps = steps
        self.rio = self.open_nt()
        self.session = 0  # roboRIO 重開機一次加一（NT server 是新的、目標編號從 1 重來）
        self.down_until = None
        self.next_id = 1
        self.now = ntcore._now() / 1e6
        self.t0 = self.now
        self.half = 'FIRST'
        self.phase = None
        self._phase_sent = None
        self.matches_started = 0
        # 收到的（roboRIO 的 server 時間）
        self.hb_times, self.last_hb, self.last_hb_change = [], None, None
        self.lidar, self.opponents, self.status_log, self.cmd_log = [], [], [], []
        self.status = []
        self.cmd = None  # roboRIO 的 NavCommand：(vx, vy, ω, 編號, 收到的時間)
        self._last_cmd_raw = []
        self.names = set()
        # 送出的
        self.goal_log = []  # (時間, session, 編號, (x, y, θ))
        self.cancel_log = []  # (時間, session, 編號, 同一個迴圈有沒有送新目標)
        self.drives = []
        self.phase_log = []  # (時間, 半場, 階段)
        self.restarts = []  # [關掉的時間, 開回來的時間]：第 k 個開回來就是 session k
        self.bridge_restarts = []  # [叫 e2e_test.sh 關掉 nav_bridge 的時間, 重新上線的時間]

    def log(self, text):
        print(f'[{self.now - self.t0:7.2f}] {text}')

    def open_nt(self):
        return RioNt(self.args.listen, self.args.port, getattr(self.args, 'port3', 1735))

    # ---------------- NT ----------------
    def read_inputs(self):
        r, now = self.rio, self.now
        for v in r.hb_q.readQueue():
            self.hb_times.append(now)
            if v.value != self.last_hb:
                self.last_hb, self.last_hb_change = v.value, now
        self.lidar += [(now, self.session, list(v.value)) for v in r.lidar_q.readQueue()]
        self.opponents += [(now, self.session, self.half, list(v.value)) for v in r.opp_q.readQueue()]
        for v in r.status_q.readQueue():
            if len(v.value) >= 2:
                self.status_log.append((now, self.session, int(round(v.value[0])), int(round(v.value[1]))))
        self.cmd_log += [(now, self.session, list(v.value)) for v in r.cmd_q.readQueue()]
        self.status = list(r.status_sub.get())
        cmd = list(r.cmd_sub.get())
        if len(cmd) >= 5 and cmd != self._last_cmd_raw:  # roboRIO：值有變才算新指令
            self.cmd = (cmd[0], cmd[1], cmd[2], int(round(cmd[4])), now)
        self._last_cmd_raw = cmd
        for c in r.inst.getConnections():
            self.names.add(c.remote_id)

    def pi_online(self):
        return self.last_hb_change is not None and self.now - self.last_hb_change <= 0.5

    def set_phase(self, phase):
        """跟 roboRIO 的 publishPhase 一樣：半場或階段變了才送。"""
        if (self.half, phase) != self._phase_sent:
            self._phase_sent = (self.half, phase)
            self.phase = phase
            self.rio.phase_pub.set([self.half, phase, ''])
            self.phase_log.append((self.now, self.half, phase))
            self.log(f'/rio/phase = {self.half} {phase}')

    def send_goal(self, goal):
        gid = self.next_id
        self.next_id += 1
        self.rio.goal_pub.set([float(gid), *goal])
        self.goal_log.append((self.now, self.session, gid, goal))
        return gid

    def cancel_goal(self, gid, regoal=False):
        self.rio.goal_pub.set([float(gid)])
        self.cancel_log.append((self.now, self.session, gid, regoal))

    def restart(self):
        self.log(f'模擬 roboRIO 重開機：NT server 關掉 {RESTART_DOWN_SEC:.0f} 秒')
        self.rio.close()
        self.rio = None
        self.down_until = time.monotonic() + RESTART_DOWN_SEC
        self.restarts.append([self.now, None])

    def come_back(self):
        self.rio = self.open_nt()
        self.session += 1
        self.next_id = 1
        self.phase, self._phase_sent, self.cmd, self._last_cmd_raw, self.status = None, None, None, [], []
        self.down_until = None
        self.now = ntcore._now() / 1e6
        self.restarts[-1][1] = self.now
        self.set_phase('DISABLED')
        self.log('NT server 開回來了（目標編號從 1 重來）')

    # ---------------- 腳本 ----------------
    def run_step(self, step):
        kind = step[0]
        if kind == 'phase':
            self.set_phase(step[1])
            end = self.now + step[2]
            while self.now < end:
                yield
        elif kind == 'wait_pi':
            end = self.now + step[1]
            while not self.pi_online() and self.now < end:
                yield
            if not self.pi_online():
                self.log(f'等了 {step[1]:.0f} 秒 nav_bridge 還沒上線')
        elif kind == 'start':
            self.matches_started += 1
            k = self.matches_started - (1 if self.args.restart else 0)  # 第幾場 MATCH（重開機那一段是 0）
            self.half = 'SECOND' if k > 0 and k % 2 == 0 else 'FIRST'
            self.set_phase(self.phase)
            self.rio.init_pub.set([*START_POSE, self.now - INITIAL_POSE_AGE_SEC])
            self.log(f'第 {self.matches_started} 場（{self.half}）：/rio/initial_pose = {START_POSE}')
        elif kind == 'drive':
            yield from self.drive(step[1], step[2], **step[3])
        elif kind == 'bridge_restart':
            path = getattr(self.args, 'bridge_restart_file', '')
            if not path:
                return
            self.set_phase('DISABLED')
            rec = [self.now, None]
            self.bridge_restarts.append(rec)
            open(path, 'w').close()
            self.log('叫 e2e_test.sh 把 nav_bridge 關掉（launch 2 秒後重開）')
            end = self.now + step[1]
            while self.pi_online() and self.now < end:
                yield
            off = self.now
            while not self.pi_online() and self.now < end:
                yield
            if not self.pi_online():
                self.log(f'nav_bridge {step[1]:.0f} 秒內沒有重新上線')
                return
            rec[1] = self.now
            self.log(f'nav_bridge 重開、重新上線了（離線 {self.now - off:.1f} s）')
            hold = self.now + 1.5  # 重開的 nav_bridge 收到 NT 重送的舊值：等一下，fake_nav2 檢查沒有拿來用
            while self.now < hold:
                yield

    def drive(self, goal, expect, regoal_after=None, regoal=None, cancel_after=None, restart_after=None,
              timeout=8.0):
        """roboRIO 的 DriveToShootingPointCommand（沒有「離射擊點 0.3 m 內接手」：這裡車子不會真的動）。"""
        rec = DriveRecord(len(self.drives) + 1, goal, expect, self.session)
        self.drives.append(rec)
        self.set_phase('DRIVE')
        start = self.now
        if not self.pi_online():
            rec.outcome = 'OFFLINE'
            self.log(f'開車 {rec.n}：Pi 離線，直接走直線')
            return
        gid = self.send_goal(goal)
        rec.ids.append(gid)
        goal_sent, stage, stage_start, ack, prev_id = start, 'NAV_WAIT', start, False, 0
        self.log(f'開車 {rec.n}：/rio/nav/goal = [{gid}, {goal[0]}, {goal[1]}, {goal[2]}]')

        def fresh(i):
            c = self.cmd
            return c is not None and c[3] == i and self.now - c[4] <= 0.2 and self.pi_online()

        def status_of(i):
            s = self.status
            return int(round(s[1])) if len(s) >= 2 and int(round(s[0])) == i else None

        def finish(outcome, cancel=True):
            if cancel:
                self.cancel_goal(gid)  # enterFinal、toFallback、end() 都會取消
            rec.outcome = outcome
            rec.ack = ack
            self.log(f'開車 {rec.n}：{outcome}（目標 {gid}）')

        while True:
            yield
            now = self.now
            if restart_after is not None and now - start >= restart_after:
                finish('RESTART', cancel=False)
                self.restart()
                return
            if cancel_after is not None and now - start >= cancel_after:
                finish('CANCELED')
                return
            if regoal is not None and len(rec.ids) == 1 and now - start >= regoal_after:
                self.cancel_goal(gid, regoal=True)
                prev_id = gid
                gid = self.send_goal(regoal)
                rec.ids.append(gid)
                goal_sent, ack = now, False
                if stage == 'NAV_WAIT':
                    stage_start = now
                self.log(f'開車 {rec.n}：換目標 → [{gid}, {regoal[0]}, {regoal[1]}, {regoal[2]}]（同一個迴圈取消 {prev_id}）')
            if now - start > timeout:
                finish('TIMEOUT')
                return
            st = status_of(gid)
            if st == 1:
                ack = True
            if stage == 'NAV_WAIT':
                if fresh(gid):
                    stage = 'NAV'
                    rec.first_cmd_sec = now - goal_sent
                elif not self.pi_online():
                    finish('OFFLINE')
                    return
                elif st == 3:
                    finish('FAILED')
                    return
                elif now - stage_start > 0.5:
                    finish('NO_CMD')
                    return
            else:
                if ack and st == 2:
                    finish('ARRIVED')
                    return
                if not self.pi_online():
                    finish('OFFLINE')
                    return
                if st == 3:
                    finish('FAILED')
                    return
                if fresh(gid):
                    prev_id = 0
                elif not (prev_id and now - goal_sent <= 0.5 and fresh(prev_id)):
                    finish('NO_CMD_AFTER_REGOAL' if prev_id else 'STALE')
                    return

    # ---------------- 主迴圈 ----------------
    def run(self):
        if self.steps is not None:
            steps = list(self.steps)
        elif self.args.matches:
            steps = script(self.args.matches, self.args.restart, bool(getattr(self.args, 'bridge_restart_file', '')))
        else:
            steps = None
        current = None
        next_report = time.monotonic() + 1.0
        hb_1s, cmd_1s, lidar_1s = 0, 0, 0
        self.set_phase('DISABLED')
        while True:
            loop_start = time.monotonic()
            if self.rio is None:
                if loop_start < self.down_until:
                    time.sleep(LOOP_SEC)
                    continue
                self.come_back()
            self.now = ntcore._now() / 1e6  # server 的時間就是 NT server 時間
            n_hb, n_cmd, n_lidar = len(self.hb_times), len(self.cmd_log), len(self.lidar)
            self.read_inputs()
            hb_1s += len(self.hb_times) - n_hb
            cmd_1s += len(self.cmd_log) - n_cmd
            lidar_1s += len(self.lidar) - n_lidar
            if steps is None:  # 一直跑：只送 DISABLED 和里程計
                pass
            else:
                while current is None and steps:
                    current = self.run_step(steps.pop(0))
                if current is None:
                    break
                try:
                    next(current)
                except StopIteration:
                    current = None
                if self.rio is None:  # 腳本讓 roboRIO 重開機了
                    continue
            for age in ODOM_AGES_SEC:
                t = self.now - age
                self.rio.odom_pub.set(odom_value(t - self.t0) + [t], int(t * 1e6))
            self.rio.inst.flush()
            if loop_start >= next_report:
                print(f'[{self.now - self.t0:7.2f}] heartbeat {hb_1s}/s、AMCL 位姿 {lidar_1s}/s、速度指令 {cmd_1s}/s，'
                      f'status {self.status}，client：{", ".join(sorted(self.names)) or "沒有"}')
                hb_1s, cmd_1s, lidar_1s = 0, 0, 0
                next_report += 1.0
            time.sleep(max(0.0, LOOP_SEC - (time.monotonic() - loop_start)))
        if self.rio is not None:
            self.rio.close()


def main(argv=None):
    p = argparse.ArgumentParser(description='假的 roboRIO（NT server），測 nav_bridge')
    p.add_argument('--listen', default='', help='聽哪個位址（預設全部）')
    p.add_argument('--port', type=int, default=5810)
    p.add_argument('--matches', type=int, default=2, help='跑幾場（0 = 一直跑到 Ctrl+C）')
    p.add_argument('--restart', action='store_true', help='第一場之前先模擬 roboRIO 重開機')
    p.add_argument('--bridge-restart-file', default='', help='最後建立這個檔案，等 nav_bridge 被關掉、重開（e2e_test.sh）')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace', line_buffering=True)
    rio = FakeRio(args)
    print(f'假的 roboRIO：NT server 在 port {args.port}，'
          f'{args.matches or "一直跑"}{" 場" if args.matches else ""}{"（先模擬重開機）" if args.restart else ""}')
    try:
        rio.run()
    except KeyboardInterrupt:
        if rio.rio is not None:
            rio.rio.close()
        if args.matches:
            print('中途停止')
            return 130
        return 0
    return summarize(rio) if args.matches else 0


# ---------------- 總結 ----------------
def goal_windows(goal_log, cancel_log, grace=GRACE_SEC):
    """每個目標「可以收到它的速度指令」的時間：(session, 編號) → [(開始, 結束)]。從送出開始，到取消（或換目標）後
    grace 秒；沒取消的到很久以後。"""
    windows = {}
    for t, session, gid, _ in goal_log:
        ends = [c for c, s, i, _ in cancel_log if s == session and i == gid and c >= t]
        windows.setdefault((session, gid), []).append((t, (min(ends) if ends else math.inf) + grace))
    return windows


def cmd_check(cmd_log, goal_log, cancel_log):
    """速度指令：(筆數, 時間沒有往前的筆數, 編號不對的筆數, 資料多舊的 (最小, 最大), 編號 0 的筆數)。時間在同一個
    session 裡要一直往前；編號要是那時候在執行的目標（取消、換目標後 GRACE_SEC 內舊編號還可以）。編號 0 是 nav_bridge
    斷線時清掉的（重連時 NT 重送的就是它），不算。"""
    windows = goal_windows(goal_log, cancel_log)
    not_forward = bad_id = cleared = 0
    last = {}
    ages = []
    for recv, session, v in cmd_log:
        if len(v) < 5:
            bad_id += 1
            continue
        t, gid = v[3], int(round(v[4]))
        if session in last and t <= last[session]:
            not_forward += 1
        last[session] = t
        if gid == 0:
            cleared += 1
            continue
        ages.append(recv - t)
        if not any(a <= recv <= b for a, b in windows.get((session, gid), [])):
            bad_id += 1
    return len(cmd_log), not_forward, bad_id, (min(ages), max(ages)) if ages else (None, None), cleared


def status_check(status_log, goal_log, cancel_log, ack_sec=STATUS_ACK_SEC):
    """/pi/nav/status：每個新目標 ack_sec 內收到 [編號, 1]；roboRIO 自己取消（不是換目標）之後 ack_sec 內收到 [編號, 0]。
    回傳 (回 1 太慢或沒回的目標, 取消後沒回 0 的目標, 回 1 最慢幾秒)。"""
    late_ack, no_idle, worst = [], [], 0.0
    for t, session, gid, _ in goal_log:
        got = [r for r, s, i, st in status_log if s == session and i == gid and st == 1 and r >= t]
        if not got or got[0] - t > ack_sec:
            late_ack.append(gid)
        else:
            worst = max(worst, got[0] - t)
    for t, session, gid, regoal in cancel_log:
        if regoal:
            continue
        got = [r for r, s, i, st in status_log if s == session and i == gid and st == 0 and r >= t]
        if not got or got[0] - t > ack_sec:
            no_idle.append(gid)
    return late_ack, no_idle, worst


def heartbeat_check(hb_times, outages):
    """heartbeat：(每秒幾次, 最長間隔)。outages = [(開始, 結束)]：roboRIO 重開機、nav_bridge 被關掉重開，碰到這些
    時段的間隔不算。"""
    gaps = [b - a for a, b in zip(hb_times, hb_times[1:])
            if not any(a <= end and b >= start for start, end in outages)]
    if not gaps:
        return None, None
    return len(gaps) / sum(gaps), max(gaps)


def resent_before_up(session, capture_time, restarts):
    """roboRIO 重開機後收到的、擷取時間在重開之前的：nav_bridge 重連時 NT 重送的最後一筆（roboRIO 看時間會丟掉）。"""
    return session >= 1 and capture_time < (restarts[session - 1][1] or math.inf)


def summarize(rio):
    ok = True

    def check(cond, text):
        nonlocal ok
        ok &= bool(cond)
        print(('OK  ' if cond else 'NG  ') + text)

    print('---- 總結 ----')
    check(any(n.startswith('tel-nav') for n in rio.names), f'client 名稱：{", ".join(sorted(rio.names)) or "沒有"}')
    check(any(n.startswith('tel-nav-sync') for n in rio.names), '重新對時的短暫 client（tel-nav-sync）有連過來')
    check(not any(n.startswith('tel-vision') for n in rio.names), '沒有視覺 Pi 的 client')
    outages = [(a, b or math.inf) for a, b in rio.restarts + rio.bridge_restarts]

    def settling(t):
        """roboRIO 重開機、nav_bridge 重開，到重新連上後 SETTLE_SEC 內：剛開的程式第一秒會停一下（11/10 量到 nav_bridge 重開、
        連上後停了 335 ms），延遲不算（roboRIO 本來就丟掉 250 ms 以上的）。"""
        return any(a <= t <= b + SETTLE_SEC for a, b in outages)
    rate, gap = heartbeat_check(rio.hb_times, outages)
    check(rate is not None and 8.0 <= rate <= 12.0 and gap < 0.5,
          f'heartbeat {rate or 0:.1f} 次/秒，最長間隔 {(gap or 0) * 1000:.0f} ms（roboRIO 重開機、nav_bridge 重開那段不算）')
    for start, end in rio.bridge_restarts:
        check(end is not None, 'nav_bridge 被關掉後 launch 重開、重新上線' + (f'（{end - start:.1f} s）' if end else '：沒有回來'))

    for d in rio.drives:
        extra = f'，第一個速度指令 {d.first_cmd_sec * 1000:.0f} ms' if d.first_cmd_sec is not None else ''
        check(d.outcome == d.expect, f'開車 {d.n} {d.goal}：{d.outcome}（預期 {d.expect}），目標 {d.ids}{extra}')

    late_ack, no_idle, worst = status_check(rio.status_log, rio.goal_log, rio.cancel_log)
    check(not late_ack, f'每個新目標 {STATUS_ACK_SEC * 1000:.0f} ms 內回「導航中」：最慢 {worst * 1000:.0f} ms'
          + (f'；太慢或沒回：{late_ack}' if late_ack else ''))
    check(not no_idle, f'roboRIO 取消之後回「待命」（{sum(1 for c in rio.cancel_log if not c[3])} 次）'
          + (f'；沒回：{no_idle}' if no_idle else ''))

    n, not_forward, bad_id, (amin, amax), cleared = cmd_check(rio.cmd_log, rio.goal_log, rio.cancel_log)
    check(n > 0 and not_forward == 0 and bad_id == 0 and amin is not None and -0.005 <= amin and amax <= 0.06,
          f'速度指令 {n} 筆：時間沒往前 {not_forward} 筆、編號不是那時的目標 {bad_id} 筆、'
          f'收到時多舊 {(amin or 0) * 1000:.0f}～{(amax or 0) * 1000:.0f} ms；斷線時清掉的（編號 0）{cleared} 筆')
    if rio.restarts:
        check(cleared >= len(rio.restarts), f'roboRIO 重開機後收到的第一筆速度指令是清掉的（編號 0）：{cleared} 筆')

    lidar = [(r, s, v) for r, s, v in rio.lidar if not (len(v) == 7 and resent_before_up(s, v[6], rio.restarts))]
    bad_lidar = [v for _, _, v in lidar
                 if not (len(v) == 7 and v[0] == FAKE_AMCL_XY[0] and v[1] == FAKE_AMCL_XY[1]
                         and any(abs(v[2] - th) < 1e-9 for th in FAKE_AMCL_THETAS)
                         and all(abs(a - b) < 1e-9 for a, b in zip(v[3:6], FAKE_AMCL_SIGMAS)))]
    lidar_ages = [r - v[6] for r, _, v in lidar if len(v) == 7 and not settling(r)]
    thetas = sorted({round(v[2], 6) for _, _, v in lidar if len(v) == 7})
    check(lidar and not bad_lidar and 0.04 <= min(lidar_ages) and max(lidar_ages) <= 0.15,
          f'AMCL 位姿 {len(lidar)} 筆（值不對 {len(bad_lidar)}，θ {thetas}；重連時重送的舊值 {len(rio.lidar) - len(lidar)} 筆不算），'
          f'擷取時間多舊 {min(lidar_ages, default=0) * 1000:.0f}～{max(lidar_ages, default=0) * 1000:.0f} ms'
          f'（fake_nav2 給 {FAKE_SCAN_AGE_SEC * 1000:.0f} ms 前）')

    second = [(r, v) for r, s, half, v in rio.opponents
              if half == 'SECOND' and v and not resent_before_up(s, v[0], rio.restarts)]
    bad_opp = [v for _, v in second if v[1:] != [float(a) for a in FAKE_OPPONENTS]]
    opp_ages = [r - v[0] for r, v in second if not settling(r)]
    if any(h == 'SECOND' for _, h, _ in rio.phase_log):
        check(second and not bad_opp and 0.07 <= min(opp_ages) and max(opp_ages) <= 0.18,
              f'下半場的對手 {len(second)} 筆（值不對 {len(bad_opp)}），擷取時間多舊 '
              f'{min(opp_ages, default=0) * 1000:.0f}～{max(opp_ages, default=0) * 1000:.0f} ms'
              f'（fake_nav2 給 {FAKE_OPPONENTS_AGE_SEC * 1000:.0f} ms 前）')
    if lidar_ages:
        print(f'    AMCL 位姿擷取時間多舊（中位數）{statistics.median(lidar_ages) * 1000:.0f} ms')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
