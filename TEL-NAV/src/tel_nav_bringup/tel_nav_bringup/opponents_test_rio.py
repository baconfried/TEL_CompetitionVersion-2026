"""opponents_test_rio：對手追蹤（第 5 部分）測試用的假 roboRIO（NT server，不依賴 rclpy）。scripts/opponents_test.sh 跟
整套 nav.launch.py（nav_bridge、定位、Nav2、opponent_tracker）、fake_scan（scenario:=pi_test）一起開。

流程：看到 nav_bridge 的 heartbeat、等它對時 → 送 /rio/initial_pose（起始框）→ 上半場（FIRST）停著 FIRST_HALF_SEC 秒：
opponent_tracker 不追蹤，/pi/opponents 不能有東西 → 換下半場（SECOND）：同一刻寫 --start-file（ROS 時間 = time.time()，
fake_scan 從這個時間開始跑對手的劇本）、我們的車照 opponent_sim.PI_TEST_ROBOT_STEPS 開（送 /rio/odom、/rio/pose、
/rio/phase），收 /pi/opponents，跟擷取時間那一刻劇本裡的真實位置比。

時間：劇本時間 τ = /pi/opponents 的擷取時間（NT server 時間）− 下半場開始的 server 時間。fake_scan 用 ROS 時間 − start
file 的時間；兩個開始時間是同一刻量的（這片 Pi 上 ROS 時間 = time.time()），所以 τ 一樣。nav_bridge 把 ROS 時間戳換成
NT server 時間的誤差也算在裡面。

檢查（全部 OK 才 PASS，結束碼 0）：
  - 上半場收到的 /pi/opponents 是 0 筆
  - A（會動的 0.5 m 方形）：位置誤差（中位數、95%）、速度誤差（中位數）、看得到時漏掉的比例；在不在動判斷對不對
    （開始動後 1.0 s、停下來後 1.5 s 不算；原地轉另外印，不算），每次開始動／停下來多久判斷出來
  - B（只看得到輪子）：只印出來參考，不算 PASS。停著的時候：輪子前後重疊（看起來像一面）時認得出來，四個輪子分開時
    分不出是不是幾顆球（tel_opponents 的「不確定」，要看到它在動才送）；這個劇本裡 B 常在我們模組的死角旁邊，11/11 兩次
    都是開動之後 3.8 s 才重新送出（300 次模擬的「只看得到輪子」那一類有統計）
  - 假目標（離 A、B 都 0.8 m 以上）的筆數比例
  - 多舊：roboRIO 收到時擷取時間是多久以前（roboRIO 不補償，見 HANDOFF）；兩筆之間最久隔多久（roboRIO 0.5 s 沒變就不用）

  python3 -m tel_nav_bringup.opponents_test_rio --start-file 檔案 [--csv 檔案]
"""

import argparse
import math
import statistics
import sys
import time

import ntcore

from tel_nav_bridge.fake_rio import RioNt

from . import opponent_sim
from .scan_sim import OdomModel, Route, wrap

LOOP_SEC = 0.02
ODOM_AGES_SEC = (0.015, 0.005)
PI_SYNC_SEC = 3.0
FIRST_HALF_SEC = 6.0      # 上半場停著幾秒（AMCL 收斂、opponent_tracker 不能送）
TAIL_SEC = 1.0
MATCH_DIST = 0.8
START_GRACE, STOP_GRACE = 1.0, 1.5  # 開始動／停下來之後這麼久不檢查「在不在動」
INITIAL_ERROR = (0.03, -0.02, math.radians(1.0))
# PASS 的門檻
MAX_POS_MEDIAN = 0.10
MAX_POS_P95 = 0.25
MAX_VEL_MEDIAN = 0.30
MIN_FLAG_OK = 0.95
MAX_START_DELAY = 1.0
MAX_STOP_DELAY = 1.5
MAX_MISSING = 0.05
MAX_FALSE = 0.02
MAX_AGE_MEDIAN = 0.20
MAX_AGE_P95 = 0.30
MAX_GAP = 0.5             # TEL-RIO PerceptionConstants.opponentsMaxAgeSec


def _p(values, q):
    v = sorted(values)
    return v[min(len(v) - 1, int(q * len(v)))] if v else float('nan')


class OpponentsTest:

    def __init__(self, args):
        self.args = args
        self.route = Route(start=opponent_sim.PI_TEST_START, steps=opponent_sim.PI_TEST_ROBOT_STEPS,
                           vmax=opponent_sim.PI_TEST_ROBOT_SPEED)
        self.duration = min(self.route.duration, opponent_sim.pi_test_duration())
        self.opponents = opponent_sim.pi_test_opponents()
        self.model = OdomModel()
        s, e = self.route.start, INITIAL_ERROR
        self.believed = (s[0] + e[0], s[1] + e[1], wrap(s[2] + e[2]))
        self.rio = RioNt(args.listen, args.port)
        self.pose_pub = self.rio.inst.getDoubleArrayTopic('/rio/pose').publish(
            ntcore.PubSubOptions(sendAll=True, periodic=0.02))
        self.state = 'wait_pi'
        self.started = time.monotonic()
        self.now = ntcore._now() / 1e6
        self.first_until = None
        self.t0 = None             # 下半場（劇本、路線）開始的 server 時間
        self.half = 'FIRST'
        self.phase_sent = None
        self.hb_first = self.hb_change = self.last_hb = None
        self.first_half_msgs = 0
        self.msgs = []             # (收到的 server 時間, τ, [對手 (id, x, y, vx, vy, moving)])

    def log(self, text):
        rel = f'{self.now - self.t0:7.2f}' if self.t0 is not None else '   等待'
        print(f'[{rel}] {text}')

    def set_phase(self, half, phase):
        if (half, phase) != self.phase_sent:
            self.phase_sent = (half, phase)
            self.rio.phase_pub.set([half, phase, ''])
            self.log(f'/rio/phase = {half} {phase}')

    def route_time(self, t):
        return -1.0 if self.t0 is None else t - self.t0

    def send_odom(self):
        for age in ODOM_AGES_SEC:
            t = self.now - age
            rt = self.route_time(t)
            truth = self.route.pose_at(rt)
            odom = self.model.odom_from_true(truth)
            vel = self.model.odom_velocity(truth, self.route.velocity_at(rt))
            self.rio.odom_pub.set([*odom, *vel, t], int(t * 1e6))
        self.pose_pub.set([*self.route.pose_at(self.route_time(self.now)), self.now], int(self.now * 1e6))

    def read(self):
        for v in self.rio.hb_q.readQueue():
            if v.value != self.last_hb:
                self.last_hb, self.hb_change = v.value, self.now
                if self.hb_first is None:
                    self.hb_first = self.now
                    self.log('看到 nav_bridge 的 heartbeat，等它對時')
        for v in self.rio.opp_q.readQueue():
            data = list(v.value)
            if self.t0 is None:
                self.first_half_msgs += 1
                continue
            if not data or (len(data) - 1) % 6:
                continue
            rx = v.time / 1e6 if v.time > 0 else self.now  # server 收到的時間（這裡就是 server）
            opps = [tuple(data[i:i + 6]) for i in range(1, len(data), 6)]
            self.msgs.append((rx, data[0] - self.t0, opps))

    def step(self):
        a = self.args
        if self.state == 'wait_pi':
            self.set_phase('FIRST', 'DISABLED')
            online = self.hb_change is not None and self.now - self.hb_change <= 0.5
            if online and self.now - self.hb_first >= PI_SYNC_SEC:
                self.rio.init_pub.set([*self.believed, self.now], int(self.now * 1e6))
                self.first_until = self.now + FIRST_HALF_SEC
                self.set_phase('FIRST', 'DRIVE')
                self.log(f'上半場：停在起始框 {FIRST_HALF_SEC:.0f} s（opponent_tracker 不能送對手）')
                self.state = 'first'
            elif time.monotonic() - self.started > a.wait_pi:
                self.log(f'{a.wait_pi:.0f} 秒還沒看到 nav_bridge（/pi/heartbeat）')
                return False
        elif self.state == 'first':
            if self.now >= self.first_until:
                # 劇本、路線從這一刻開始：fake_scan 用 ROS 時間（= time.time()），這裡用 server 時間
                with open(a.start_file, 'w', encoding='utf-8') as f:
                    f.write(f'{time.time():.6f}\n')
                self.t0 = ntcore._now() / 1e6
                self.now = self.t0
                self.half = 'SECOND'
                self.log(f'下半場開始：寫 {a.start_file}（fake_scan 開始跑對手的劇本，{self.duration:.1f} s）；'
                         f'上半場收到 /pi/opponents {self.first_half_msgs} 筆')
                self.state = 'run'
        elif self.state == 'run':
            rt = self.now - self.t0
            if rt > self.duration + TAIL_SEC:
                self.set_phase('SECOND', 'DONE')
                return False
            self.set_phase('SECOND', self.route.phase_at(min(rt, self.route.duration - 1e-6)) if rt >= 0 else 'DRIVE')
        return True

    def run(self):
        next_report = time.monotonic() + 1.0
        n_seen = 0
        while True:
            loop_start = time.monotonic()
            self.now = ntcore._now() / 1e6
            self.read()
            more = self.step()
            self.send_odom()
            self.rio.inst.flush()
            if loop_start >= next_report and self.t0 is not None:
                new = self.msgs[n_seen:]
                n_seen = len(self.msgs)
                if new:
                    rx, tau, opps = new[-1]
                    truth = opponent_sim.truth(self.opponents, tau)
                    desc = '、'.join(f'#{int(o[0])} ({o[1]:.2f}, {o[2]:.2f}) {"動" if o[5] else "停"}' for o in opps) or '沒有'
                    tdesc = '、'.join(f'{"AB"[int(t[0]) - 1]} ({t[1]:.2f}, {t[2]:.2f}) {"動" if t[5] else "停"}'
                                      for t in truth)
                    self.log(f'/pi/opponents {len(new)}/s，{(rx - (tau + self.t0)) * 1000:.0f} ms 前：{desc}｜真的：{tdesc}')
                else:
                    self.log('這一秒沒有收到 /pi/opponents')
                next_report += 1.0
            if not more:
                break
            time.sleep(max(0.0, LOOP_SEC - (time.monotonic() - loop_start)))
        time.sleep(0.3)
        self.now = ntcore._now() / 1e6
        self.read()
        self.rio.close()


def analyze(msgs, opponents, t0=0.0, duration=None, first_half_msgs=0):
    """msgs：[(收到的 server 時間, τ, [(id, x, y, vx, vy, moving)])]（t0 = 下半場開始的 server 時間）→ 結果 dict。"""
    a_opp, b_opp = opponents[0], opponents[1]
    changes = a_opp.motion_changes()
    spins = [(s[0], s[1]) for s in a_opp.route.segments
             if s[2] == 'move' and math.hypot(s[4][0] - s[3][0], s[4][1] - s[3][1]) < 1e-6]
    b_move = next((t for t, m in b_opp.motion_changes() if m), None)
    r = {'n': len(msgs), 'first_half_msgs': first_half_msgs, 'pos': [], 'vel': [], 'flag_ok': 0, 'flag_n': 0,
         'spin_moving': 0, 'spin_n': 0, 'missing': 0, 'false': 0, 'ages': [], 'gaps': [], 'b_before': 0,
         'b_first_after': None, 'b_after_n': 0, 'b_after_seen': 0, 'b_after_moving': 0, 'delays': [], 'a_ids': set()}
    b_stop = next((t for t, m in b_opp.motion_changes() if not m), None)
    last_rx = None
    flags = []  # (τ, A 的 moving)
    for rx, tau, opps in msgs:
        if duration is not None and tau > duration:
            continue
        r['ages'].append(rx - (tau + t0))
        if last_rx is not None:
            r['gaps'].append(rx - last_rx)
        last_rx = rx
        truth = {int(t[0]): t for t in opponent_sim.truth(opponents, tau)}
        used = set()
        match = {}
        for oid, t in truth.items():
            best = None
            for k, o in enumerate(opps):
                d = math.hypot(o[1] - t[1], o[2] - t[2])
                if k not in used and d <= MATCH_DIST and (best is None or d < best[0]):
                    best = (d, k)
            if best is not None:
                used.add(best[1])
                match[oid] = (best[0], opps[best[1]])
        r['false'] += len(opps) - len(used)
        # B：停著的時候不該送；開過之後要送
        if b_move is not None and tau < b_move and 2 in match:
            r['b_before'] += 1
        if b_move is not None and tau >= b_move and 2 in match and r['b_first_after'] is None:
            r['b_first_after'] = tau - b_move
        if b_stop is not None and tau >= b_stop + 2.0:
            r['b_after_n'] += 1
            if 2 in match:
                r['b_after_seen'] += 1
                r['b_after_moving'] += 1 if match[2][1][5] > 0.5 else 0
        ta = truth[1]
        if 1 not in match:
            r['missing'] += 1
            continue
        d, o = match[1]
        r['a_ids'].add(int(o[0]))
        r['pos'].append(d)
        r['vel'].append(math.hypot(o[3] - ta[3], o[4] - ta[4]))
        moving = o[5] > 0.5
        flags.append((tau, moving))
        in_spin = any(s0 <= tau <= s1 + STOP_GRACE for s0, s1 in spins)
        if in_spin:
            r['spin_n'] += 1
            r['spin_moving'] += 1 if moving else 0
            continue
        grace = any(tc <= tau < tc + (START_GRACE if m else STOP_GRACE) for tc, m in changes)
        if not grace:
            r['flag_n'] += 1
            r['flag_ok'] += 1 if moving == bool(ta[5]) else 0
    for tc, m in changes:
        after = [(t, f) for t, f in flags if t >= tc]
        hit = next((t for t, f in after if f == m), None)
        r['delays'].append((tc, m, None if hit is None else hit - tc))
    return r


def summarize(r, out=print):
    n = max(r['n'], 1)
    pos, vel, ages, gaps = r['pos'], r['vel'], r['ages'], r['gaps']
    out(f'---- 對手追蹤測試總結：下半場收到 /pi/opponents {r["n"]} 筆（上半場 {r["first_half_msgs"]} 筆）')
    if pos:
        out(f'  A 位置誤差：中位數 {statistics.median(pos) * 100:.1f} cm、95% {_p(pos, 0.95) * 100:.1f} cm、最大 '
            f'{max(pos) * 100:.1f} cm；速度誤差 中位數 {statistics.median(vel):.2f}、95% {_p(vel, 0.95):.2f} m/s；'
            f'漏掉 {r["missing"]} 筆；編號 {sorted(r["a_ids"])}')
    out(f'  A 在不在動（不算開始動後 {START_GRACE} s、停下後 {STOP_GRACE} s）：對 {r["flag_ok"]}／{r["flag_n"]}；'
        f'原地轉時判斷成在動 {r["spin_moving"]}／{r["spin_n"]}（計畫書的已知限制，不算）')
    for tc, m, dl in r['delays']:
        out(f'    {tc:5.1f} s {"開始動" if m else "停下來"} → {"沒判斷出來" if dl is None else f"{dl:.2f} s 判斷出來"}')
    b = r['b_first_after']
    out(f'  B（只看得到輪子，參考、不算 PASS）：開始動之前送了 {r["b_before"]} 筆；開始動後 '
        f'{"沒送" if b is None else f"{b:.2f} s 有送"}；停下 2 s 後送了 {r["b_after_seen"]}／{r["b_after_n"]} 筆'
        f'（其中判斷成在動 {r["b_after_moving"]} 筆）')
    out(f'  假目標 {r["false"]} 筆（{r["false"] / n:.1%}）')
    if ages:
        out(f'  多舊（roboRIO 收到時）：中位數 {statistics.median(ages) * 1000:.0f} ms、95% {_p(ages, 0.95) * 1000:.0f} ms、'
            f'最大 {max(ages) * 1000:.0f} ms；間隔中位數 {statistics.median(gaps) * 1000:.0f} ms、最大 '
            f'{max(gaps) * 1000 if gaps else 0:.0f} ms')
    checks = [
        ('上半場不送', r['first_half_msgs'] == 0),
        ('A 位置誤差', bool(pos) and statistics.median(pos) <= MAX_POS_MEDIAN and _p(pos, 0.95) <= MAX_POS_P95),
        ('A 速度誤差', bool(vel) and statistics.median(vel) <= MAX_VEL_MEDIAN),
        ('A 漏掉', r['missing'] <= MAX_MISSING * n),
        ('A 在不在動', r['flag_n'] > 0 and r['flag_ok'] >= MIN_FLAG_OK * r['flag_n']),
        ('A 判斷的延遲', all(dl is not None and dl <= (MAX_START_DELAY if m else MAX_STOP_DELAY)
                          for _, m, dl in r['delays'])),
        ('假目標', r['false'] <= MAX_FALSE * n),
        ('多舊', bool(ages) and statistics.median(ages) <= MAX_AGE_MEDIAN and _p(ages, 0.95) <= MAX_AGE_P95),
        ('間隔', bool(gaps) and max(gaps) <= MAX_GAP),
    ]
    for name, ok in checks:
        out(f'  {"OK" if ok else "NG"}  {name}')
    return all(ok for _, ok in checks)


def write_csv(path, msgs, opponents, t0):
    with open(path, 'w', encoding='utf-8') as f:
        f.write('rx_age_s,tau_s,n,' + ','.join(f'{k}{i}' for i in (1, 2, 3) for k in ('id', 'x', 'y', 'vx', 'vy', 'mv'))
                + ',A_x,A_y,A_vx,A_vy,A_mv,B_x,B_y,B_mv\n')
        for rx, tau, opps in msgs:
            row = [f'{rx - (tau + t0):.4f}', f'{tau:.3f}', str(len(opps))]
            for i in range(3):
                row += [f'{v:.3f}' for v in opps[i]] if i < len(opps) else [''] * 6
            ta, tb = opponent_sim.truth(opponents, tau)
            row += [f'{ta[1]:.3f}', f'{ta[2]:.3f}', f'{ta[3]:.3f}', f'{ta[4]:.3f}', str(ta[5]), f'{tb[1]:.3f}',
                    f'{tb[2]:.3f}', str(tb[5])]
            f.write(','.join(row) + '\n')


def main(argv=None):
    p = argparse.ArgumentParser(description='對手追蹤測試用的假 roboRIO（跟 fake_scan scenario:=pi_test 一起用）')
    p.add_argument('--listen', default='')
    p.add_argument('--port', type=int, default=5810)
    p.add_argument('--start-file', required=True, help='下半場開始時寫 ROS 時間（fake_scan 的 start_file）')
    p.add_argument('--wait-pi', type=float, default=90.0)
    p.add_argument('--csv', default='')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace', line_buffering=True)
    test = OpponentsTest(args)
    print(f'對手追蹤測試的假 roboRIO：NT server 在 port {args.port}')
    try:
        test.run()
    except KeyboardInterrupt:
        test.rio.close()
        print('中途停止')
        return 130
    if test.t0 is None:
        print('==== 沒有開始（nav_bridge 沒連上）')
        return 1
    if args.csv:
        write_csv(args.csv, test.msgs, test.opponents, test.t0)
    r = analyze(test.msgs, test.opponents, test.t0, test.duration, test.first_half_msgs)
    return 0 if summarize(r) else 1


if __name__ == '__main__':
    sys.exit(main())
