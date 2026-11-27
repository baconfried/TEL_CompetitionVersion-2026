"""amcl_test_rio：AMCL 測試用的假 roboRIO（NT server，不依賴 rclpy）。scripts/amcl_test.sh 跟 fake_scan 一起開。

照 scan_sim.Route 開一趟：起始框 → 中間射擊點（停著 AIM、SHOOT）→ 場地裡繞一圈（邊開邊轉）→ 左欄射擊點（AIM、SHOOT）。
送 /rio/odom（100 Hz，真實位姿經過 OdomModel：odom 座標系跟 map 不一樣、位移多 2%）、/rio/phase、開始時送一次
/rio/initial_pose（起點故意擺歪 --initial-error，像實際擺車的誤差），收 /pi/lidar/pose，跟擷取時間那一刻的真實位姿比。

檢查（全部 OK 才 PASS，結束碼 0）：
  - 開始後 CONVERGE_SEC 秒內收斂（誤差 < 5 cm、2°）；之後才算下面的誤差
  - 移動中：AMCL 每一圈都更新（頻率）、誤差的 95%
  - 停著（AIM、SHOOT，停下來 0.3 s 後）：nav_bridge 10 Hz 叫 request_nomotion_update，AMCL 也要一直送；誤差的最大值
  - 送到 roboRIO 時擷取時間多舊
  - roboRIO 的 LidarPoseGate 收不收（σxy ≤ 0.15 m、σθ ≤ 8°）
--kill-amcl-at 秒：路線開始後幾秒建立 --kill-file（amcl_test.sh 看到就把 AMCL 關掉，launch 會重開它）。AMCL 重開後從
  amcl.yaml 的起始框開始；nav_bridge 要先不送錯的位姿、再用 /rio/pose（這裡照真實位姿送，50 Hz）重設 AMCL。多檢查：
  關掉後 RESTART_MAX_SEC 秒內有位姿回來、關掉之後收到的位姿誤差都在 RESTART_MAX_ERR 內（沒有起始框那種錯的）；
  關掉到回來後 RESTART_SETTLE_SEC 這段不算進上面的頻率和誤差。
另外印「時間戳偏差」：移動方向上的誤差 ÷ 速度（最小平方）。AMCL 位姿實際上是哪個時間的位置，比它標的時間晚（+）或早（−）
多少；scan_stamp 改成一圈中間後應該接近 0（不改約 +50 ms）。

  python3 -m tel_nav_bringup.amcl_test_rio [--speed 2.0] [--accel 3.0] [--initial-error 0.04,-0.03,0.026]
"""

import argparse
import math
import statistics
import sys
import time

import ntcore

from tel_nav_bridge.fake_rio import RioNt

from .scan_sim import DEFAULT_ODOM_SCALE, DEFAULT_ROUTE, LOOP_STEPS, OdomModel, Route, pose_error, wrap

LOOP_SEC = 0.02
ODOM_AGES_SEC = (0.015, 0.005)
PI_SYNC_SEC = 3.0  # 看到 heartbeat 之後等多久才開始（nav_bridge 跟 NT server 對時）
START_DELAY_SEC = 0.5  # 送 /rio/initial_pose 之後多久開始動
TAIL_SEC = 1.0
CONVERGE_SEC = 3.0
CONVERGED_XY, CONVERGED_TH = 0.05, math.radians(2.0)
HOLD_SETTLE_SEC = 0.3
# PASS 的門檻
MIN_MOVING_HZ = 7.0
MIN_HOLD_HZ = 5.0
MAX_MOVING_P95_XY = 0.08
MAX_MOVING_P95_TH = math.radians(3.0)
MAX_HOLD_XY = 0.04
MAX_HOLD_TH = math.radians(1.5)
MAX_AGE_MEDIAN = 0.15
GATE_MAX_AGE = 0.25  # TEL-RIO LidarPoseGate 的 maxAgeSec：比這個舊的 roboRIO 丟掉
MAX_LATE_FRACTION = 0.02
GATE_SIGMA_XY, GATE_SIGMA_TH = 0.15, math.radians(8.0)  # TEL-RIO LidarPoseGate
MIN_GATE_FRACTION = 0.9
RESTART_MAX_SEC = 15.0  # AMCL 關掉後多久要有位姿回來（bond 逾時 4 s＋respawn 2 s＋重新啟動）
RESTART_MAX_ERR = 0.15  # AMCL 關掉之後收到的位姿，誤差最多多少（起始框那種錯的位姿不能送出去）
RESTART_SETTLE_SEC = 1.0


def _floats(text, n):
    v = [float(a) for a in text.split(',')]
    if len(v) != n:
        raise argparse.ArgumentTypeError(f'要 {n} 個數字（逗號分開）：{text}')
    return tuple(v)


class AmclTest:

    def __init__(self, args):
        self.args = args
        laps = max(1, getattr(args, 'laps', 1))
        self.route = Route(steps=DEFAULT_ROUTE + LOOP_STEPS * (laps - 1), vmax=args.speed, amax=args.accel)
        self.model = OdomModel(scale=args.odom_scale)
        s, e = self.route.start, args.initial_error
        self.believed = (s[0] + e[0], s[1] + e[1], wrap(s[2] + e[2]))
        self.rio = RioNt(args.listen, args.port)
        # roboRIO 融合後的位姿（AMCL 重開時 nav_bridge 拿來重設）：照真實位姿送
        self.pose_pub = self.rio.inst.getDoubleArrayTopic('/rio/pose').publish(
            ntcore.PubSubOptions(sendAll=True, periodic=0.02))
        self.kill_at = None  # 真的建立 --kill-file 的路線時間
        self.t0 = None  # 路線開始的 NT server 時間
        self.state = 'wait_pi'
        self.phase_sent = None
        self.last_hb = None
        self.hb_change = None
        self.hb_first = None
        self.lidar = []  # (收到的時間, [x, y, θ, σx, σy, σθ, 擷取時間])
        self.now = ntcore._now() / 1e6

    def log(self, text):
        rel = f'{self.now - self.t0:7.2f}' if self.t0 is not None else '   等待'
        print(f'[{rel}] {text}')

    def set_phase(self, phase):
        if phase != self.phase_sent:
            self.phase_sent = phase
            self.rio.phase_pub.set(['FIRST', phase, 'CENTER_TOP' if phase in ('AIM', 'SHOOT') else ''])
            self.log(f'/rio/phase = FIRST {phase}')

    def true_pose(self, t):
        return self.route.pose_at(-1.0 if self.t0 is None else t - self.t0)

    def send_odom(self):
        for age in ODOM_AGES_SEC:
            t = self.now - age
            rt = -1.0 if self.t0 is None else t - self.t0
            truth = self.route.pose_at(rt)
            odom = self.model.odom_from_true(truth)
            vel = self.model.odom_velocity(truth, self.route.velocity_at(rt))
            self.rio.odom_pub.set([*odom, *vel, t], int(t * 1e6))
        self.pose_pub.set([*self.true_pose(self.now), self.now], int(self.now * 1e6))

    def read(self):
        for v in self.rio.hb_q.readQueue():
            if v.value != self.last_hb:
                self.last_hb, self.hb_change = v.value, self.now
                if self.hb_first is None:
                    self.hb_first = self.now
                    self.log('看到 nav_bridge 的 heartbeat，等它對時')
        self.lidar += [(self.now, list(v.value)) for v in self.rio.lidar_q.readQueue() if len(v.value) == 7]

    def step(self):
        a = self.args
        if self.state == 'wait_pi':
            self.set_phase('DISABLED')
            online = self.hb_change is not None and self.now - self.hb_change <= 0.5
            if online and self.now - self.hb_first >= PI_SYNC_SEC:
                self.t0 = self.now + START_DELAY_SEC
                self.rio.init_pub.set([*self.believed, self.now], int(self.now * 1e6))
                self.log(f'開始：/rio/initial_pose = ({self.believed[0]:.3f}, {self.believed[1]:.3f}, '
                         f'{math.degrees(self.believed[2]):.1f}°)，真的起點 {self.route.start}；路線 '
                         f'{self.route.duration:.1f} s、最快 {a.speed} m/s、加速度 {a.accel} m/s²')
                self.set_phase('DRIVE')
                self.state = 'run'
            elif time.monotonic() - self.started > a.wait_pi:
                self.log(f'{a.wait_pi:.0f} 秒還沒看到 nav_bridge（/pi/heartbeat）')
                return False
        elif self.state == 'run':
            rt = self.now - self.t0
            if rt > self.route.duration + TAIL_SEC:
                self.set_phase('DONE')
                return False
            self.set_phase(self.route.phase_at(min(rt, self.route.duration - 1e-6)) if rt >= 0 else 'DRIVE')
            if a.kill_amcl_at is not None and self.kill_at is None and rt >= a.kill_amcl_at:
                open(a.kill_file, 'w').close()
                self.kill_at = rt
                self.log(f'建立 {a.kill_file}：amcl_test.sh 把 AMCL 關掉（launch 會重開它）')
        return True

    def run(self):
        self.started = time.monotonic()
        next_report = time.monotonic() + 1.0
        n_lidar = 0
        while True:
            loop_start = time.monotonic()
            self.now = ntcore._now() / 1e6
            self.read()
            more = self.step()
            self.send_odom()
            self.rio.inst.flush()
            if loop_start >= next_report:
                new = self.lidar[n_lidar:]
                n_lidar = len(self.lidar)
                if new and self.t0 is not None:
                    _, v = new[-1]
                    exy, eth = pose_error(v[:3], self.true_pose(v[6]))
                    self.log(f'AMCL 位姿 {len(new)}/s，最新的誤差 {exy * 100:.1f} cm、{math.degrees(eth):.2f}°，'
                             f'σ ({v[3] * 100:.1f}, {v[4] * 100:.1f}) cm、{math.degrees(v[5]):.2f}°')
                elif self.t0 is not None:
                    self.log('這一秒沒有收到 /pi/lidar/pose')
                next_report += 1.0
            if not more:
                break
            time.sleep(max(0.0, LOOP_SEC - (time.monotonic() - loop_start)))
        time.sleep(0.3)
        self.now = ntcore._now() / 1e6
        self.read()
        self.close()

    def close(self):
        self.pose_pub.close()
        self.rio.close()


def _p(values, q):
    v = sorted(values)
    return v[min(len(v) - 1, int(q * len(v)))] if v else float('nan')


def _minus(t0, t1, outage):
    """[t0, t1] 的長度，扣掉跟 outage（(開始, 結束) 或 None）重疊的部分。"""
    if t1 <= t0:
        return 0.0
    if outage is None:
        return t1 - t0
    return (t1 - t0) - max(0.0, min(t1, outage[1]) - max(t0, outage[0]))


def analyze(test):
    """回傳 (checks [(ok, 說明)], 統計 dict)。test 要有 route、t0、lidar。"""
    route, t0 = test.route, test.t0
    rows = []
    for recv, v in test.lidar:
        rt = v[6] - t0
        if rt < 0 or rt > route.duration:
            continue
        truth = route.pose_at(rt)
        exy, eth = pose_error(v[:3], truth)
        vel = route.velocity_at(rt)
        speed = math.hypot(vel[0], vel[1])
        along = ((v[0] - truth[0]) * vel[0] + (v[1] - truth[1]) * vel[1]) / speed if speed > 1e-6 else 0.0
        phase = route.phase_at(rt)
        seg = route._segment(rt)
        rows.append(dict(rt=rt, x=v[0], y=v[1], th=v[2], tx=truth[0], ty=truth[1], tth=truth[2],
                         ex=v[0] - truth[0], ey=v[1] - truth[1], eth_signed=wrap(v[2] - truth[2]),
                         exy=exy, eth=eth, speed=speed, along=along, moving=route.moving(rt), phase=phase,
                         settled=phase in ('AIM', 'SHOOT') and rt - seg[0] >= HOLD_SETTLE_SEC,
                         sxy=max(v[3], v[4]), sth=v[5], age=recv - v[6]))
    checks = []
    kill_at = getattr(test, 'kill_at', None)
    outage = None
    if kill_at is not None:
        later = [r for r in rows if r['rt'] > kill_at + 0.3]  # 關掉之前已經在路上的不算
        resume = later[0]['rt'] if later else None
        checks.append((resume is not None and resume - kill_at <= RESTART_MAX_SEC,
                       f'AMCL 在 {kill_at:.1f} s 關掉：' + ('之後沒有位姿回來' if resume is None else
                                                          f'{resume - kill_at:.1f} s 後位姿回來（最多 {RESTART_MAX_SEC:.0f} s）')))
        worst = max((r['exy'] for r in later), default=0.0)
        checks.append((worst <= RESTART_MAX_ERR,
                       f'AMCL 重開之後送出的位姿（{len(later)} 筆）最大誤差 {worst * 100:.1f} cm（門檻 '
                       f'{RESTART_MAX_ERR * 100:.0f} cm：沒有把起始框那種錯的位姿送出去）'))
        outage = (kill_at, (resume if resume is not None else route.duration) + RESTART_SETTLE_SEC)
        rows_all, rows = rows, [r for r in rows if not outage[0] <= r['rt'] <= outage[1]]
    conv = next((r['rt'] for r in rows if r['exy'] < CONVERGED_XY and r['eth'] < CONVERGED_TH), None)
    checks.append((conv is not None and conv <= CONVERGE_SEC,
                   f'收斂（誤差 < {CONVERGED_XY * 100:.0f} cm、{math.degrees(CONVERGED_TH):.0f}°）：'
                   + ('沒有' if conv is None else f'開始後 {conv:.2f} s')))
    after = [r for r in rows if conv is not None and r['rt'] >= conv]
    moving = [r for r in after if r['moving']]
    held = [r for r in after if r['settled']]
    move_time = sum(_minus(s[0], s[1], outage) for s in route.segments if s[2] == 'move')
    hold_time = sum(_minus(s[0] + HOLD_SETTLE_SEC, s[1], outage) for s in route.segments if s[5] in ('AIM', 'SHOOT'))
    n_moving = sum(1 for r in rows if r['moving'])
    move_hz = n_moving / move_time if move_time else 0.0
    hold_hz = sum(1 for r in rows if r['settled']) / hold_time if hold_time else 0.0
    checks.append((move_hz >= MIN_MOVING_HZ, f'移動中 {move_hz:.1f} Hz（至少 {MIN_MOVING_HZ:.0f}）'))
    checks.append((hold_hz >= MIN_HOLD_HZ, f'AIM／SHOOT 停著 {hold_hz:.1f} Hz（至少 {MIN_HOLD_HZ:.0f}，'
                                           f'request_nomotion_update）'))
    # 移動中的誤差只算 roboRIO 會用的（σ 過 LidarPoseGate 的）：σ 大的 AMCL 自己也知道不準，roboRIO 不收
    used = [r for r in moving if r['sxy'] <= GATE_SIGMA_XY and r['sth'] <= GATE_SIGMA_TH]
    if used:
        p95xy, p95th = _p([r['exy'] for r in used], 0.95), _p([r['eth'] for r in used], 0.95)
        checks.append((p95xy <= MAX_MOVING_P95_XY and p95th <= MAX_MOVING_P95_TH,
                       f'移動中誤差（LidarPoseGate 會收的 {len(used)} 筆）95%：{p95xy * 100:.1f} cm、'
                       f'{math.degrees(p95th):.2f}°（門檻 {MAX_MOVING_P95_XY * 100:.0f} cm、'
                       f'{math.degrees(MAX_MOVING_P95_TH):.0f}°）；中位數 {statistics.median(r["exy"] for r in used) * 100:.1f} cm、'
                       f'最大 {max(r["exy"] for r in used) * 100:.1f} cm（全部 {len(moving)} 筆的最大 '
                       f'{max(r["exy"] for r in moving) * 100:.1f} cm）'))
    else:
        checks.append((False, f'移動中沒有 LidarPoseGate 會收的 AMCL 位姿（全部 {len(moving)} 筆）'))
    if held:
        mxy, mth = max(r['exy'] for r in held), max(r['eth'] for r in held)
        checks.append((mxy <= MAX_HOLD_XY and mth <= MAX_HOLD_TH,
                       f'停著的誤差（{len(held)} 筆）最大 {mxy * 100:.1f} cm、{math.degrees(mth):.2f}°（門檻 '
                       f'{MAX_HOLD_XY * 100:.0f} cm、{math.degrees(MAX_HOLD_TH):.1f}°）；中位數 '
                       f'{statistics.median(r["exy"] for r in held) * 100:.1f} cm'))
    else:
        checks.append((False, '停著（AIM、SHOOT）沒有收到 AMCL 位姿'))
    ages = [r['age'] for r in rows]
    if ages:
        late = sum(1 for a in ages if a > GATE_MAX_AGE) / len(ages)
        checks.append((statistics.median(ages) <= MAX_AGE_MEDIAN and late <= MAX_LATE_FRACTION,
                       f'擷取時間多舊：中位數 {statistics.median(ages) * 1000:.0f} ms、最大 {max(ages) * 1000:.0f} ms；'
                       f'超過 {GATE_MAX_AGE * 1000:.0f} ms（roboRIO 丟掉）的 {late * 100:.1f}%（最多 {MAX_LATE_FRACTION * 100:.0f}%）'))
    gate = [r for r in after if r['sxy'] <= GATE_SIGMA_XY and r['sth'] <= GATE_SIGMA_TH]
    frac = len(gate) / len(after) if after else 0.0
    checks.append((frac >= MIN_GATE_FRACTION,
                   f'LidarPoseGate 的 σ 條件過的比例 {frac * 100:.0f}%（σxy 中位數 '
                   f'{statistics.median(r["sxy"] for r in after) * 100 if after else float("nan"):.1f} cm）'))
    # 時間戳偏差：移動方向上的誤差 ≈ 速度 × 偏差
    fast = [r for r in after if r['speed'] > 0.3]
    bias = (sum(r['along'] * r['speed'] for r in fast) / sum(r['speed'] ** 2 for r in fast)) if fast else None
    stats = dict(n=len(test.lidar), used=len(rows), converge=conv, bias=bias,
                 rows=rows_all if outage is not None else rows, outage=outage)
    return checks, stats


def summarize(test):
    print('---- 總結（amcl_test_rio）')
    if test.t0 is None:
        print('    NG 沒有開始（nav_bridge 沒連上）')
        return 1
    checks, stats = analyze(test)
    for ok, text in checks:
        print(f'    {"OK" if ok else "NG"} {text}')
    print(f'    收到 /pi/lidar/pose {stats["n"]} 筆（路線期間 {stats["used"]} 筆）')
    if stats['bias'] is not None:
        print(f'    時間戳偏差（AMCL 位姿實際的時間 − 標的時間，速度 > 0.3 m/s 的）：{stats["bias"] * 1000:+.0f} ms')
    rows = [r for r in stats['rows'] if stats['converge'] is not None and r['rt'] >= stats['converge']]
    if rows:
        print(f'    收斂後的平均誤差（map 座標）：x {statistics.mean(r["ex"] for r in rows) * 100:+.1f} cm、'
              f'y {statistics.mean(r["ey"] for r in rows) * 100:+.1f} cm、θ '
              f'{math.degrees(statistics.mean(r["eth_signed"] for r in rows)):+.2f}°')
    for lo, hi in ((0.05, 0.5), (0.5, 1.0), (1.0, 1.5), (1.5, 9.9)):
        sel = [r for r in rows if lo < r['speed'] <= hi]
        if sel:
            print(f'    速度 {lo:.2f}～{hi:.1f} m/s：{len(sel)} 筆，xy 中位數 '
                  f'{statistics.median(r["exy"] for r in sel) * 100:.1f} cm、移動方向平均 '
                  f'{statistics.mean(r["along"] for r in sel) * 100:+.1f} cm')
    if getattr(test.args, 'csv', ''):
        keys = ('rt', 'phase', 'moving', 'speed', 'x', 'y', 'th', 'tx', 'ty', 'tth', 'ex', 'ey', 'eth_signed', 'along',
                'sxy', 'sth', 'age')
        with open(test.args.csv, 'w', encoding='utf-8') as f:
            f.write(','.join(keys) + '\n')
            for r in stats['rows']:
                f.write(','.join(str(r[k]) if isinstance(r[k], str) else f'{float(r[k]):.6f}' for k in keys) + '\n')
        print(f'    每一筆存在 {test.args.csv}')
    return 0 if all(ok for ok, _ in checks) else 1


def main(argv=None):
    p = argparse.ArgumentParser(description='AMCL 測試用的假 roboRIO（跟 fake_scan 一起用）')
    p.add_argument('--listen', default='', help='聽哪個位址（預設全部）')
    p.add_argument('--port', type=int, default=5810)
    p.add_argument('--speed', type=float, default=2.0, help='最快 m/s（預設 2.0）')
    p.add_argument('--accel', type=float, default=3.0, help='加速度 m/s²（預設 3.0）')
    p.add_argument('--initial-error', type=lambda s: _floats(s, 3), default=(0.04, -0.03, math.radians(1.5)),
                   help='起點擺歪多少：x,y,θ（m、m、rad；預設 0.04,-0.03,0.026）')
    p.add_argument('--odom-scale', type=float, default=DEFAULT_ODOM_SCALE,
                   help=f'里程計比例誤差（要跟 fake_scan 的 odom_scale 一樣；預設 {DEFAULT_ODOM_SCALE}）')
    p.add_argument('--wait-pi', type=float, default=60.0, help='最多等 nav_bridge 幾秒')
    p.add_argument('--csv', default='', help='每一筆 /pi/lidar/pose 跟真實位姿的比較存成 CSV')
    p.add_argument('--kill-amcl-at', type=float, default=None,
                   help='路線開始後幾秒建立 --kill-file（amcl_test.sh 看到就把 AMCL 關掉）')
    p.add_argument('--kill-file', default='kill_amcl', help='--kill-amcl-at 時建立的檔案')
    p.add_argument('--laps', type=int, default=1, help='繞幾圈（預設 1；2 = 左欄射擊點射完再繞一圈）')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace', line_buffering=True)
    test = AmclTest(args)
    print(f'AMCL 測試的假 roboRIO：NT server 在 port {args.port}')
    try:
        test.run()
    except KeyboardInterrupt:
        test.close()
        print('中途停止')
        return 130
    return summarize(test)


if __name__ == '__main__':
    sys.exit(main())
