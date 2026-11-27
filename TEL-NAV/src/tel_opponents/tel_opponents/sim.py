"""對手偵測＋追蹤的模擬測試（計畫書：模擬 300 次）。純 Python＋numpy，電腦上跑：

    python -m tel_opponents.sim --runs 300          （在 TEL-NAV/src/tel_opponents 底下；VS Code「電腦：對手追蹤 300 次模擬」）

每一次隨機一個場面，用 tel_nav_bringup.scan_sim 合成 10 Hz 的掃描（跟 sllidar 一樣一圈 0.1 s、每一格用量到那一刻的
位姿和對手位置、雜訊 2 cm、掉點 2%、自己的四個模組），經過 detection.detect（deskew 用 5 個時間的位姿內插，跟節點一樣）
和 OpponentTracker，跟真實的對手比：
  - 對手：隨機的形狀（opponent_sim.SHAPES：0.5 m 方形 60%、0.6 × 0.45 長方形、只看得到四個輪子、0.4 m 方形），
    先停 2–3.5 s → 直線開 1–3 m（最快 0.8–2.5 m/s、加速度 3、邊開邊轉）→ 停 3–4 s；10% 停下來之後原地轉 90–180°
  - 我們的車：一半停著、一半開一段（最快 1–2 m/s、邊開邊轉），離對手的路線 1 m 以上
  - 球：2–6 顆（7 cm），離對手的路線 0.4 m 以上（離對手的表面 0.05 m 以上，太近會被合併）
  - 定位誤差（像 AMCL）：每次固定偏 σ 2 cm、0.3°，每圈再抖 0.5 cm
檢查（PASS_*）：位置誤差、停著被當成在動、開始動／停下來多久判斷出來、假目標、編號換掉、確認後漏掉（只算看得到的
時候：LiDAR 在車子中間，自己的四個模組在掃描裡各擋住約 17°，對手在死角裡本來就看不到）。
"""

import argparse
import math
import statistics
import sys
import time

import numpy as np

from tel_nav_bringup import map_points
from tel_nav_bringup.opponent_sim import SimOpponent, ball_box, dynamic_segments
from tel_nav_bringup.scan_sim import ANGLE_MIN, Route, Scanner, wrap

from . import detection
from .tracker import OpponentTracker

PERIOD = 0.1
MATCH_DIST = 0.8          # 輸出離真實位置這麼近才算「追到這台」
MIN_VISIBLE_POINTS = 5    # 掃描裡對手的點有這麼多才算「看得到」（漏掉只算看得到的時候；在模組的死角裡不算）
SHAPES = [('box', 0.6), ('rect', 0.15), ('wheels', 0.15), ('box40', 0.10)]
SPIN_FRACTION = 0.1
BOUNDS = (0.45, 0.45, 4.55, 3.55)   # 對手中心的範圍（離牆 0.45 m）
ROBOT_BOUNDS = (0.4, 0.4, 4.6, 3.6)
MIN_ROBOT_CLEARANCE = 1.0
MIN_BALL_CLEARANCE = 0.40
POSE_SIGMA_XY, POSE_SIGMA_TH, POSE_JITTER = 0.02, math.radians(0.3), 0.005
SAMPLE_OFFSETS = np.array([-0.5, -0.25, 0.0, 0.25, 0.5]) * PERIOD  # 節點查 TF 的 5 個時間（相對一圈中間）

# PASS 的門檻。計畫書的預期：位置誤差 7–12 cm、停著誤判成在動約 1/300、開始動約 0.6 s、停下約 1 s 判斷出來、約 1% 有不到
# 1 秒的假目標。這裡的場面比計畫書難（隨機 2–6 顆球、模組的死角約佔一圈 15%、只看得到輪子的對手）。11/11 的結果（300 次，
# --seed 0／1）：位置中位數 5.4／5.9 cm、95% 20.8／21.3 cm；停著誤判 6／9 次；開始動 0.63 s、停下 0.62 s（停下來看得到
# 1.5 s 還沒判斷出來 7／11 次）；假目標 13／29 次（兩顆球幾乎貼在一起看起來像一面車身約 3%；對手從死角出來時追丟、離
# 真實位置 0.8 m 以上）；編號換掉 20／24 次。門檻＝計畫書的數字，或 11/11 的結果再留一點餘裕（回歸檢查：改了程式之後
# 不要變差）。比計畫書差的那幾項見 TEL-NAV/HANDOFF.md「待確認」
PASS_POS_MEDIAN = 0.08
PASS_POS_P95 = 0.25
PASS_STATIC_FALSE_MOVING = 0.04   # 停著（不含原地轉）被當成在動的次數比例
PASS_START_DELAY_MEDIAN = 0.8
PASS_STOP_DELAY_MEDIAN = 1.3
PASS_MISSED_START = 0.05          # 看得到它在開 1 s 以上還沒判斷成在動（或停下來看得到 1.5 s 還沒判斷成停著）的比例
PASS_FALSE_TARGET_RUNS = 0.12     # 有假目標的次數比例
PASS_ID_SWITCH_RUNS = 0.10
PASS_MISSING = 0.02               # 確認之後、對手看得到時漏掉的圈數比例
PASS_NEVER_SENT = 0.01            # 看得到 1 s 以上（只看得到輪子的：看得到它在開 1 s 以上）卻一直沒送出的次數比例


def _inside(p, b):
    return b[0] <= p[0] <= b[2] and b[1] <= p[1] <= b[3]


def _route_points(route, step=0.1):
    return [route.pose_at(t) for t in np.arange(0.0, route.duration + step, step)]


def _min_dist(pts_a, pts_b):
    a = np.asarray([p[:2] for p in pts_a])
    b = np.asarray([p[:2] for p in pts_b])
    return float(np.min(np.hypot(a[:, None, 0] - b[None, :, 0], a[:, None, 1] - b[None, :, 1])))


def random_scenario(rng):
    """回傳 dict：opponent（SimOpponent）、robot（Route）、balls、pose_error、spin、shape。"""
    shapes, weights = zip(*SHAPES)
    shape = shapes[rng.choice(len(shapes), p=np.asarray(weights) / sum(weights))]
    while True:
        p0 = (rng.uniform(BOUNDS[0], BOUNDS[2]), rng.uniform(BOUNDS[1], BOUNDS[3]))
        d, a = rng.uniform(1.0, 3.0), rng.uniform(-math.pi, math.pi)
        p1 = (p0[0] + d * math.cos(a), p0[1] + d * math.sin(a))
        if _inside(p1, BOUNDS):
            break
    yaw0 = rng.uniform(-math.pi, math.pi)
    yaw1 = yaw0 + rng.uniform(-1.0, 1.0)
    steps = [('hold', rng.uniform(2.0, 3.5), ''), ('move', (p1[0], p1[1], yaw1))]
    spin = rng.random() < SPIN_FRACTION
    if spin:
        steps += [('hold', 1.5, ''), ('move', (p1[0], p1[1], yaw1 + rng.choice([-1, 1]) * rng.uniform(1.6, 3.1))),
                  ('hold', 2.5, '')]
    else:
        steps += [('hold', rng.uniform(3.0, 4.0), '')]
    opp = SimOpponent(1, (p0[0], p0[1], yaw0), steps, shape=shape, vmax=rng.uniform(0.8, 2.5), amax=3.0, wmax=2.5)
    opp_pts = _route_points(opp.route)

    robot = None
    for _ in range(200):
        s = (rng.uniform(ROBOT_BOUNDS[0], ROBOT_BOUNDS[2]), rng.uniform(ROBOT_BOUNDS[1], ROBOT_BOUNDS[3]),
             rng.uniform(-math.pi, math.pi))
        if _min_dist([s], opp_pts) < MIN_ROBOT_CLEARANCE:
            continue
        if rng.random() < 0.5:
            robot = Route(start=s, steps=[('hold', 30.0, 'AIM')])
            break
        d, a = rng.uniform(1.0, 2.5), rng.uniform(-math.pi, math.pi)
        e = (s[0] + d * math.cos(a), s[1] + d * math.sin(a), s[2] + rng.uniform(-1.5, 1.5))
        if not _inside(e, ROBOT_BOUNDS):
            continue
        cand = Route(start=s, steps=[('hold', rng.uniform(0.0, 2.0), 'DRIVE'), ('move', e), ('hold', 30.0, 'AIM')],
                     vmax=rng.uniform(1.0, 2.0), amax=3.0, wmax=3.0)
        if _min_dist(_route_points(cand), opp_pts) >= MIN_ROBOT_CLEARANCE:
            robot = cand
            break
    if robot is None:  # 找不到不會撞到的路線：停在離對手最遠的角落
        corners = [(0.5, 0.5, 0.0), (0.5, 3.5, 0.0), (4.5, 0.5, math.pi), (4.5, 3.5, math.pi)]
        s = max(corners, key=lambda c: _min_dist([c], opp_pts))
        robot = Route(start=s, steps=[('hold', 30.0, 'AIM')])
    robot_pts = _route_points(robot)

    balls = []
    for _ in range(int(rng.integers(2, 7))):
        for _ in range(50):
            b = (rng.uniform(0.2, 4.8), rng.uniform(0.2, 3.8))
            if _min_dist([b], opp_pts) >= MIN_BALL_CLEARANCE and _min_dist([b], robot_pts) >= 0.45:
                balls.append(ball_box(*b))
                break
    err = (rng.normal(0, POSE_SIGMA_XY), rng.normal(0, POSE_SIGMA_XY), rng.normal(0, POSE_SIGMA_TH))
    return {'opponent': opp, 'robot': robot, 'balls': balls, 'pose_error': err, 'spin': spin, 'shape': shape}


class RunResult:
    def __init__(self, sc):
        self.sc = sc
        self.records = []   # (t, 真實 (x, y, vx, vy, moving), 輸出 [(id, x, y, vx, vy, moving)])
        self.proc_sec = []


def run_one(seed, params=None, track_params=None):
    rng = np.random.default_rng(seed)
    sc = random_scenario(rng)
    opp, robot = sc['opponent'], sc['robot']
    scanner = Scanner(clutter=sc['balls'], modules=True, seed=int(rng.integers(1 << 30)))
    tracker = OpponentTracker(track_params)
    boxes = map_points.box_array()
    ex, ey, eth = sc['pose_error']
    dyn = dynamic_segments([opp])
    offsets = detection.bin_time_offsets(scanner.n, ANGLE_MIN, scanner.increment, PERIOD)
    res = RunResult(sc)
    blind = detection.BlindSectors()
    for k in range(int(opp.route.duration / PERIOD)):
        rev_start = k * PERIOD
        ranges = scanner.scan(robot.pose_at, rev_start, PERIOD, dynamic=dyn)
        mid = rev_start + PERIOD / 2
        t0 = time.perf_counter()
        samples = []
        for dt in SAMPLE_OFFSETS:  # AMCL 的位姿（真的＋誤差），像節點查 5 個時間的 TF
            x, y, th = robot.pose_at(mid + dt)
            samples.append((x + ex + rng.normal(0, POSE_JITTER), y + ey + rng.normal(0, POSE_JITTER), wrap(th + eth)))
        laser = detection.interpolate_poses(SAMPLE_OFFSETS, samples, offsets)
        frame = detection.detect(ranges, ANGLE_MIN, scanner.increment, laser, (0.0, 0.0, 0.0), boxes, params,
                                 range_min=0.05, range_max=12.0, blind=blind.blind)
        blind.update(frame)
        rp = robot.pose_at(mid)
        out = tracker.update(mid, [(*c.center, c.ambiguous, *c.centroid) for c in frame.opponents + frame.ambiguous],
                             view=lambda pt: detection.view_through(frame, pt), robot_xy=rp[:2])
        res.proc_sec.append(time.perf_counter() - t0)
        x, y, _ = opp.pose_at(mid)
        vx, vy = opp.velocity_at(mid)
        roi = frame.roi_mask
        visible = int(np.sum(np.hypot(frame.px[roi] - x, frame.py[roi] - y) < 0.45))
        res.records.append((mid, (x, y, vx, vy, opp.moving_at(mid)), out, visible))
    return res


def analyze_run(res):
    """一次的結果 → dict（每一項見 summarize）。"""
    opp = res.sc['opponent']
    changes = opp.motion_changes()
    t_start = changes[0][0] if changes else None
    t_stop = changes[1][0] if len(changes) > 1 else None
    spin_start = None
    if res.sc['spin']:
        segs = opp.route.segments
        spin_start = segs[3][0]
    r = {'pos_static': [], 'pos_moving': [], 'vel_static': [], 'vel_moving': [], 'pos_blind': [], 'blind_scans': 0,
         'scans': 0, 'ids': set(), 'false_scans': 0,
         'false_max_sec': 0.0, 'missing': 0, 'tracked': 0, 'confirm_sec': None, 'false_moving_static': False,
         'false_moving_spin': False, 'start_delay': None, 'stop_delay': None, 'vis_moving': 0.0, 'vis_after_stop': 0.0}
    false_run = 0
    stop_cleared = None
    # 追過這台的編號（離真實位置 MATCH_DIST 內過）：這些編號在對手看不到（死角）時離很遠，是「舊的預測」不是假目標
    own = {o[0] for t, tr, out, _ in res.records for o in out if math.hypot(o[1] - tr[0], o[2] - tr[1]) <= MATCH_DIST}
    for t, tr, out, visible in res.records:
        x, y, vx, vy, mv = tr
        best = None
        for o in out:
            d = math.hypot(o[1] - x, o[2] - y)
            if d <= MATCH_DIST and (best is None or d < best[0]):
                best = (d, o)
        others = [o for o in out if (best is None or o is not best[1])
                  and (o[0] not in own or visible >= MIN_VISIBLE_POINTS)]
        if others:
            r['false_scans'] += 1
            false_run += 1
            r['false_max_sec'] = max(r['false_max_sec'], false_run * PERIOD)
        else:
            false_run = 0
        seen = visible >= MIN_VISIBLE_POINTS
        r['scans'] += 1
        r['blind_scans'] += 0 if seen else 1
        if seen and t_start is not None and t_start <= t < (t_stop if t_stop is not None else math.inf):
            r['vis_moving'] += PERIOD
        if seen and t_stop is not None and t >= t_stop:
            r['vis_after_stop'] += PERIOD
        if best is None:
            if r['confirm_sec'] is not None and seen:
                r['missing'] += 1
            continue
        d, o = best
        if r['confirm_sec'] is None:
            r['confirm_sec'] = t
        r['tracked'] += 1
        r['ids'].add(o[0])
        if not seen:  # 在死角裡（看不到）：位置是預測、停住的，另外算；在不在動也不算
            r['pos_blind'].append(d)
            continue
        verr = math.hypot(o[3] - vx, o[4] - vy)
        (r['pos_moving'] if mv else r['pos_static']).append(d)
        (r['vel_moving'] if mv else r['vel_static']).append(verr)
        flag = o[5] == 1
        if t_start is not None and t < t_start and flag:
            r['false_moving_static'] = True
        if t_start is not None and t >= t_start and r['start_delay'] is None and flag:
            r['start_delay'] = t - t_start
        if t_stop is not None and t >= t_stop and r['start_delay'] is not None:
            if stop_cleared is None and not flag:
                stop_cleared = t
                r['stop_delay'] = t - t_stop
            elif stop_cleared is not None and flag:
                if spin_start is not None and t >= spin_start:
                    r['false_moving_spin'] = True
                else:
                    r['false_moving_static'] = True
    # 開的時候看得到不到 1 s（開得短、或在死角裡）：沒判斷出在動不算漏掉；停下來之後看得到不到 1.5 s：沒判斷成停著不算
    r['short_move'] = r['vis_moving'] < 1.0
    r['short_after_stop'] = r['vis_after_stop'] < 1.5
    return r


def _pct(v, q):
    if not v:
        return float('nan')
    v = sorted(v)
    return v[min(len(v) - 1, int(q * len(v)))]


def summarize(runs, out=print):
    """runs：[(RunResult, analyze_run 的 dict)] → (每一項 OK／NG 的清單, 全部 OK)。"""
    a = [r for _, r in runs]
    n = len(a)
    pos = [e for r in a for e in r['pos_static'] + r['pos_moving']]
    pos_s = [e for r in a for e in r['pos_static']]
    pos_m = [e for r in a for e in r['pos_moving']]
    vel_s = [e for r in a for e in r['vel_static']]
    vel_m = [e for r in a for e in r['vel_moving']]
    starts = [r['start_delay'] for r in a if r['start_delay'] is not None]
    missed_start = sum(1 for r in a if r['start_delay'] is None and not r.get('short_move'))
    stops = [r['stop_delay'] for r in a if r['stop_delay'] is not None]
    never_stop = sum(1 for r in a if r['start_delay'] is not None and r['stop_delay'] is None
                     and not r['short_after_stop'])
    static_fm = sum(1 for r in a if r['false_moving_static'])
    spin_runs = [r for (res, r) in runs if res.sc['spin']]
    spin_fm = sum(1 for r in spin_runs if r['false_moving_spin'])
    false_runs = sum(1 for r in a if r['false_scans'])
    false_max = max((r['false_max_sec'] for r in a), default=0.0)
    id_switch = sum(1 for r in a if len(r['ids']) > 1)
    missing = sum(r['missing'] for r in a)
    tracked = sum(r['tracked'] for r in a)
    confirm = [r['confirm_sec'] for r in a if r['confirm_sec'] is not None]
    # 一直沒送出：只算應該送得出來的（看得到 1 s 以上；只看得到輪子的對手要看得到它在開 1 s 以上，停著的分不出是不是球）
    never = sum(1 for res, r in runs if r['confirm_sec'] is None
                and (r['vis_moving'] >= 1.0 if res.sc['shape'] == 'wheels' else r['scans'] - r['blind_scans'] >= 10))
    proc = [p for res, _ in runs for p in res.proc_sec]

    out(f'---- 對手追蹤模擬 {n} 次（每次 {statistics.mean(len(res.records) for res, _ in runs) * PERIOD:.1f} s）')
    blind = [e for r in a for e in r['pos_blind']]
    out(f'  對手在死角裡（掃描裡 < {MIN_VISIBLE_POINTS} 點）：{sum(r["blind_scans"] for r in a)}／{sum(r["scans"] for r in a)} 圈；'
        f'這時送的位置（預測、停住的）誤差中位數 {statistics.median(blind) * 100 if blind else 0:.1f} cm（下面都只算看得到的時候）')
    out(f'  位置誤差：全部中位數 {statistics.median(pos) * 100:.1f} cm、95% {_pct(pos, 0.95) * 100:.1f} cm、'
        f'最大 {max(pos) * 100:.1f} cm；停著 中位數 {statistics.median(pos_s) * 100:.1f}／95% {_pct(pos_s, 0.95) * 100:.1f} cm；'
        f'在動 中位數 {statistics.median(pos_m) * 100:.1f}／95% {_pct(pos_m, 0.95) * 100:.1f} cm')
    out(f'  速度誤差（α-β）：停著 中位數 {statistics.median(vel_s):.2f}／95% {_pct(vel_s, 0.95):.2f} m/s；'
        f'在動 中位數 {statistics.median(vel_m):.2f}／95% {_pct(vel_m, 0.95):.2f} m/s')
    out(f'  開始動 → 判斷成在動：中位數 {statistics.median(starts):.2f} s、90% {_pct(starts, 0.9):.2f} s'
        f'（看得到它在開 1 s 以上還沒判斷出來 {missed_start} 次）')
    out(f'  停下來 → 判斷成停著：中位數 {statistics.median(stops):.2f} s、90% {_pct(stops, 0.9):.2f} s'
        f'（停下來之後看得到 1.5 s 以上還沒判斷成停著 {never_stop} 次）')
    out(f'  停著被當成在動：{static_fm}／{n} 次；原地轉被當成在動：{spin_fm}／{len(spin_runs)} 次（計畫書的已知限制）')
    out(f'  假目標：{false_runs}／{n} 次有（最長 {false_max:.1f} s）；編號換掉：{id_switch} 次；確認後漏掉 {missing}／'
        f'{missing + tracked} 圈；第一次送出 中位數 {statistics.median(confirm):.2f} s（一直沒送出 {never} 次）')
    out(f'  處理時間（偵測＋追蹤，這台電腦）：平均 {statistics.mean(proc) * 1000:.1f} ms、最大 {max(proc) * 1000:.1f} ms')
    by_shape = {}
    for res, r in runs:
        by_shape.setdefault(res.sc['shape'], []).extend(r['pos_static'] + r['pos_moving'])
    out('  各形狀的位置誤差（中位數／95%）：' + '、'.join(
        f'{k} {statistics.median(v) * 100:.1f}／{_pct(v, 0.95) * 100:.1f} cm' for k, v in sorted(by_shape.items()) if v))

    checks = [
        ('位置誤差中位數', statistics.median(pos) <= PASS_POS_MEDIAN, f'≤ {PASS_POS_MEDIAN * 100:.0f} cm'),
        ('位置誤差 95%', _pct(pos, 0.95) <= PASS_POS_P95, f'≤ {PASS_POS_P95 * 100:.0f} cm'),
        ('停著被當成在動', static_fm <= PASS_STATIC_FALSE_MOVING * n, f'≤ {PASS_STATIC_FALSE_MOVING:.0%}'),
        ('開始動的判斷', statistics.median(starts) <= PASS_START_DELAY_MEDIAN and missed_start <= PASS_MISSED_START * n,
         f'中位數 ≤ {PASS_START_DELAY_MEDIAN} s、漏掉 ≤ {PASS_MISSED_START:.0%}'),
        ('停下來的判斷', statistics.median(stops) <= PASS_STOP_DELAY_MEDIAN and never_stop <= PASS_MISSED_START * n,
         f'中位數 ≤ {PASS_STOP_DELAY_MEDIAN} s'),
        ('假目標', false_runs <= PASS_FALSE_TARGET_RUNS * n, f'≤ {PASS_FALSE_TARGET_RUNS:.0%} 次'),
        ('編號換掉', id_switch <= PASS_ID_SWITCH_RUNS * n, f'≤ {PASS_ID_SWITCH_RUNS:.0%} 次'),
        ('確認後漏掉', missing <= PASS_MISSING * (missing + tracked) and never <= PASS_NEVER_SENT * n,
         f'≤ {PASS_MISSING:.0%} 圈；一直沒送出 ≤ {PASS_NEVER_SENT:.0%} 次'),
    ]
    for name, ok, rule in checks:
        out(f'  {"OK" if ok else "NG"}  {name}（{rule}）')
    return checks, all(ok for _, ok, _ in checks)


def run_many(runs, seed=0, progress=None):
    out = []
    for i in range(runs):
        res = run_one(seed * 100003 + i)
        out.append((res, analyze_run(res)))
        if progress:
            progress(i + 1)
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description='對手偵測＋追蹤的模擬測試')
    p.add_argument('--runs', type=int, default=300)
    p.add_argument('--seed', type=int, default=0)
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace', line_buffering=True)
    t0 = time.monotonic()

    def progress(i):
        if i % 50 == 0:
            print(f'  {i}/{args.runs}（{time.monotonic() - t0:.0f} s）')

    runs = run_many(args.runs, args.seed, progress)
    _, ok = summarize(runs)
    print(f'==== {"PASS" if ok else "FAIL"}（{args.runs} 次，{time.monotonic() - t0:.0f} s）')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
