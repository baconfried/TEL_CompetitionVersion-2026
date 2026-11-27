"""tracker.py：α-β 追蹤、在不在動、確認、看不到時留多久、/tel/opponents 的格式。"""

import math
import random

import pytest

from tel_nav_bridge.convert import split_opponents

from tel_opponents import opponent_spec as spec
from tel_opponents.tracker import OpponentTracker, TrackParams, fit_speed, flatten

DT = 0.1


def feed(tracker, path, t0=0.0, noise=0.0, seed=0, ambiguous=False, view=None):
    """path(t) → (x, y) 或 None（看不到）；回傳每一圈的輸出 [(t, outputs)]。"""
    rng = random.Random(seed)
    out = []
    t = t0
    for _ in range(10000):
        p = path(t)
        if p == 'end':
            break
        dets = [] if p is None else [(p[0] + rng.gauss(0, noise), p[1] + rng.gauss(0, noise), ambiguous)]
        out.append((t, tracker.update(t, dets, view=view)))
        t = round(t + DT, 6)
    return out


def test_static_confirmed_after_three_scans():
    tr = OpponentTracker()
    res = feed(tr, lambda t: (2.0, 1.5) if t < 3.0 else 'end', noise=0.03)
    assert res[0][1] == [] and res[1][1] == []
    assert len(res[2][1]) == 1 and res[2][1][0][0] == 1  # 第 3 圈送出，編號 1
    last = res[-1][1][0]
    assert math.hypot(last[1] - 2.0, last[2] - 1.5) < 0.05
    assert math.hypot(last[3], last[4]) < 0.3
    assert all(o[5] == 0 for _, outs in res for o in outs)  # 一直都判斷成停著


def test_moving_then_stop():
    # 停 1.5 s → 1.5 m/s 開 2 s → 停：開始動約 0.6 s、停下約 1 s 判斷出來（計畫書）
    def path(t):
        if t >= 6.0:
            return 'end'
        s = min(max(t - 1.5, 0.0), 2.0)
        return (1.0 + 1.5 * s, 2.0)
    res = feed(OpponentTracker(), path, noise=0.03)
    flags = [(t, outs[0][5]) for t, outs in res if outs]
    start = next(t for t, m in flags if m and t >= 1.5) - 1.5
    stop = next(t for t, m in flags if not m and t >= 3.5) - 3.5
    assert 0.2 < start < 0.9
    assert 0.2 < stop < 1.3
    mid = next(outs[0] for t, outs in res if t >= 3.2)
    assert mid[3] == pytest.approx(1.5, abs=0.25) and abs(mid[4]) < 0.2


def test_ambiguous_needs_motion():
    # 不確定的（兩三顆球、只看得到輪子的對手）停著不送，動了才送
    tr = OpponentTracker()
    res = feed(tr, lambda t: (2.0, 2.0) if t < 3.0 else 'end', noise=0.02, ambiguous=True)
    assert all(outs == [] for _, outs in res)
    tr = OpponentTracker()
    res = feed(tr, lambda t: (1.0 + 1.0 * t, 2.0) if t < 3.0 else 'end', noise=0.02, ambiguous=True)
    sent = [t for t, outs in res if outs]
    assert sent and sent[0] < 1.6


def test_lost_depends_on_view():
    def path(t):
        if t > 4.0:
            return 'end'
        return (2.0, 2.0) if t < 1.0 else None  # 1 s 後看不到
    for view, keep in (('clear', spec.LOST_VISIBLE_SEC), ('blocked', spec.LOST_OCCLUDED_SEC),
                       ('blind', spec.LOST_BLIND_SEC)):
        res = feed(OpponentTracker(), path, view=lambda p, v=view: v)
        last = max(t for t, outs in res if outs)
        assert last == pytest.approx(min(0.9 + keep, 4.0), abs=0.11), view


def test_reacquire_after_blind_with_gate_growth():
    # 對手開進死角 1 s（繼續開 1.5 m/s），出來時離預測很遠：還是同一個編號、舊的不留下
    def path(t):
        if t > 5.0:
            return 'end'
        x = 1.0 + 1.5 * max(t - 1.0, 0.0) if t < 3.5 else 4.75
        return None if 2.0 <= t < 3.0 else (min(x, 4.75), 2.0)
    res = feed(OpponentTracker(), path, noise=0.02, view=lambda p: 'blind')
    ids = {o[0] for _, outs in res for o in outs}
    assert ids == {1}
    assert all(len(outs) <= 1 for _, outs in res)


def test_stale_track_replaced_by_new_one():
    # 對手在死角裡、從很遠的地方出來（超過 gate）：新的確認時，舊的（0.5 s 沒看到）刪掉，不留鬼影
    p = TrackParams(gate_growth=0.0)
    tr = OpponentTracker(p)
    feed(tr, lambda t: (1.0, 1.0) if t < 1.0 else 'end')
    res = feed(tr, lambda t: (4.0, 3.0) if t < 3.0 else 'end', t0=1.5, view=lambda q: 'blind')
    assert [o[0] for o in res[-1][1]] == [2]
    assert tr.stats['replaced'] == 1


def test_outputs_inside_field_and_velocity_zero_when_coasting():
    tr = OpponentTracker()
    res = feed(tr, lambda t: (0.5 - 1.0 * t, 2.0) if t < 0.3 else (None if t < 2.0 else 'end'),
               view=lambda q: 'blind')
    for t, outs in res:
        for o in outs:
            assert o[1] >= spec.ROI[0] + spec.CENTER_WALL_MARGIN - 1e-9
            if t > 0.2 + 0.5 + 1e-6:
                assert o[3] == 0.0 and o[4] == 0.0


def test_fit_speed():
    h = [(0.1 * k, 0.5 * 0.1 * k, 0.0, 0.0, 0.0) for k in range(11)]
    assert fit_speed(h, 1.0, 1.0, 0.9, 5) == pytest.approx(0.5)
    assert fit_speed(h, 1.0, 1.0, 0.9, 5, centroid=True) == pytest.approx(0.0)
    assert fit_speed(h[:5], 0.4, 1.0, 0.9, 5) is None  # 不夠 0.9 s


def test_static_noise_rarely_moving():
    # 量測雜訊 σ 7 cm（計畫書的假設）停著 30 s：不會被當成在動
    tr = OpponentTracker()
    res = feed(tr, lambda t: (2.5, 2.0) if t < 30.0 else 'end', noise=0.07, seed=3)
    assert sum(1 for _, outs in res if outs and outs[0][5]) == 0


def test_flatten_matches_nav_bridge():
    data = flatten(123.25, [(1, 2.0, 3.0, 0.5, -0.1, 1), (2, 4.0, 1.0, 0.0, 0.0, 0)])
    stamp, rest = split_opponents(data)
    assert stamp == 123.25 and rest == [1, 2.0, 3.0, 0.5, -0.1, 1, 2, 4.0, 1.0, 0.0, 0.0, 0]
    assert split_opponents(flatten(5.0, [])) == (5.0, [])


def test_time_going_backwards_ignored():
    tr = OpponentTracker()
    feed(tr, lambda t: (2.0, 2.0) if t < 1.0 else 'end')
    before = tr.update(0.85, [(2.0, 2.0)])
    assert before and tr.last_t == pytest.approx(0.9)
