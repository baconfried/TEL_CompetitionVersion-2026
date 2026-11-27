import pytest

from tel_vision_bridge.nt_time import (
    NtClock,
    ServerTimeResync,
    age_of_server_time,
    server_now,
    server_time_of_age,
)


def test_not_synced_returns_none():
    assert server_now(1_000_000, None) is None
    assert server_time_of_age(1_000_000, None, 0.05) is None
    assert age_of_server_time(1_000_000, None, 12.0) is None


def test_server_time_and_age_are_inverse():
    local_us, offset_us = 5_000_000_000, -4_990_000_000  # NT server 現在 = 10.0 s
    assert server_now(local_us, offset_us) == pytest.approx(10.0)
    t = server_time_of_age(local_us, offset_us, 0.035)  # 35 ms 前拍的照片
    assert t == pytest.approx(9.965)
    assert age_of_server_time(local_us, offset_us, t) == pytest.approx(0.035)


def test_clock_reads_now_and_offset_at_call_time():
    state = {'now': 1_000_000, 'offset': None}
    clock = NtClock(lambda: state['offset'], lambda: state['now'])
    assert not clock.synced()
    assert clock.server_time_of_age(0.0) is None
    assert clock.server_minus(1.0) is None

    state['offset'] = 2_000_000  # 同步了：server = local + 2 s
    assert clock.synced()
    assert clock.server_now() == pytest.approx(3.0)
    state['now'] = 1_500_000
    assert clock.server_now() == pytest.approx(3.5)
    assert clock.server_time_of_age(0.5) == pytest.approx(3.0)
    assert clock.age_of_server_time(3.25) == pytest.approx(0.25)
    # ROS 時間 1700000000.0 時的 NT server 時間 − ROS 時間
    assert clock.server_minus(1_700_000_000.0) == pytest.approx(3.5 - 1_700_000_000.0)


class FakeClient:
    """ServerTimeResync 用的假 client：開的時候就決定量到多少；sync_at 之前還沒對好時（None）。"""

    def __init__(self, offset, sync_at, sim):
        self.offset, self.sync_at, self.sim, self.closed = offset, sync_at, sim, False

    def offset_us(self):
        return self.offset if self.sim.now >= self.sync_at else None

    def close(self):
        self.closed = True


class Sim:
    """真的時差每秒變 rate_us（−42 = 筆電和視覺 Pi 的 −42 ppm），每 0.1 s poll 一次。bad：第幾次量測多加多少 µs；
    shift：(從幾秒開始, 之後每次量測都多加多少 µs)；never_sync：一直對不好時。"""

    def __init__(self, rate_us=-42.0, bad=None, shift=(1e9, 0.0), never_sync=False, **kw):
        self.now, self.rate, self.base0 = 0.0, rate_us, -1_000_000_000
        self.bad, self.shift, self.never_sync = bad or {}, shift, never_sync
        self.opened, self.applied = [], []
        self.rs = ServerTimeResync(self._open, **kw)

    def truth(self, t):
        return self.base0 + self.rate * t + (self.shift[1] if t >= self.shift[0] else 0.0)

    def _open(self):
        n = len(self.opened) + 1
        c = FakeClient(self.truth(self.now) + self.bad.get(n, 0.0), 1e9 if self.never_sync else self.now + 0.3, self)
        self.opened.append(c)
        return c

    def run(self, until):
        results = []
        while self.now < until - 1e-9:
            self.now = round(self.now + 0.1, 6)
            r = self.rs.poll(self.now, self.base0)
            if r is not None:
                results.append(r)
            self.applied.append((self.now, self.rs.offset_us(self.base0)))
        return results

    def max_error(self, t_from):
        return max(abs(off - self.truth(t)) for t, off in self.applied if t >= t_from)


def test_resync_tracks_drift_in_small_steps():
    sim = Sim()
    results = sim.run(600.0)
    assert all(r['ok'] for r in results) and 19 <= len(results) <= 20  # 連上就量，之後每 30 s（每次約 1.3 s）
    assert all(c.closed for c in sim.opened)
    assert sim.max_error(70.0) < 3000  # 修正後剩下不到 3 ms（沒有修正的話 600 s 時差 25 ms）
    steps = [abs(b[1] - a[1]) for a, b in zip(sim.applied, sim.applied[1:])]
    assert max(steps) <= 100 + 1e-6  # 每 0.1 s 最多改 0.1 ms：NT server 時間不會往回跳
    st = sim.rs.status(600.0)
    assert st['samples'] == len(results) and st['rejected'] == 0 and st['failed'] == 0
    assert -27 < st['correction_ms'] < -22 and -45 < st['ppm'] < -37 and st['last_sample_s'] < 31


def test_resync_needs_three_and_ignores_outliers():
    # 第一次量到的多 8 ms（還不到 3 次，不修正；中位數不會被它帶走）、第 6 次多 50 ms（跳太多，不採用）
    sim = Sim(bad={1: 8000, 6: 50_000})
    results = sim.run(400.0)
    assert sim.applied[300][1] == sim.base0  # 30 s 時只量了 2 次：還沒修正
    assert [r['reason'] for r in results].count('jump') == 1 and results[5]['reason'] == 'jump'
    assert sim.max_error(70.0) < 5000
    assert sim.rs.status(400.0)['rejected'] == 1


def test_resync_accepts_consistent_shift():
    # 200 s 之後量到的都多 30 ms（例如 Pi 的時鐘真的跳了）：前兩次不採用，連續三次一樣就接受，再每秒 1 ms 慢慢改過去
    sim = Sim(shift=(200.0, 30_000.0))
    results = sim.run(420.0)
    assert [r['reason'] for r in results].count('jump') == 2
    assert sim.max_error(400.0) < 3000


def test_resync_reconnect_disconnect_and_timeout():
    sim = Sim()
    sim.run(100.0)
    assert sim.rs.offset_us(sim.base0) != sim.base0  # 修正了
    new = sim.base0 + 123_456  # 主 client 重連、重新對時：馬上用新算的，從頭量
    assert sim.rs.offset_us(new) == new
    assert sim.rs.poll(100.1, new) is None
    st = sim.rs.status(100.1)
    assert st['since_s'] == 0.0 and st['samples'] == 0 and st['correction_ms'] == 0.0
    assert sim.rs.poll(100.2, None) is None and sim.rs.status(100.2) is None and sim.rs.offset_us(None) is None
    assert all(c.closed for c in sim.opened)
    # 一直對不好時（連不上）：5 s 就關掉（0.1 → 5.1 s）、30 s 後再試（35.1 → 40.1 s），不修正
    sim = Sim(never_sync=True)
    results = sim.run(41.0)
    assert [r['reason'] for r in results] == ['timeout', 'timeout']
    assert sim.rs.offset_us(sim.base0) == sim.base0 and sim.rs.status(41.0)['failed'] == 2
