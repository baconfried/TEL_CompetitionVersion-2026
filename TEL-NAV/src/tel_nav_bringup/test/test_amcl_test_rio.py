"""amcl_test_rio 的判斷（analyze）：用路線自己做出「AMCL 送來的位姿」，看檢查和時間戳偏差算得對不對。"""

import math
import types

import pytest

from tel_nav_bringup import amcl_test_rio
from tel_nav_bringup.scan_sim import Route


def fake_test(bias=0.0, noise_xy=0.0, rate=10.0, skip_holds=False, sigma=0.03, start_error=0.0):
    """t0 = 100；每 1/rate 秒一筆，位姿 = 真實位姿（擷取時間 + bias）＋偏移；收到的時間 = 擷取時間 + 0.06 s。"""
    route = Route()
    t0 = 100.0
    lidar = []
    n = int(route.duration * rate)
    for k in range(n):
        rt = k / rate
        if skip_holds and route.phase_at(rt) in ('AIM', 'SHOOT'):
            continue
        x, y, th = route.pose_at(rt + bias)
        off = start_error if rt < 1.5 else noise_xy * (1 if k % 2 else -1)
        lidar.append((t0 + rt + 0.06, [x + off, y, th, sigma, sigma, 0.02, t0 + rt]))
    return types.SimpleNamespace(route=route, t0=t0, lidar=lidar)


def test_perfect_data_passes():
    checks, stats = amcl_test_rio.analyze(fake_test())
    assert all(ok for ok, _ in checks), checks
    assert stats['converge'] == pytest.approx(0.0)
    assert stats['bias'] == pytest.approx(0.0, abs=1e-6)


def test_bias_is_measured():
    # AMCL 位姿其實是一圈中間（晚 50 ms），標的是一圈開始
    checks, stats = amcl_test_rio.analyze(fake_test(bias=0.05))
    assert stats['bias'] == pytest.approx(0.05, abs=0.005)


def test_failures_detected():
    checks, _ = amcl_test_rio.analyze(fake_test(skip_holds=True))
    assert any(not ok and 'AIM' in text for ok, text in checks)
    checks, _ = amcl_test_rio.analyze(fake_test(noise_xy=0.1))
    assert not all(ok for ok, _ in checks)
    checks, _ = amcl_test_rio.analyze(fake_test(sigma=0.3))
    assert any(not ok and 'LidarPoseGate' in text for ok, text in checks)
    checks, stats = amcl_test_rio.analyze(fake_test(start_error=0.2))
    assert stats['converge'] == pytest.approx(1.5)
    checks, _ = amcl_test_rio.analyze(fake_test(rate=4.0))
    assert any(not ok and '移動中' in text and 'Hz' in text for ok, text in checks)


def test_initial_error_argument():
    assert amcl_test_rio._floats('0.04,-0.03,0.026', 3) == (0.04, -0.03, 0.026)
    with pytest.raises(Exception):
        amcl_test_rio._floats('1,2', 3)
    assert math.isnan(amcl_test_rio._p([], 0.5))


def fake_kill_test(kill_at=9.5, back_after=6.0, bad_after_kill=False):
    """AMCL 在 kill_at 關掉、back_after 秒後才有位姿；bad_after_kill：回來的第一筆是起始框（nav_bridge 沒擋住）。"""
    t = fake_test()
    t.kill_at = kill_at
    kept = []
    for recv, v in t.lidar:
        rt = v[6] - t.t0
        if kill_at <= rt < kill_at + back_after:
            continue
        kept.append((recv, v))
    if bad_after_kill:
        start = t.route.start
        rt = kill_at + back_after - 0.05
        kept.append((t.t0 + rt + 0.06, [start[0], start[1], start[2], 0.03, 0.03, 0.02, t.t0 + rt]))
        kept.sort(key=lambda e: e[1][6])
    t.lidar = kept
    return t


def test_kill_amcl_checks():
    checks, stats = amcl_test_rio.analyze(fake_kill_test())
    assert all(ok for ok, _ in checks), checks  # 停掉的那段不算進頻率
    assert stats['outage'][0] == 9.5 and stats['outage'][1] == pytest.approx(9.5 + 6.0 + 1.0, abs=0.11)
    checks, _ = amcl_test_rio.analyze(fake_kill_test(bad_after_kill=True))
    assert any(not ok and '重開之後送出的位姿' in text for ok, text in checks)
    checks, _ = amcl_test_rio.analyze(fake_kill_test(back_after=30.0))
    assert any(not ok and '沒有位姿回來' in text for ok, text in checks)


def test_minus_outage():
    assert amcl_test_rio._minus(0.0, 10.0, None) == 10.0
    assert amcl_test_rio._minus(0.0, 10.0, (2.0, 5.0)) == pytest.approx(7.0)
    assert amcl_test_rio._minus(6.0, 10.0, (2.0, 5.0)) == pytest.approx(4.0)
    assert amcl_test_rio._minus(3.0, 4.0, (2.0, 5.0)) == pytest.approx(0.0)
    assert amcl_test_rio._minus(5.0, 4.0, None) == 0.0
