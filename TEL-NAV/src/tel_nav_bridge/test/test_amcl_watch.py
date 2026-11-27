"""amcl_watch.py：AMCL 重開的判斷、用里程計把位姿推到別的時間。"""

import math

import pytest

from tel_nav_bridge import amcl_watch
from tel_nav_bridge.amcl_watch import MISS_LIMIT, AmclWatch, OdomBuffer, compose, inverse, pose_difference, reset_sigmas


def test_compose_inverse():
    a, b = (1.0, 2.0, 0.7), (-0.3, 0.5, -2.5)
    assert compose(inverse(a), compose(a, b)) == pytest.approx(b)
    assert compose(a, inverse(a)) == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)
    assert pose_difference((0, 0, 3.1), (0.3, 0.4, -3.1)) == pytest.approx((0.5, 2 * math.pi - 6.2))


def test_reset_sigmas_grow_with_speed():
    assert reset_sigmas(0.05, 0.05, 0.0, 0.0) == (0.05, 0.05)
    assert reset_sigmas(0.05, 0.05, 2.0, -1.0) == pytest.approx((0.15, 0.10))


def active_watch(now=0.0):
    w = AmclWatch()
    w.on_state(False, now)
    w.on_state(True, now)
    return w


def test_first_activation_and_restart():
    w = AmclWatch()
    assert w.forward_ok(in_match=True)  # 還沒看過 lifecycle（fake_nav2）：照常送
    assert not w.on_state(None, 0.0)
    assert not w.on_state(False, 0.5)  # configuring
    assert w.state_seen and not w.forward_ok(in_match=True)
    assert w.forward_ok(in_match=False)  # 不在比賽中照常送
    assert w.on_state(True, 1.0) and w.pending and w.activations == 1
    assert not w.on_state(True, 1.5)  # 一直 active 不算新的
    assert not w.forward_ok(in_match=True)
    # 開賽前就開好：roboRIO 的 /rio/initial_pose 用掉就不用重設
    w.initial_pose_applied()
    assert not w.pending and w.forward_ok(in_match=True)
    # 比賽中當掉、重開：連續問不到 → 新的程式回答 unconfigured（False）→ active
    for k in range(MISS_LIMIT):
        w.on_state(None, 10.0 + 0.5 * k)
    assert w.active is None and not w.forward_ok(in_match=True)
    assert not w.on_state(False, 13.0)
    assert w.on_state(True, 15.0) and w.pending and not w.live and w.activations == 2
    assert not w.forward_ok(in_match=True)


def test_lost_for_a_while_is_not_a_restart():
    # 11/11：DDS 收不到一陣子（AMCL 其實沒事）：問不到 → 又 active，中間沒看到不是 active、身分也沒換 → 不算重開
    w = active_watch()
    w.initial_pose_applied()
    for k in range(MISS_LIMIT - 1):  # 一兩次沒回應：照舊
        assert not w.on_state(None, 1.0 + k, ident=(1,))
        assert w.active is True and w.forward_ok(in_match=True)
    for k in range(5):
        w.on_state(None, 5.0 + k)
    assert w.active is None and not w.forward_ok(in_match=True)  # 不見了：先不送
    assert not w.on_state(True, 20.0, ident=(1,))  # 又問得到了，同一個程式
    assert w.active is True and not w.pending and w.activations == 1 and w.forward_ok(in_match=True)


def test_restart_detected_by_identity():
    # 中間的 unconfigured 沒問到（例如 DDS 剛好收不到），但 /amcl_pose 的發布者換了 → 重開
    w = AmclWatch()
    assert w.on_state(True, 0.0, ident=(1,)) and w.activations == 1
    w.initial_pose_applied()
    for k in range(MISS_LIMIT):
        w.on_state(None, 1.0 + k)
    assert w.on_state(True, 9.0, ident=(2,)) and w.pending and w.activations == 2
    # 一直 active，身分突然換了（中間完全沒問到）：也算
    w.initial_pose_applied()
    assert w.on_state(True, 9.5, ident=(3,)) and w.pending and w.activations == 3
    assert not w.on_state(True, 10.0, ident=(3,))


def test_reset_waits_until_amcl_catches_up():
    w = active_watch(now=10.0)
    assert not w.reset_due(True, 5.0, 0.03, 10.2)  # 剛開好，還沒送過夠新的 /amcl_pose
    w.on_amcl_pose(0.44)  # 收 TF 落後：太舊的不算
    assert not w.reset_due(True, 5.0, 0.03, 10.5)
    w.on_amcl_pose(0.09)
    assert w.live and w.reset_due(True, 5.0, 0.03, 10.6)
    # 車子停著（AMCL 不更新）：開好 2 s 之後直接重設
    w = active_watch(now=10.0)
    assert not w.reset_due(True, 5.0, 0.03, 11.9)
    assert w.reset_due(True, 5.0, 0.03, 12.0)


def test_reset_due_conditions():
    w = active_watch()
    w.on_amcl_pose(0.08)
    now = 1.0
    assert w.reset_due(True, 5.0, 0.03, now)
    assert not w.reset_due(False, 5.0, 0.03, now)  # 不在比賽中
    assert not w.reset_due(True, 0.5, 0.03, now)  # 剛開賽：等 roboRIO 的 /rio/initial_pose
    assert not w.reset_due(True, None, 0.03, now)
    assert not w.reset_due(True, 5.0, None, now)  # 沒有 /rio/pose、還沒對時
    assert not w.reset_due(True, 5.0, 0.8, now)  # 太舊（重連時 NT 重送的）
    w.on_state(False, now)
    assert not w.reset_due(True, 5.0, 0.03, now)  # AMCL 不是 active：發了也收不到


def test_verify_after_reset():
    w = active_watch()
    w.on_amcl_pose(0.08)
    w.reset_sent(3.0)
    assert not w.pending and w.verifying and not w.forward_ok(in_match=True)
    assert not w.reset_due(True, 5.0, 0.03, 3.1)  # 只重設一次
    assert not w.on_compare(0.05, 0.01)
    assert not w.on_compare(0.40, 0.01)  # 對不上：重新數
    assert not w.on_compare(0.05, 0.01)
    assert not w.on_compare(0.05, math.radians(10))  # 角度差太多也不算
    for _ in range(amcl_watch.AGREE_COUNT - 1):
        assert not w.on_compare(0.10, 0.02)
    assert w.on_compare(0.10, 0.02)
    assert not w.verifying and w.forward_ok(in_match=True)
    # 一直對不上：逾時照常送
    w = active_watch()
    w.reset_sent(3.0)
    assert not w.verify_timed_out(7.9)
    assert w.verify_timed_out(8.0) and w.forward_ok(in_match=True)
    assert not w.verify_timed_out(9.0)
    # /rio/initial_pose 也清掉確認
    w = active_watch()
    w.reset_sent(3.0)
    w.initial_pose_applied()
    assert w.forward_ok(in_match=True)


def test_odom_buffer_interpolates_and_trims():
    b = OdomBuffer(keep_sec=1.0)
    assert b.latest() is None and b.at(0) is None
    for k in range(300):  # 100 Hz、3 s，沿 +x 1 m/s，θ 從 3.1 往上轉（會跨過 π）
        b.add(k * 10_000_000, 0.01 * k, 0.0, math.remainder(3.1 + 0.002 * k, 2 * math.pi))
    t_last, p_last = b.latest()
    assert t_last == 2_990_000_000 and p_last[0] == pytest.approx(2.99)
    assert b.at(1_000_000_000) is None  # 超過 1 s 的丟掉了
    p = b.at(2_505_000_000)
    assert p[0] == pytest.approx(2.505)
    assert math.remainder(p[2] - (3.1 + 0.002 * 250.5), 2 * math.pi) == pytest.approx(0.0, abs=1e-9)
    b.add(2_000_000_000, 9.0, 9.0, 0.0)  # 時間往回的不要
    assert b.latest()[0] == t_last


def test_transport_and_propagate_with_odom():
    # odom 座標系跟 map 差 (1, −2, 90°)；車子在 odom 裡邊往 +x 開 1 m/s 邊轉 0.5 rad/s
    b = OdomBuffer()
    map_from_odom = (1.0, -2.0, math.pi / 2)
    odom = [(0.01 * k, 0.002 * k * k / 100, 0.005 * k) for k in range(101)]
    for k, o in enumerate(odom):
        b.add(k * 10_000_000, *o)

    def truth(k):
        return compose(map_from_odom, odom[k])

    pose, stamp = b.propagate(truth(40), 400_000_000)
    assert stamp == 1_000_000_000
    assert pose == pytest.approx(truth(100))
    assert b.transport(truth(90), 900_000_000, 300_000_000) == pytest.approx(truth(30))
    assert b.transport(truth(90), 900_000_000, 5_000_000_000) is None
    # 時間不在里程計的範圍裡：原樣回傳
    assert b.propagate((1.0, 2.0, 0.3), 5_000_000_000) == ((1.0, 2.0, 0.3), 5_000_000_000)
    assert OdomBuffer().propagate((1.0, 2.0, 0.3), 7) == ((1.0, 2.0, 0.3), 7)
