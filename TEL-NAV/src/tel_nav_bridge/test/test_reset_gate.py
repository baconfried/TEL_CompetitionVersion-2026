"""reset_gate.py：開賽重設起點之後，等 AMCL 套用、清 costmap，再把目標交給 Nav2。"""

import math

from tel_nav_bridge.reset_gate import ResetGate

LEFT = (0.30, 3.70, 0.0)
RIGHT = (0.30, 0.30, 0.0)


def test_waits_for_amcl_then_clears_then_releases():
    g = ResetGate(hold_sec=0.35, clear_sec=0.25, clears=2)
    assert not g.holding and g.poll(0.0) is None
    g.start(LEFT, 10.0)
    assert g.holding and g.poll(10.02) is None
    # AMCL 還在舊的位置（右邊起始框）：不算
    assert not g.on_amcl(RIGHT, 10.05) and g.poll(10.05) is None
    # 處理完下一圈掃描：在新的起點附近
    assert g.on_amcl((0.32, 3.68, 0.05), 10.11)
    assert abs(g.applied_after - 0.11) < 1e-9
    assert not g.on_amcl((0.32, 3.68, 0.05), 10.12)  # 已經套用了，之後的不用再算
    assert g.poll(10.12) == 'clear' and g.holding
    g.cleared()
    assert g.poll(10.14) is None
    g.cleared()
    assert g.poll(10.15) == 'release' and not g.holding
    assert g.poll(10.2) is None


def test_timeouts():
    g = ResetGate(hold_sec=0.35, clear_sec=0.25, clears=2)
    g.start(LEFT, 0.0)
    assert g.poll(0.34) is None
    assert g.poll(0.35) == 'clear' and g.applied_after is None  # AMCL 沒套用（沒有掃描）：等到逾時
    g.cleared()
    assert g.poll(0.59) is None
    assert g.poll(0.60) == 'release'  # 只回來一個：等到逾時


def test_heading_and_disabled():
    g = ResetGate()
    g.start(LEFT, 0.0)
    assert not g.on_amcl((0.30, 3.70, math.pi), 0.1)  # 方向差太多
    assert g.on_amcl((0.30, 3.70, 2 * math.pi - 0.1), 0.15)  # 角度繞一圈也算
    # hold_sec 0：不擋（沒開 AMCL 時）
    g = ResetGate(hold_sec=0.0)
    g.start(LEFT, 0.0)
    assert not g.holding and g.poll(1.0) is None
    # 沒有 Nav2（clears 0）：AMCL 套用了就放行
    g = ResetGate(clears=0)
    g.start(LEFT, 0.0)
    g.on_amcl(LEFT, 0.1)
    assert g.poll(0.1) == 'release'
