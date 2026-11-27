"""nav2_test_rio（Nav2 測試的假 roboRIO）的純 Python 部分：車子的模型、碰撞距離、腳本的目標點、總結的判斷。"""

import math
import types

import pytest

from tel_nav_bringup import field_map, field_spec, keepout_mask, nav2_test_rio as t, nav_spec
from tel_nav_bringup.scan_sim import CLUTTER_BOXES


def test_robot_sim_follows_body_command():
    sim = t.RobotSim((1.0, 1.0, math.pi / 2), accel=5.0, alpha=12.0)
    for _ in range(100):  # 1 s
        sim.step(0.01, (1.0, 0.0, 0.0))  # 車頭朝 +y：往前 = 場地的 +y
    vx, vy, w = sim.vel
    assert vx == pytest.approx(0.0, abs=1e-9) and vy == pytest.approx(1.0)
    # 加速 0.2 s 到 1 m/s：走了 0.1 m（加速段）＋ 0.8 m
    assert sim.pose[0] == pytest.approx(1.0, abs=1e-9)
    assert sim.pose[1] == pytest.approx(1.0 + 0.1 + 0.8, abs=0.01)
    assert sim.body_velocity() == pytest.approx((1.0, 0.0, 0.0), abs=1e-9)


def test_robot_sim_limits_and_stops():
    sim = t.RobotSim((0.0, 0.0, 0.0), accel=5.0, alpha=12.0, vmax=3.0, wmax=3.0)
    sim.step(0.1, (10.0, 0.0, 10.0))
    assert sim.vel[0] == pytest.approx(0.5) and sim.vel[2] == pytest.approx(1.2)  # 加速度上限
    for _ in range(100):
        sim.step(0.02, (10.0, 0.0, 0.0))
    assert math.hypot(*sim.vel[:2]) == pytest.approx(3.0) and sim.vel[2] == pytest.approx(0.0)  # 速度上限
    for _ in range(100):
        sim.step(0.02, (0.0, 0.0, -10.0))
    assert sim.vel[2] == pytest.approx(-3.0)
    for _ in range(100):
        sim.step(0.02, None)  # 停車
    assert sim.vel == pytest.approx((0.0, 0.0, 0.0), abs=1e-9)


def test_footprint_and_margins():
    c = t.footprint_corners((1.0, 2.0, 0.0))
    assert sorted(c) == sorted([(1.25, 2.25), (0.75, 2.25), (0.75, 1.75), (1.25, 1.75)])
    c45 = t.footprint_corners((0.0, 0.0, math.pi / 4))
    assert max(p[0] for p in c45) == pytest.approx(math.hypot(0.25, 0.25))
    assert t.red_line_margin((4.55, 2.0, 0.0)) == pytest.approx(0.20)
    assert t.red_line_margin((4.80, 2.0, 0.0)) == pytest.approx(-0.05)
    start = field_spec.START_POSES['right']
    assert t.wall_margin(start) == pytest.approx(0.05)  # 起始框的車離牆 5 cm


def test_polygon_distance():
    box = t.box_polygon((2.0, 2.0, 2.5, 2.5))
    assert t.polygon_distance(t.footprint_corners((1.0, 2.25, 0.0)), box) == pytest.approx(0.75)
    assert t.polygon_distance(t.footprint_corners((2.25, 2.25, 0.3)), box) == 0.0  # 重疊
    # 45° 的角對著方塊
    d = t.polygon_distance(t.footprint_corners((1.0, 2.25, math.pi / 4)), box)
    assert d == pytest.approx(1.0 - math.hypot(0.25, 0.25))
    assert t.opponent_clearance((2.3, 2.2, 0.0), CLUTTER_BOXES[0]) == 0.0


def _inscribed_clear(x, y):
    """(x, y) 離地圖上的牆、fake_scan 的對手和球多遠（Theta* 的起點、終點不能在 footprint 內切圓裡）。"""
    boxes = [b for _, b in field_map.obstacle_boxes()] + list(CLUTTER_BOXES)
    best = math.inf
    for x0, y0, x1, y1 in boxes:
        dx = max(x0 - x, 0.0, x - x1)
        dy = max(y0 - y, 0.0, y - y1)
        best = min(best, math.hypot(dx, dy))
    return best


def test_script_goals():
    mask = keepout_mask.build_mask()
    inscribed = min(nav_spec.HALF_FRAME_LENGTH, nav_spec.HALF_FRAME_WIDTH)
    drives = [s for s in t.SCRIPT if s[0] == 'drive']
    assert {s[3] for s in drives} == {'ARRIVED', 'FAILED', 'CANCELED'}
    for _, name, goal, expect, opts in drives:
        goals = [goal] + ([opts['regoal']] if 'regoal' in opts else [])
        final = goals[-1]
        if expect in ('ARRIVED', 'CANCELED'):
            for g in goals:
                # 到得了：不在 keepout、離障礙物超過 footprint 內切圓（再留 4 cm：膨脹的格子、AMCL 誤差）
                assert keepout_mask.is_keepout(mask, g[0], g[1]) is False, name
                assert _inscribed_clear(g[0], g[1]) >= inscribed + 0.04, (name, _inscribed_clear(g[0], g[1]))
        else:
            # 一定規劃失敗：在 keepout 裡，或在 fake_scan 的對手身上
            assert (keepout_mask.is_keepout(mask, final[0], final[1])
                    or _inscribed_clear(final[0], final[1]) == 0.0), name
    # 要繞過對手的那一段：從上一個目標（左欄）直線過去會撞到對手
    i = next(k for k, s in enumerate(drives) if s[1] == '繞過對手')
    a, b = drives[i - 1][4]['regoal'], drives[i][2]
    hits = [s for s in (k / 50 for k in range(51))
            if t.opponent_clearance((a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, 0.0)) == 0.0]
    assert hits


def test_kill_script():
    plain, kill = t.build_script(False), t.build_script(True)
    assert plain == t.SCRIPT
    # --kill：中間射擊點射完之後插進 KILL_STEPS，其他照舊
    assert len(kill) == len(plain) + len(t.KILL_STEPS)
    i = kill.index(t.KILL_STEPS[0])
    assert kill[i - 1] == ('phase', 'SHOOT', 1.0) and kill[i:i + len(t.KILL_STEPS)] == t.KILL_STEPS
    assert kill[:i] + kill[i + len(t.KILL_STEPS):] == plain
    drive = t.KILL_STEPS[0]
    assert drive[3] == t.ANY and 'kill_after' in drive[4]
    mask = keepout_mask.build_mask()
    assert keepout_mask.is_keepout(mask, drive[2][0], drive[2][1]) is False


def test_analyze_kill():
    d = t.DriveRecord(1, 'kill', (3.55, 3.5, 0.0), t.ANY)
    d.outcome = 'STALE'
    test = _fake_test([d])
    test.kill_at, test.recover_sec = 10.0, 9.5
    checks = t.analyze(test)
    assert checks[0][0] is True  # 被 kill 的那一次：結果不管
    assert any('重新 active' in text and ok for ok, text in checks)
    test.recover_sec = None
    assert any('沒有重新 active' in text and not ok for ok, text in t.analyze(test))


def _fake_test(drives, cmd_log=(), goal_log=(), cancel_log=(), status_log=()):
    return types.SimpleNamespace(drives=drives, min_red=0.1, min_opp=0.3, min_wall=0.05, cmd_log=list(cmd_log),
                                 goal_log=list(goal_log), cancel_log=list(cancel_log), status_log=list(status_log))


def test_analyze():
    d = t.DriveRecord(1, 'x', (4.35, 2.0, 0.0), 'ARRIVED')
    d.outcome, d.start, d.end = 'ARRIVED', 0.0, 3.0
    d.arrive_pose, d.arrive_speed, d.first_cmd_sec = (4.30, 2.02, 0.05), 0.3, 0.12
    f = t.DriveRecord(2, 'y', (4.8, 2.0, 0.0), 'FAILED')
    f.outcome, f.fail_sec = 'FAILED', 0.2
    c = t.DriveRecord(3, 'z', (3.0, 0.9, 0.0), 'CANCELED')
    c.outcome, c.cmd_after_cancel = 'CANCELED', 0
    goal_log = [(0.0, 0, 1, d.goal), (5.0, 0, 2, f.goal), (6.0, 0, 3, c.goal)]
    cancel_log = [(3.0, 0, 1, False), (5.3, 0, 2, False), (6.8, 0, 3, False)]
    status_log = [(0.02, 0, 1, 1), (3.02, 0, 1, 0), (5.02, 0, 2, 1), (5.32, 0, 2, 0), (6.02, 0, 3, 1), (6.82, 0, 3, 0)]
    cmd_log = [(0.1 + 0.02 * k, 0, [0.5, 0.0, 0.0, 0.09 + 0.02 * k, 1.0]) for k in range(100)]
    checks = t.analyze(_fake_test([d, f, c], cmd_log, goal_log, cancel_log, status_log))
    assert all(ok for ok, _ in checks), [text for ok, text in checks if not ok]
    # 到達時離目標太遠、取消後還有指令、壓到紅線 → NG
    d.arrive_pose = (4.1, 2.0, 0.0)
    c.cmd_after_cancel = 3
    bad = _fake_test([d, f, c], cmd_log, goal_log, cancel_log, status_log)
    bad.min_red = -0.01
    checks = t.analyze(bad)
    assert sum(1 for ok, _ in checks if not ok) == 3
