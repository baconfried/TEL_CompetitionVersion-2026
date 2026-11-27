"""opponent_sim.py（第 5 部分）：會動的對手、合成掃描的 dynamic。"""

import math

import numpy as np
import pytest

from tel_nav_bringup import opponent_sim
from tel_nav_bringup.opponent_sim import SimOpponent, dynamic_segments, shape_segments, truth
from tel_nav_bringup.scan_sim import Scanner


def test_opponent_route_and_truth():
    o = SimOpponent(3, (1.0, 1.0, 0.0), [('hold', 1.0, ''), ('move', (3.0, 1.0, 0.0)), ('hold', 1.0, '')], vmax=1.0)
    assert o.pose_at(0.5)[:2] == (1.0, 1.0) and not o.moving_at(0.5)
    t_mid = (o.route.segments[1][0] + o.route.segments[1][1]) / 2
    assert o.moving_at(t_mid) and o.velocity_at(t_mid)[0] == pytest.approx(1.0, abs=0.01)
    (oid, x, y, vx, vy, mv), = truth([o], t_mid)
    assert oid == 3 and x == pytest.approx(2.0) and mv == 1
    assert [m for _, m in o.motion_changes()] == [True, False]


def test_spin_in_place_not_moving():
    o = SimOpponent(1, (2.0, 2.0, 0.0), [('move', (2.0, 2.0, math.pi / 2)), ('hold', 1.0, '')])
    assert not any(o.moving_at(t) for t in np.arange(0.0, o.route.duration, 0.05))
    assert o.motion_changes() == []


def test_shapes():
    for name, boxes in opponent_sim.SHAPES.items():
        assert len(shape_segments((0.0, 0.0, 0.3), name)) == 4 * len(boxes)


def test_scanner_sees_moving_opponent_skewed():
    # 對手 2 m/s 橫著開：一圈裡先量到的那一邊跟後量到的不一樣（跟實車一樣會歪），沒有 dynamic 時看不到
    o = SimOpponent(1, (3.0, 1.0, 0.0), [('move', (3.0, 3.5, 0.0))], vmax=2.0, amax=50.0)
    sc = Scanner(world_segments=[], clutter=False, modules=False, noise=0.0, dropout=0.0)  # 沒有牆，只有對手
    robot = (1.0, 2.0, 0.0)
    t0 = o.route.duration / 2 - 0.05
    r = sc.scan(lambda t: robot, t0, 0.1, dynamic=dynamic_segments([o]))
    a = sc.angles
    xs, ys = robot[0] + r * np.cos(a), robot[1] + r * np.sin(a)
    near = np.isfinite(r) & (np.abs(xs - 2.75) < 0.05)
    assert near.sum() > 10
    r0 = sc.scan(lambda t: robot, t0, 0.1)
    assert not np.any(np.isfinite(r0) & (np.abs(robot[0] + r0 * np.cos(a) - 2.75) < 0.05))


def test_pi_test_scenario():
    opps, balls = opponent_sim.scenario('pi_test')
    assert len(opps) == 2 and len(balls) == 5
    with pytest.raises(ValueError):
        opponent_sim.scenario('nope')
    # 對手的路線離我們的車的路線、球都夠遠（不會撞、不會被合併）
    from tel_nav_bringup.scan_sim import Route
    robot = Route(start=opponent_sim.PI_TEST_START, steps=opponent_sim.PI_TEST_ROBOT_STEPS,
                  vmax=opponent_sim.PI_TEST_ROBOT_SPEED)
    for t in np.arange(0.0, opponent_sim.pi_test_duration(), 0.1):
        rp = robot.pose_at(t)
        for o in opps:
            p = o.pose_at(t)
            assert math.hypot(p[0] - rp[0], p[1] - rp[1]) > 1.0
            for b in balls:
                assert math.hypot(p[0] - (b[0] + b[2]) / 2, p[1] - (b[1] + b[3]) / 2) > 0.55
