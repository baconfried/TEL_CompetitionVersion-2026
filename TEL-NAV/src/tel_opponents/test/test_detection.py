"""detection.py：一圈掃描 → 對手的中心（合成掃描，tel_nav_bringup.scan_sim）。"""

import math

import numpy as np
import pytest

from tel_nav_bringup import map_points
from tel_nav_bringup.opponent_sim import ball_box, shape_segments
from tel_nav_bringup.scan_sim import ANGLE_MIN, Scanner, box_segments, ray_distances

from tel_opponents import detection
from tel_opponents import opponent_spec as spec

BOXES = map_points.box_array()


def scan_with(robot, opponents=(), balls=(), modules=False, noise=0.0, seed=1, inverted=False):
    """robot 停著（x, y, θ），opponents [(x, y, θ, 形狀)] → (Scanner, ranges)。"""
    sc = Scanner(clutter=list(balls), modules=modules, noise=noise, dropout=0.0, seed=seed, inverted=inverted)
    segs = []
    for x, y, th, shape in opponents:
        segs += shape_segments((x, y, th), shape)
    r = sc.scan(lambda t: robot, 0.0, 0.1, dynamic=(lambda t: segs) if segs else None)
    return sc, r


def run_detect(sc, r, robot, **kw):
    return detection.detect(r, ANGLE_MIN, sc.increment, robot, (0.0, 0.0, 0.0), BOXES, range_min=0.05,
                            range_max=12.0, **kw)


def test_alpha_beta_gains():
    a, b = spec.alpha_beta_gains(0.1)
    assert a == pytest.approx(0.60, abs=0.01)
    assert b == pytest.approx(0.27, abs=0.01)
    # dt 越大（掉了幾圈）越相信量測
    assert spec.alpha_beta_gains(0.3)[0] > a


def test_bin_time_offsets():
    # θ = 0（laser +x）在一圈中間（時間戳），+π 最早、−π 最晚；倒過來裝相反
    off = detection.bin_time_offsets(5, -math.pi, math.pi / 2, 0.1)
    assert off == pytest.approx([0.05, 0.025, 0.0, -0.025, -0.05])
    assert detection.bin_time_offsets(5, -math.pi, math.pi / 2, 0.1, inverted=True) == pytest.approx(-off)
    # 跟 scan_sim.Scanner 量每一格的時間一樣（一圈開始 + fraction × 一圈）
    sc = Scanner(clutter=False, modules=False)
    off = detection.bin_time_offsets(sc.n, ANGLE_MIN, sc.increment, 0.1)
    assert off == pytest.approx(sc.fraction * 0.1 - 0.05, abs=1e-9)


def test_interpolate_poses_unwraps_yaw():
    xs, ys, yaws = detection.interpolate_poses([-0.05, 0.05], [(0, 0, math.pi - 0.1), (1, 2, -math.pi + 0.1)],
                                               [-0.05, 0.0, 0.05, 0.1])
    assert xs == pytest.approx([0, 0.5, 1, 1])
    assert math.remainder(yaws[1] - math.pi, 2 * math.pi) == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize('yaw', [0.0, 0.4, math.pi / 4, 1.2])
def test_box_opponent_center(yaw):
    robot = (1.0, 1.0, 0.3)
    sc, r = scan_with(robot, [(3.2, 2.4, yaw, 'box')], noise=0.0)
    fr = run_detect(sc, r, robot)
    assert len(fr.opponents) == 1 and not fr.ambiguous
    c = fr.opponents[0].center
    assert math.hypot(c[0] - 3.2, c[1] - 2.4) < 0.08  # 斜 45° 時最差（約 6 cm）
    # 牆都扣掉了（剩下的點都是對手的）
    assert all(math.hypot(x - 3.2, y - 2.4) < 0.4 for x, y in zip(fr.opponents[0].xs, fr.opponents[0].ys))


def test_balls_are_small_and_removed_from_ball_free_scan():
    robot = (1.0, 2.0, 0.0)
    balls = [ball_box(2.0, 1.0), ball_box(2.5, 3.2), ball_box(3.5, 2.6)]
    sc, r = scan_with(robot, [(3.3, 1.2, 0.2, 'box')], balls=balls)
    fr = run_detect(sc, r, robot)
    assert len(fr.opponents) == 1 and len(fr.small) == 3 and not fr.ambiguous
    out = detection.ball_free_ranges(fr)
    for c in fr.small:
        assert np.all(np.isnan(out[c.idx]))
    assert np.all(np.isfinite(out[fr.opponents[0].idx]))
    # 跟 scan_obstacles 一樣：地圖上的點、車子自己的點也是 NaN
    assert np.all(np.isnan(out[fr.map_mask]))


def test_two_balls_apart_are_ambiguous_not_opponent():
    # 兩顆球相距 0.4 m：合併後夠大，但都是小段 →「不確定」（要看到它在動才送）
    robot = (1.0, 2.0, 0.0)
    sc, r = scan_with(robot, balls=[ball_box(3.0, 1.8), ball_box(3.0, 2.2)])
    fr = run_detect(sc, r, robot)
    assert not fr.opponents and len(fr.ambiguous) == 1


def test_wheels_only_is_ambiguous_with_good_center():
    robot = (1.0, 2.0, 0.0)
    sc, r = scan_with(robot, [(3.0, 2.3, 0.5, 'wheels')])
    fr = run_detect(sc, r, robot)
    assert not fr.opponents and len(fr.ambiguous) == 1
    c = fr.ambiguous[0].center
    assert math.hypot(c[0] - 3.0, c[1] - 2.3) < 0.08


def test_ball_beside_opponent_not_merged():
    # 對手旁邊 0.3 m 的球（離車身 > ATTACH_DISTANCE）不會被併進來把中心拉偏
    robot = (1.0, 2.0, 0.0)
    sc, r = scan_with(robot, [(3.0, 2.0, 0.0, 'box')], balls=[ball_box(2.6, 2.6)])
    fr = run_detect(sc, r, robot)
    assert len(fr.opponents) == 1 and len(fr.small) == 1
    c = fr.opponents[0].center
    assert math.hypot(c[0] - 3.0, c[1] - 2.0) < 0.05


def test_ball_in_front_splits_face_still_opponent():
    # 球擋在對手前面、把那一面切成兩半：兩半接起來還是「對手」，球不併進來
    robot = (1.0, 2.0, 0.0)
    sc, r = scan_with(robot, [(3.0, 2.0, 0.0, 'box')], balls=[ball_box(2.0, 2.0)])
    fr = run_detect(sc, r, robot)
    assert len(fr.opponents) == 1 and not fr.ambiguous
    c = fr.opponents[0].center
    assert math.hypot(c[0] - 3.0, c[1] - 2.0) < 0.08


def test_center_stays_inside_walls():
    robot = (2.0, 1.0, 0.0)
    sc, r = scan_with(robot, [(3.5, 0.3, 0.0, 'box')])  # 貼著右邊的牆（y = 0）
    fr = run_detect(sc, r, robot)
    assert fr.opponents
    assert fr.opponents[0].center[1] >= spec.CENTER_WALL_MARGIN - 1e-9


def test_deskew_while_rotating():
    # 車子 3 rad/s 原地轉：每一格用自己的位姿（5 個時間內插，跟節點一樣）中心才準。對手在左邊（θ = 90°，比時間戳早
    # 25 ms 量到，那時車頭少轉 0.075 rad），只用時間戳的位姿 2.3 m 外會差 15 cm 以上
    w = 3.0
    pose_at = lambda t: (2.5, 1.0, w * t)  # noqa: E731
    segs = shape_segments((2.5, 3.3, 0.0), 'box')
    sc = Scanner(clutter=False, modules=False, noise=0.0, dropout=0.0)
    r = sc.scan(pose_at, -0.05, 0.1, dynamic=lambda t: segs)  # 一圈中間 = t 0
    offs = detection.bin_time_offsets(sc.n, ANGLE_MIN, sc.increment, 0.1)
    fr_off = [-0.05, -0.025, 0.0, 0.025, 0.05]
    laser = detection.interpolate_poses(fr_off, [pose_at(t) for t in fr_off], offs)
    good = detection.detect(r, ANGLE_MIN, sc.increment, laser, (0, 0, 0), BOXES).opponents[0].center
    bad = detection.detect(r, ANGLE_MIN, sc.increment, pose_at(0.0), (0, 0, 0), BOXES).opponents[0].center
    assert math.hypot(good[0] - 2.5, good[1] - 3.3) < 0.05
    assert math.hypot(bad[0] - 2.5, bad[1] - 3.3) > 0.15


def test_wrap_around_joined():
    # 對手在正後方（θ = ±π，一圈的頭尾）：頭尾兩段接起來還是一台
    robot = (3.5, 1.5, 0.0)
    sc, r = scan_with(robot, [(1.0, 1.5, 0.0, 'box')])
    fr = run_detect(sc, r, robot)
    assert len(fr.opponents) == 1 and not fr.ambiguous
    c = fr.opponents[0].center
    assert math.hypot(c[0] - 1.0, c[1] - 1.5) < 0.05


def test_blind_sectors_and_view_through():
    robot = (1.0, 2.0, 0.0)
    blind = detection.BlindSectors()
    for k in range(30):
        sc, r = scan_with(robot, modules=True, seed=k)
        fr = run_detect(sc, r, robot, blind=blind.blind)
        blind.update(fr)
    b = blind.blind
    # 四個模組（±0.1875 m）的方向 ±45°、±135° 是死角，正前方不是
    for deg in (45, 135, -45, -135):
        assert b[int(np.argmin(np.abs(sc.angles - math.radians(deg))))]
    assert not b[int(np.argmin(np.abs(sc.angles)))]
    # 正前方 2 m 沒東西 → clear；有對手 → blocked；模組那個方向 → blind
    assert detection.view_through(fr, (3.0, 2.0)) == 'clear'
    assert detection.view_through(fr, (1.0 + 2 * math.cos(math.pi / 4), 2.0 + 2 * math.sin(math.pi / 4))) == 'blind'
    sc, r = scan_with(robot, [(3.0, 2.0, 0.0, 'box')], modules=True)
    fr = run_detect(sc, r, robot, blind=b)
    assert detection.view_through(fr, (3.6, 2.0)) == 'blocked'


def test_opponent_half_in_blind_sector():
    # 對手一半在模組的死角裡：露出的那一段夠長就還是「對手」，中心補到一個車寬（這個角度約 22 cm；不補的話更差）
    robot = (1.0, 2.0, 0.0)
    blind = detection.BlindSectors()
    for k in range(20):
        sc, r = scan_with(robot, modules=True, seed=k)
        blind.update(run_detect(sc, r, robot))
    a = math.radians(45)
    opp = (1.0 + 2.0 * math.cos(a) + 0.25, 2.0 + 2.0 * math.sin(a) - 0.25, 0.0)
    sc, r = scan_with(robot, [(*opp, 'box')], modules=True)
    fr = run_detect(sc, r, robot, blind=blind.blind)
    cand = fr.opponents + fr.ambiguous
    assert cand
    c = min(cand, key=lambda c: math.hypot(c.center[0] - opp[0], c.center[1] - opp[1])).center
    assert math.hypot(c[0] - opp[0], c[1] - opp[1]) < 0.25


def test_merge_segments_respects_max_diameter():
    # 兩段相距 0.3 m，但合起來超過 max_diameter 就不合併（兩台靠很近的對手）
    px = np.array([0.0, 0.1, 0.2, 0.3, 0.6, 0.7, 0.8, 0.9])
    py = np.zeros(8)
    starts = np.array([0, 4])
    groups, diam, _ = detection.merge_segments(px, py, starts, 0.6, 0.85)
    assert len(groups) == 2
    groups, diam, _ = detection.merge_segments(px, py, starts, 0.6, 1.0)
    assert len(groups) == 1 and diam[0] == pytest.approx(0.9)


def test_ray_helpers_consistent():
    # opponent_sim 的形狀跟 scan_sim 的 box_segments 一樣是封閉的長方形
    segs = shape_segments((0.0, 0.0, 0.0), 'box')
    assert segs == box_segments([(-0.25, -0.25, 0.25, 0.25)])
    d = ray_distances(np.array([-1.0]), np.array([0.0]), np.array([1.0]), np.array([0.0]), segs)
    assert d[0] == pytest.approx(0.75)


def test_wall_strip_is_not_opponent():
    # 定位偏了 15 cm：牆的點偏出 MAP_MARGIN 外連成一長條，不能當成對手（整群都在牆 WALL_BAND 內）
    robot = (1.0, 2.0, 0.0)
    sc, r = scan_with(robot)
    shifted = (robot[0] + 0.15, robot[1], 0.0)  # 以為車子在 x 多 0.15 的地方 → x = 0 的牆跑進場地 15 cm
    fr = run_detect(sc, r, shifted)
    assert not fr.opponents and not fr.ambiguous
    # 貼著牆的對手照樣看得到
    sc, r = scan_with(robot, [(2.5, 3.72, 0.0, 'box')])
    fr = run_detect(sc, r, robot)
    assert len(fr.opponents) == 1
