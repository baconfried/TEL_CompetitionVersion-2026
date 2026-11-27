"""map_points.py：扣掉地圖上的點（牆的雜訊不標成障礙物，對手、球照樣標）。"""

import math

import numpy as np
import pytest

from tel_nav_bringup import field_spec, map_points, scan_sim
from tel_nav_bringup.scan_sim import CLUTTER_BOXES, Scanner


def test_distance_to_boxes():
    boxes = [(0.0, 0.0, 1.0, 1.0)]
    d = map_points.distance_to_boxes([0.5, 1.5, 2.0, -0.3], [0.5, 0.5, 2.0, 0.5], boxes)
    assert d == pytest.approx([0.0, 0.5, math.hypot(1.0, 1.0), 0.3])
    assert np.all(np.isinf(map_points.distance_to_boxes([1.0], [1.0], [])))


def test_noisy_walls_removed_clutter_kept():
    # 起始框（離兩面牆 0.30 m）合成一圈掃描（雜訊 2 cm、有對手和球），扣掉之後：牆的點都沒了，對手的點還在
    start = field_spec.START_POSES['right']
    sc = Scanner(noise=0.02, dropout=0.0, modules=False, seed=1)
    ranges = sc.scan(lambda t: start, 0.0, 0.1)
    boxes = map_points.box_array()
    out, removed = map_points.remove_map_points(ranges, sc.angles[0], sc.increment, start, boxes)
    a = sc.angles + start[2]
    ok = np.isfinite(out)
    xs, ys = start[0] + out[ok] * np.cos(a[ok]), start[1] + out[ok] * np.sin(a[ok])
    assert removed > 0.8 * np.isfinite(ranges).sum()  # 大部分是牆
    # 剩下的點都離牆超過 margin，而且都在對手或球附近（地圖上沒有的東西）
    assert np.all(map_points.distance_to_boxes(xs, ys, boxes) > map_points.DEFAULT_MARGIN)
    clutter = map_points.distance_to_boxes(xs, ys, CLUTTER_BOXES)
    assert len(xs) > 0 and np.all(clutter < 0.08)
    # 對手（0.5 m 方形）的點留下來了
    opp = map_points.distance_to_boxes(xs, ys, CLUTTER_BOXES[:1])
    assert (opp < 0.08).sum() >= 10


def test_opponent_next_to_wall_partly_kept():
    # 對手貼著右邊的牆（y 0.02–0.52）：離牆 10 cm 內的點扣掉，其他照樣標
    boxes = map_points.box_array()
    pose = (1.0, 1.5, -math.pi / 2)  # 車頭朝 −y，對著牆和對手
    opp = (0.75, 0.02, 1.25, 0.52)
    sc = Scanner(world_segments=scan_sim.box_segments([b for b in boxes]) + scan_sim.box_segments([opp]),
                 clutter=False, modules=False, noise=0.0, dropout=0.0)
    ranges = sc.scan(lambda t: pose, 0.0, 0.1)
    out, _ = map_points.remove_map_points(ranges, sc.angles[0], sc.increment, pose, boxes)
    a = sc.angles + pose[2]
    ok = np.isfinite(out)
    xs, ys = pose[0] + out[ok] * np.cos(a[ok]), pose[1] + out[ok] * np.sin(a[ok])
    on_opp = map_points.distance_to_boxes(xs, ys, [opp]) < 0.01
    assert on_opp.sum() > 20 and np.all(ys[on_opp] > 0.10 - 1e-9)


def test_nan_and_inf_untouched():
    out, removed = map_points.remove_map_points([math.inf, math.nan, 1.0], -0.1, 0.1, (2.5, 2.0, 0.0), [])
    assert math.isinf(out[0]) and math.isnan(out[1]) and out[2] == 1.0 and removed == 0


def test_remove_self_points_frame():
    # LiDAR 裝在 base_link (0.1, 0)、倒著朝後（yaw π）：laser 角度 0、0.3 m 的點是車身 (−0.2, 0)（扣掉），角度 −π、0.4 m 的點是
    # 車身 (0.5, 0)（留下）；量不到的照舊
    half = map_points.self_box_half()
    assert half == pytest.approx((0.31, 0.31))
    out, n = map_points.remove_self_points([0.4, 0.3, math.inf], -math.pi, math.pi, (0.1, 0.0, math.pi), half)
    assert n == 1
    assert out[0] == pytest.approx(0.4) and math.isnan(out[1]) and math.isinf(out[2])


def test_self_noise_removed():
    # 合成掃描的模組（±0.1875 ± 0.04）＋2 cm 雜訊：有些點落在 laser_filters 的車框濾波（±0.26）外面（11/11 nav2_test.sh 看到
    # 這些點被標成障礙物、貼著 footprint）；remove_self_points 之後 ±0.31 內都沒有點，外面的點（牆）一個都沒少
    pose = (2.5, 1.0, 0.3)
    sc = Scanner(noise=0.02, dropout=0.0, modules=True, clutter=False, seed=3)
    half = map_points.self_box_half()
    leaked = 0
    for k in range(20):
        ranges = sc.scan(lambda t: pose, 0.1 * k, 0.1)
        body = np.asarray(scan_sim.scan_points(ranges, angles=sc.angles)).reshape(-1, 2)
        cheb = np.abs(body).max(axis=1)
        leaked += int(((cheb > 0.26) & (cheb <= half[0])).sum())
        out, n = map_points.remove_self_points(ranges, sc.angles[0], sc.increment, (0.0, 0.0, 0.0), half)
        kept = np.asarray(scan_sim.scan_points(out, angles=sc.angles)).reshape(-1, 2)
        assert n == int((cheb <= half[0]).sum())
        assert len(kept) == int((cheb > half[0]).sum())
        assert np.all(np.abs(kept).max(axis=1) > half[0])
    assert leaked > 0  # 只靠 ±0.26 的濾波會漏


def test_below_range_min_untouched():
    # laser_filters 濾掉的點有的是 0：< range_min 的不算點，照舊、不算在扣掉的裡面
    out, n = map_points.remove_self_points([0.0, 0.2], 0.0, 0.1, (0.0, 0.0, 0.0), (0.31, 0.31), range_min=0.05)
    assert n == 1 and out[0] == 0.0 and math.isnan(out[1])
    out, n = map_points.remove_map_points([0.0], 0.0, 0.1, (0.0, 0.0, 0.0), [(-1.0, -1.0, 1.0, 1.0)], range_min=0.05)
    assert n == 0 and out[0] == 0.0
