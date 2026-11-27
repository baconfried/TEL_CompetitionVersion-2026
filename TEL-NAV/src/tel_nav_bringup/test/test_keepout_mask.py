"""紅線的 keepout 遮罩（keepout_mask.py → maps/keepout.pgm＋yaml）。"""

import math
from pathlib import Path

import pytest

from tel_nav_bringup import field_map, keepout_mask, nav_spec

PKG = Path(__file__).resolve().parents[1]


@pytest.fixture(scope='module')
def mask():
    return keepout_mask.build_mask()


def test_maps_folder_matches():
    bad = keepout_mask.check_mask(PKG / 'maps')
    assert not bad, f'maps/ 的 {bad} 不一致：在 src/tel_nav_bringup 底下跑 python -m tel_nav_bringup.keepout_mask'


def test_same_grid_as_field_map(mask):
    g = field_map.build_grid()
    assert (mask.x0, mask.y0, mask.nx, mask.ny, mask.res) == (g.x0, g.y0, g.nx, g.ny, g.res)
    text = mask.yaml_text('keepout.pgm')
    assert 'mode: trinary' in text


def test_keepout_boundary(mask):
    k = nav_spec.KEEPOUT_X
    assert k == pytest.approx(5.0 - math.hypot(0.25, 0.25) - 0.05)
    for y in (0.0, 0.3, 2.0, 3.9):
        assert keepout_mask.is_keepout(mask, k, y) is True
        assert keepout_mask.is_keepout(mask, k + 0.001, y) is True
        assert keepout_mask.is_keepout(mask, nav_spec.RED_LINE_X, y) is True  # 紅線上
        assert keepout_mask.is_keepout(mask, 7.0, y) is True  # 九宮格板前
        assert keepout_mask.is_keepout(mask, k - mask.res - 0.001, y) is False
        assert keepout_mask.is_keepout(mask, 2.5, y) is False
    # 牆外也是（整個 y），地圖外是 None
    assert keepout_mask.is_keepout(mask, 6.0, -0.4) is True
    assert keepout_mask.is_keepout(mask, 100.0, 2.0) is None


def test_robot_at_keepout_edge_does_not_touch_red_line():
    # 車中心停在 keepout 邊緣，車頭朝哪個方向，車框都不會壓到紅線（還留 KEEPOUT_MARGIN）
    for deg in range(0, 360, 5):
        th = math.radians(deg)
        front = max(nav_spec.KEEPOUT_X + math.cos(th) * a - math.sin(th) * b for a, b in nav_spec.FOOTPRINT)
        assert front <= nav_spec.RED_LINE_X - nav_spec.KEEPOUT_MARGIN + 1e-9


def test_shooting_points_are_reachable(mask):
    # 射擊點（roboRIO 最後一段自己收過去）和送給 Nav2 的目標點（後方 0.2 m）都不在 keepout 裡
    for name, p in nav_spec.shooting_points().items():
        assert keepout_mask.is_keepout(mask, p[0], p[1]) is False, name
        g = nav_spec.nav_goal(p)
        assert keepout_mask.is_keepout(mask, g[0], g[1]) is False, name
        # 射擊點離 keepout 至少一格（2 cm）
        assert nav_spec.KEEPOUT_X - p[0] >= mask.res, name


def test_counts(mask):
    i0 = keepout_mask.first_keepout_column(mask, nav_spec.KEEPOUT_X)
    assert mask.count(field_map.OCCUPIED) == (mask.nx - i0) * mask.ny
    assert mask.count(field_map.FREE) == i0 * mask.ny
