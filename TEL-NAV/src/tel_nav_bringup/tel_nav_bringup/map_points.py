"""扣掉地圖上的點（純 Python＋numpy，電腦上也能測）：scan_obstacles 節點用，Nav2 costmap 的 obstacle_layer 只拿剩下的點
標記障礙物（第 4 部分 11/10）。

為什麼：obstacle_layer 把 LiDAR 掃到的牆也標成 LETHAL，牆的雜訊（＋AMCL 幾 cm 的誤差）最深伸進場地 9 cm，起始框的車中心
（離牆 0.30 m）離 LETHAL 只剩 23–27 cm，比 footprint 的內切圓 25 cm 小時 Theta* 說起點是障礙物、規劃失敗。牆、九宮格板、
柱子本來就由 static_layer（field.pgm）畫，LiDAR 不用再標一次；扣掉之後只剩地圖上沒有的東西（對手、球）。
清除（raytrace）照用整份 /scan_filtered（nav2.yaml 的 scan_clear）。

地圖上的東西用 field_map.obstacle_boxes()（都是跟座標軸平行的長方形），算點到長方形的距離，不用格子。
第 5 部分對手偵測的第 1 步（「扣掉地圖上 10 cm 內的點」）是同一件事，可以直接用這裡的函式。

另外 remove_self_points：車框外 SELF_MARGIN 內的點（車子自己的雜訊）也扣掉（11/11，原因見 SELF_MARGIN）。
"""

import math

import numpy as np

from . import field_map, nav_spec

DEFAULT_MARGIN = 0.10  # ★ 離地圖上的東西這麼近的點當成地圖的一部分（m）


def box_array(boxes=None):
    """[(x0, y0, x1, y1)] → numpy (n, 4)；預設是 field_map.obstacle_boxes()。"""
    if boxes is None:
        boxes = [b for _, b in field_map.obstacle_boxes()]
    return np.asarray(boxes, dtype=float).reshape(-1, 4)


def distance_to_boxes(xs, ys, boxes):
    """每個點到最近的長方形的距離（在長方形裡面是 0）。xs、ys：numpy 陣列。"""
    xs = np.asarray(xs, dtype=float)[:, None]
    ys = np.asarray(ys, dtype=float)[:, None]
    b = np.asarray(boxes, dtype=float)
    if len(b) == 0:
        return np.full(xs.shape[0], np.inf)
    dx = np.maximum(np.maximum(b[None, :, 0] - xs, 0.0), xs - b[None, :, 2])
    dy = np.maximum(np.maximum(b[None, :, 1] - ys, 0.0), ys - b[None, :, 3])
    return np.hypot(dx, dy).min(axis=1)


def remove_map_points(ranges, angle_min, angle_increment, laser_pose, boxes, margin=DEFAULT_MARGIN, range_min=0.0):
    """LaserScan 的 ranges（laser 座標系）→ 新的 ranges：離地圖上的東西 margin 內的點換成 NaN（obstacle_layer 不標記）。
    laser_pose = laser 在 map 的 (x, y, yaw)。量不到的（inf、NaN、< range_min）照舊。回傳 (新的 ranges（numpy）, 扣掉幾點)。"""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r)) + laser_pose[2]
    ok = np.isfinite(r) & (r >= range_min)
    xs = laser_pose[0] + r[ok] * np.cos(a[ok])
    ys = laser_pose[1] + r[ok] * np.sin(a[ok])
    near = distance_to_boxes(xs, ys, boxes) <= margin
    out = r.copy()
    idx = np.nonzero(ok)[0][near]
    out[idx] = math.nan
    return out, int(near.sum())


# ★ 車框外這麼近的點也當成車子自己（m）。11/11 nav2_test.sh：合成掃描的模組（±0.1875 ± 0.04）加 2 cm 雜訊，
# 1–2% 的點落在 laser_filters 的車框濾波（±0.26）外面一點點（離車中心 0.31–0.34 m），scan_obstacles 照樣送去標記 →
# LETHAL 貼著 footprint 的邊；那個方向的光束都是模組（被濾掉，NaN），清除的 raytrace 永遠掃不到，車子停著或慢慢開時
# 一直留著 → MPPI 判定 footprint 撞到（Optimizer fail）、爬行 5 s 被 progress_checker 判定卡住，或 Theta* 說起點是
# 障礙物。實車要用真的 LiDAR 錄一圈看車子自己的點（線、保險桿）離車框多遠再調。
SELF_MARGIN = 0.06


def self_box_half(margin=SELF_MARGIN):
    """車子自己的範圍（base_link 的正方形，半邊長）：車框半長、半寬＋margin。"""
    return nav_spec.HALF_FRAME_LENGTH + margin, nav_spec.HALF_FRAME_WIDTH + margin


def remove_self_points(ranges, angle_min, angle_increment, laser_in_base, half, range_min=0.0):
    """LaserScan 的 ranges → 新的 ranges：base_link 的 |x| ≤ half[0] 且 |y| ≤ half[1] 的點（車子自己）換成 NaN。
    laser_in_base = laser 在 base_link 的 (x, y, yaw)。量不到的（inf、NaN、< range_min；laser_filters 濾掉的點有的是 0）照舊。
    回傳 (新的 ranges（numpy）, 扣掉幾點)。"""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r)) + laser_in_base[2]
    ok = np.isfinite(r) & (r >= range_min)
    xs = laser_in_base[0] + r[ok] * np.cos(a[ok])
    ys = laser_in_base[1] + r[ok] * np.sin(a[ok])
    inside = (np.abs(xs) <= half[0]) & (np.abs(ys) <= half[1])
    out = r.copy()
    out[np.nonzero(ok)[0][inside]] = math.nan
    return out, int(inside.sum())
