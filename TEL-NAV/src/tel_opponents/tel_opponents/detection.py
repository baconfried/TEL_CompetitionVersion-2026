"""對手偵測：一圈掃描 → 對手的中心（純 Python＋numpy，電腦上也能測；opponent_tracker 節點、sim.py 用）。

步驟（計畫書 TEL-PI/plan.md「對手偵測與避障」，參數在 opponent_spec.py）：
  1. 量得到的點換成 map 座標。每一點用它被量到那一刻的 LiDAR 位姿（deskew）：一圈 0.1 s，車子 3 rad/s 轉的時候
     一圈的頭尾差 0.3 rad，3 m 外差將近 1 m。每一格的時間見 bin_time_offsets，位姿由節點查幾個時間的 TF 內插。
  2. 扣掉車子自己（車框外 SELF_MARGIN 內）、地圖上的東西（MAP_MARGIN 內，map_points 的長方形）、ROI 外的點。
  3. 分段：掃描順序上相鄰、距離 ≤ SEGMENT_LINK、中間沒有看穿到別的東西（例如兩顆球中間看得到後面的牆就不連）的點是
     同一段；中間只隔著死角的格子時 ≤ BRIDGE_LINK 也算。被前面的東西
     （球）切成兩半的同一面，中間只隔著比兩邊都近的段時，兩半 ≤ BRIDGE_LINK 也接起來（occlusion_links；球不併進來）。
  4. 合併：段跟段最近的兩點 ≤ MERGE_DISTANCE 就合併（每次合併最近的一對），合併後最遠的兩點不能超過 MAX_DIAMETER。
     小段（< BIG_PART）跟有大段的群合併要更近（ATTACH_DISTANCE）：對手旁邊的球不會被併進來把中心拉偏。
  5. 裡面有一段 ≥ BIG_PART（至少 MIN_POINTS 點）的是對手（opponent；一邊在死角裡、只露出一部分也算）；都是小段、但
     最遠的兩點 ≥ MIN_DIAMETER 的是「不確定」（ambiguous：兩三顆球、或只看得到輪子的對手；追蹤時要看到它在動才送）。
     其他是小東西（球）。全部的點都在地圖上的東西 WALL_BAND 內的群是牆的雜訊（定位有誤差時偏出來的），當成小東西。
  6. 估中心（estimate_center）：沿視線，最近的那一面再往後推「看到的橫向寬度的一半」（限制在半寬～半對角線）。
     群的一邊（掃描順序的頭或尾）貼著死角（BlindSectors：車子自己的模組長期擋住的方向）或被更近的東西擋住時，那一邊
     看到的寬度不算數：橫向至少補到一個車寬（只有一邊被擋住時）。LiDAR 在車子中間時死角約佔一圈的 15–20%，對手常常
     一半在死角裡（11/11 模擬：這種時候中心誤差 10% 超過 20 cm，補了之後見 sim.py 的結果）。

另外給 Nav2 用的「去掉球的掃描」（launch 參數 avoid_balls:=false 時 opponent_tracker 發 /scan_no_balls）：跟
scan_obstacles 一樣把車子自己、地圖上的點換成 NaN，再把小東西的點也換成 NaN（ball_free_ranges）。
"""

import math
from dataclasses import dataclass, field

import numpy as np

from tel_nav_bringup import map_points, nav_spec

from . import opponent_spec as spec


@dataclass
class DetectParams:
    map_margin: float = spec.MAP_MARGIN
    wall_band: float = spec.WALL_BAND
    self_margin: float = spec.SELF_MARGIN
    roi: tuple = spec.ROI
    segment_link: float = spec.SEGMENT_LINK
    bridge_link: float = spec.BRIDGE_LINK
    merge_distance: float = spec.MERGE_DISTANCE
    attach_distance: float = spec.ATTACH_DISTANCE
    max_diameter: float = spec.MAX_DIAMETER
    min_diameter: float = spec.MIN_DIAMETER
    min_points: int = spec.MIN_POINTS
    big_part: float = spec.BIG_PART
    half_width: float = spec.OPPONENT_HALF_WIDTH
    half_diagonal: float = spec.OPPONENT_HALF_DIAGONAL
    near_percentile: float = spec.NEAR_PERCENTILE
    wall_margin: float = spec.CENTER_WALL_MARGIN


@dataclass
class Cluster:
    idx: np.ndarray          # 掃描的第幾格
    xs: np.ndarray           # map 座標
    ys: np.ndarray
    diameter: float          # 最遠的兩點
    opponent: bool           # 確定是對手（有一段 ≥ big_part）
    ambiguous: bool = False  # 夠大、但都是小段（兩三顆球、或只看得到輪子的對手）
    longest_part: float = 0.0  # 合併前最長的一段（最遠的兩點）
    center: tuple = None     # 對手（或不確定的）的中心（map）；小東西是 None
    viewpoint: tuple = None  # 量到這群時 LiDAR 的平均位置（map）

    @property
    def centroid(self):
        """點的重心（不往後推；車子在動時比較不會跟著視線轉，追蹤判斷「不確定」的群在不在動用）。"""
        return float(self.xs.mean()), float(self.ys.mean())


@dataclass
class ScanFrame:
    """一圈掃描的偵測結果。mask 都是每一格一個 bool。"""
    ranges: np.ndarray
    angles: np.ndarray       # laser 座標系的角度
    valid: np.ndarray        # 量得到（有限、在 range_min～range_max）
    self_mask: np.ndarray    # 車子自己
    map_mask: np.ndarray     # 地圖上的東西
    roi_mask: np.ndarray     # 剩下的、在 ROI 裡的（分群用的點）
    px: np.ndarray           # 每一格的 map 座標（量不到的是 NaN）
    py: np.ndarray
    lx: np.ndarray           # 每一格量到時 LiDAR 的位姿（map）
    ly: np.ndarray
    lyaw: np.ndarray
    clusters: list = field(default_factory=list)

    @property
    def opponents(self):
        return [c for c in self.clusters if c.opponent]

    @property
    def ambiguous(self):
        return [c for c in self.clusters if c.ambiguous]

    @property
    def small(self):
        return [c for c in self.clusters if not c.opponent and not c.ambiguous]


def bin_time_offsets(n, angle_min, increment, period, inverted=False):
    """每一格比時間戳（一圈中間）晚多少秒。

    sllidar 的 /scan：ROS 角度 θ = π − C1 本體角度，本體 0° 是一圈的開始，所以 θ = +π 那格最早、−π 最晚
    （tel_nav_bringup/scan_timing.py），第 k 格在 一圈開始 + (π − θ)/2π × 一圈 量到；scan_stamp 把時間戳改成一圈中間，
    所以 偏移 = −θ / 2π × 一圈。倒過來裝（inverted）時本體角度 = θ + π，偏移 = +θ / 2π × 一圈。
    """
    theta = angle_min + increment * np.arange(n)
    s = -1.0 if inverted else 1.0
    return -s * theta / (2.0 * math.pi) * period


def interpolate_poses(sample_offsets, sample_poses, offsets):
    """幾個時間的位姿 [(x, y, yaw)] → 每個 offsets 的位姿（線性內插，yaw 先展開；超出範圍用頭尾的值）。
    回傳 (xs, ys, yaws) numpy 陣列。"""
    t = np.asarray(sample_offsets, dtype=float)
    p = np.asarray(sample_poses, dtype=float).reshape(-1, 3)
    order = np.argsort(t)
    t, p = t[order], p[order]
    yaw = np.unwrap(p[:, 2])
    return np.interp(offsets, t, p[:, 0]), np.interp(offsets, t, p[:, 1]), np.interp(offsets, t, yaw)


def _per_bin(laser_pose, n):
    """laser_pose：(x, y, yaw) 三個數（整圈同一個位姿）或三個長度 n 的陣列（每一格自己的）。"""
    lx, ly, lyaw = (np.broadcast_to(np.asarray(v, dtype=float), (n,)) for v in laser_pose)
    return lx, ly, lyaw


def segment_starts(px, py, link, bridged=None, bridge_link=None, see_through=None):
    """照掃描順序排好的點 → 每一段開始的位置（第一段從 0）。相鄰兩點距離 > link、或 see_through[i]（第 i、i+1 點中間
    看得到別的東西）就斷開；bridged[i]（中間只隔著死角）時距離 > bridge_link 才斷開。"""
    if len(px) == 0:
        return np.zeros(0, dtype=int)
    d = np.hypot(np.diff(px), np.diff(py))
    gap = d > link
    if see_through is not None:
        gap |= np.asarray(see_through, dtype=bool)
    if bridged is not None and bridge_link is not None:
        gap &= ~(np.asarray(bridged, dtype=bool) & (d <= bridge_link))
    return np.concatenate(([0], np.nonzero(gap)[0] + 1))


def occlusion_links(idx, ranges, starts, dead, roi_mask, px, py, bridge_link, closer=0.10, look=4):
    """被前面的東西切成兩半的同一面：段 a、b（掃描順序，中間隔著 1～look−1 段）中間的段都比 a 的尾、b 的頭近 closer
    以上，中間其他的格子都是死角或量不到，a 的尾到 b 的頭 ≤ bridge_link → (a, b)。回傳 [(a, b)]。"""
    k = len(starts)
    if k < 3:
        return []
    ends = np.append(starts[1:], len(idx)) - 1
    rmax = [float(ranges[idx[starts[m]:ends[m] + 1]].max()) for m in range(k)]
    other = np.cumsum(~dead & ~roi_mask)  # 不是死角、也不是分群用的點（看得到牆、地圖上的東西）
    links = []
    for a in range(k - 2):
        ia = idx[ends[a]]
        for b in range(a + 2, min(k, a + look + 1)):
            ib = idx[starts[b]]
            front = min(ranges[ia], ranges[ib]) - closer
            if any(rmax[m] >= front for m in range(a + 1, b)):
                continue
            if ib < ia or other[ib - 1] - other[ia] != 0:
                continue
            if math.hypot(px[ib] - px[ia], py[ib] - py[ia]) <= bridge_link:
                links.append((a, b))
                break
    return links


def merge_segments(px, py, starts, merge_distance, max_diameter, big_part=math.inf, attach_distance=None, links=()):
    """段 → 合併後的群（每一群是一串點的位置）。links（被擋住切開的同一面，occlusion_links）先合併、當成一段；之後每次
    合併最近的一對（最近的兩點 ≤ merge_distance），合併後最遠的兩點不能超過 max_diameter。一邊有大段（≥ big_part）、
    另一邊都是小段時，要 ≤ attach_distance（None = 跟 merge_distance 一樣）。
    回傳 ([點的位置陣列], [最遠的兩點], [合併前最長的一段])。"""
    m = len(px)
    if m == 0:
        return [], [], []
    d = np.hypot(px[:, None] - px[None, :], py[:, None] - py[None, :])
    cmin = np.minimum.reduceat(np.minimum.reduceat(d, starts, axis=0), starts, axis=1)
    cmax = np.maximum.reduceat(np.maximum.reduceat(d, starts, axis=0), starts, axis=1)
    k = len(starts)
    ends = np.append(starts[1:], m)
    members = [list(range(s, e)) for s, e in zip(starts, ends)]
    longest = np.diag(cmax).copy()  # 每一群裡最長的一段（合併前）
    alive = np.ones(k, dtype=bool)

    def join(a, b, new_diam):
        cmin[a, :] = cmin[:, a] = np.minimum(cmin[a, :], cmin[b, :])
        cmax[a, :] = cmax[:, a] = np.maximum(cmax[a, :], cmax[b, :])
        cmin[a, a], cmax[a, a] = 0.0, new_diam
        alive[b] = False
        longest[a] = max(longest[a], longest[b])
        members[a] += members[b]
        members[b] = []

    owner = list(range(k))  # 被併掉的段 → 併到哪一段
    for a, b in links:
        while owner[a] != a:
            a = owner[a]
        while owner[b] != b:
            b = owner[b]
        if a > b:
            a, b = b, a
        if a != b and alive[a] and alive[b]:
            new_diam = max(cmax[a, a], cmax[b, b], cmax[a, b])
            if new_diam <= max_diameter:
                join(a, b, new_diam)
                owner[b] = a
                longest[a] = new_diam  # 被切開的同一面：整面算一段
    while alive.sum() > 1:
        diam = np.diag(cmax)
        merged_diam = np.maximum(np.maximum(diam[:, None], diam[None, :]), cmax)
        big = longest >= big_part
        limit = np.where(big[:, None] == big[None, :], merge_distance,
                         merge_distance if attach_distance is None else attach_distance)
        ok = (cmin <= limit) & (merged_diam <= max_diameter) & alive[:, None] & alive[None, :]
        np.fill_diagonal(ok, False)
        if not ok.any():
            break
        a, b = np.unravel_index(np.argmin(np.where(ok, cmin, np.inf)), cmin.shape)
        join(a, b, merged_diam[a, b])
    keep = [i for i in range(k) if alive[i]]
    return ([np.array(sorted(members[i])) for i in keep], [float(cmax[i, i]) for i in keep],
            [float(longest[i]) for i in keep])


def estimate_center(xs, ys, viewpoint, params=None, occluded_low=False, occluded_high=False):
    """看得到的點（map）＋ LiDAR 的位置 → 對手的中心。

    u = 從 LiDAR 指向點的重心的方向（視線），v = 垂直的方向。中心 = 橫向在「看到的範圍的正中間」，沿視線在「最近的
    那一面（深度的第 near_percentile 百分位）再往後 L/2」，L = 看到的橫向寬度，往後推的距離限制在 [半寬, 半對角線]。
    正方形不管轉幾度，看到的寬度的一半都剛好等於最近那一點到中心的深度（正面 L = 寬、斜 45° L = 對角線）。
    被擋住一部分（L 變小）時用半寬；只看得到輪子時一樣準。比計畫書的「重心往後推半個車寬」準（合成掃描，0.5 m 方形
    中位數 3.7 → 1.7 cm；只有四個輪子 18 → 3 cm；0.6 × 0.45 m 長方形 4.2 → 3.6 cm）。
    occluded_low／occluded_high：橫向（逆時針為正）小的那一邊／大的那一邊被擋住（死角或更近的東西）。只有一邊被擋住時，
    那一邊往外補到看到的寬度至少 2 × 半寬。
    """
    p = params or DetectParams()
    vx, vy = viewpoint
    dx, dy = np.asarray(xs) - vx, np.asarray(ys) - vy
    mx, my = dx.mean(), dy.mean()
    norm = math.hypot(mx, my)
    if norm < 1e-6:
        return float(vx + mx), float(vy + my)
    ux, uy = mx / norm, my / norm
    depth = dx * ux + dy * uy
    lateral = -dx * uy + dy * ux
    lo, hi = float(lateral.min()), float(lateral.max())
    if occluded_low and not occluded_high:
        lo = min(lo, hi - 2.0 * p.half_width)
    elif occluded_high and not occluded_low:
        hi = max(hi, lo + 2.0 * p.half_width)
    width = hi - lo
    mid = (hi + lo) / 2.0
    near = float(np.percentile(depth, p.near_percentile))
    push = min(max(width / 2.0, p.half_width), p.half_diagonal)
    along = near + push
    return float(vx + ux * along - uy * mid), float(vy + uy * along + ux * mid)


def detect(ranges, angle_min, increment, laser_pose, laser_in_base, boxes, params=None, range_min=0.0, range_max=0.0,
           blind=None):
    """一圈掃描 → ScanFrame（對手、小東西、每一點是什麼）。

    laser_pose：laser 在 map 的位姿，(x, y, yaw) 或每一格自己的 (xs, ys, yaws)（deskew）；laser_in_base：laser 在
    base_link 的 (x, y, yaw)；boxes：地圖上的長方形（map_points.box_array()）。range_max ≤ 0 = 不看上限。
    blind：每一格是不是死角（BlindSectors.blind；None = 只看這一圈的車子自己的點）。
    """
    p = params or DetectParams()
    r = np.asarray(ranges, dtype=float)
    n = len(r)
    theta = angle_min + increment * np.arange(n)
    lx, ly, lyaw = _per_bin(laser_pose, n)
    with np.errstate(invalid='ignore'):
        valid = np.isfinite(r) & (r >= range_min)
        if range_max > 0:
            valid &= r <= range_max
    rv = np.where(valid, r, np.nan)
    # 車子自己（base_link 座標）
    bx, by, byaw = laser_in_base
    sx = bx + rv * np.cos(byaw + theta)
    sy = by + rv * np.sin(byaw + theta)
    half_l = nav_spec.HALF_FRAME_LENGTH + p.self_margin
    half_w = nav_spec.HALF_FRAME_WIDTH + p.self_margin
    with np.errstate(invalid='ignore'):
        self_mask = valid & (np.abs(sx) <= half_l) & (np.abs(sy) <= half_w)
    # map 座標
    px = lx + rv * np.cos(lyaw + theta)
    py = ly + rv * np.sin(lyaw + theta)
    map_mask = np.zeros(n, dtype=bool)
    rest = valid & ~self_mask
    if rest.any():
        map_mask[rest] = map_points.distance_to_boxes(px[rest], py[rest], boxes) <= p.map_margin
    x0, y0, x1, y1 = p.roi
    with np.errstate(invalid='ignore'):
        roi_mask = rest & ~map_mask & (px >= x0) & (px <= x1) & (py >= y0) & (py <= y1)
    frame = ScanFrame(r, theta, valid, self_mask, map_mask, roi_mask, px, py, lx, ly, lyaw)

    idx = np.nonzero(roi_mask)[0]
    if len(idx) == 0:
        return frame
    kx, ky = px[idx], py[idx]
    # 死角：車子自己的點、長期量不到的格子（BlindSectors）。偶爾掉的點（量不到）不算：不然輪子跟旁邊的球會連成一段
    blind_bins = self_mask if blind is None else (np.asarray(blind, dtype=bool) | self_mask)
    dead = ~valid | blind_bins
    # 相鄰兩點中間的格子：都是死角 → bridged；有看到別的東西（量得到、不是死角、不是分群用的點）→ see_through
    not_blind = np.cumsum(~blind_bins & ~roi_mask)
    bridged = (not_blind[idx[1:] - 1] - not_blind[idx[:-1]] == 0) & (np.diff(idx) > 1)
    seen = np.cumsum(valid & ~blind_bins & ~roi_mask)
    see_through = seen[idx[1:] - 1] - seen[idx[:-1]] > 0
    starts = segment_starts(kx, ky, p.segment_link, bridged, p.bridge_link, see_through)
    links = occlusion_links(idx, r, starts, dead, roi_mask, px, py, p.bridge_link)
    if len(starts) >= 2:
        # 一圈的頭尾（θ = −π／+π 是同一個方向）：第一段和最後一段相連就接起來
        wrap_seen = int(seen[-1] - seen[idx[-1]]) + (int(seen[idx[0] - 1]) if idx[0] > 0 else 0)
        wrap_open = int(not_blind[-1] - not_blind[idx[-1]]) + (int(not_blind[idx[0] - 1]) if idx[0] > 0 else 0)
        d = math.hypot(kx[0] - kx[-1], ky[0] - ky[-1])
        if wrap_seen == 0 and (d <= p.segment_link or (wrap_open == 0 and d <= p.bridge_link)):
            links.append((0, len(starts) - 1))
    groups, diameters, longest = merge_segments(kx, ky, starts, p.merge_distance, p.max_diameter, p.big_part,
                                                p.attach_distance, links)
    for g, diam, part in zip(groups, diameters, longest):
        gi = idx[g]
        view = (float(lx[gi].mean()), float(ly[gi].mean()))
        # 有一段 ≥ big_part 就是對手（一邊在死角裡、只露出 20 cm 也算）；沒有的話，整群夠大才是「不確定」
        is_opp = part >= p.big_part and len(gi) >= p.min_points
        big_enough = is_opp or (diam >= p.min_diameter and len(gi) >= p.min_points)
        if big_enough and np.max(map_points.distance_to_boxes(px[gi], py[gi], boxes)) < p.wall_band:
            is_opp = big_enough = False  # 整群貼著牆：牆的雜訊
        center = None
        if big_enough:
            occ_lo, occ_hi = edge_occlusion(r, valid, dead, gi, view, px, py)
            cx, cy = estimate_center(px[gi], py[gi], view, p, occ_lo, occ_hi)
            m = p.wall_margin  # 不能推到牆外（ROI 的 x0、y0、y1 是牆；x1 是紅線，不拉）
            center = (max(cx, x0 + m), min(max(cy, y0 + m), y1 - m))
        frame.clusters.append(Cluster(gi, px[gi], py[gi], diam, is_opp, big_enough and not is_opp, part, center, view))
    return frame


def cluster_edges(idx, n):
    """一群的格子（可能跨過 −π／+π）→ (順時針那一端, 逆時針那一端) 的格子。"""
    s = np.sort(np.asarray(idx))
    if len(s) == 1:
        return int(s[0]), int(s[0])
    gaps = np.diff(np.append(s, s[0] + n))
    k = int(np.argmax(gaps))  # 最大的空隙後面是順時針那一端
    return int(s[(k + 1) % len(s)]), int(s[k])


def edge_occlusion(ranges, valid, dead, idx, viewpoint, px, py, look=2, closer=0.05):
    """一群的兩端外面 look 格內，有死角（dead）、量不到、或比這群最近的點還近 closer 以上的光束 → 那一端被擋住。
    回傳 (橫向小的那一邊, 橫向大的那一邊)：掃描角度逆時針增加，順時針那一端是橫向小的那一邊。"""
    n = len(ranges)
    near = float(np.min(np.hypot(px[idx] - viewpoint[0], py[idx] - viewpoint[1])))
    members = set(int(i) for i in idx)
    lo_end, hi_end = cluster_edges(idx, n)

    def blocked(end, step):
        for k in range(1, look + 1):
            j = (end + step * k) % n
            if j in members:
                return False
            if dead[j] or not valid[j]:
                return True
            if ranges[j] < near - closer:
                return True
        return False

    return blocked(lo_end, -1), blocked(hi_end, +1)


class BlindSectors:
    """每一格「長期量不到或是車子自己」的比例（指數平均）→ 死角。車子的模組、線在 laser 座標系裡是固定的，所以死角
    是固定的那幾格；laser_filters 的 ScanShadowsFilter 在物體邊緣弄出的 NaN 會跟著場景跑，不會被當成死角。"""

    def __init__(self, smoothing=0.05, threshold=0.6):
        self.smoothing, self.threshold = smoothing, threshold
        self.rate = None

    def update(self, frame):
        unusable = (~frame.valid | frame.self_mask).astype(float)
        if self.rate is None or len(self.rate) != len(unusable):
            self.rate = unusable.copy()
        else:
            self.rate += self.smoothing * (unusable - self.rate)
        return self.blind

    @property
    def blind(self):
        return None if self.rate is None else self.rate > self.threshold


def ball_free_ranges(frame):
    """給 Nav2 costmap 標記用的 ranges：車子自己、地圖上的點、小東西（球）換成 NaN（跟 scan_obstacles 的 /scan_obstacles
    一樣，只是多去掉球）。「不確定」的（幾顆球靠在一起、或只看得到輪子的對手）留著。量不到的照舊。"""
    out = frame.ranges.copy()
    out[frame.self_mask | frame.map_mask] = math.nan
    for c in frame.small:
        out[c.idx] = math.nan
    return out


def view_through(frame, point, half_width=spec.SEE_THROUGH_HALF_WIDTH, margin=spec.SEE_THROUGH_MARGIN, min_bins=3,
                 clear_fraction=0.8):
    """這圈掃描在 point（map）那個方向看到什麼（tracker 決定看不到的對手留多久）：
      'clear'：point 左右 half_width 內的光束，clear_fraction 以上打到比它遠 margin 的地方（那裡真的沒東西）
      'blind'：那些光束能用的不到 min_bins 條（車子自己的模組、線擋住，或量不到）
      'blocked'：其他（前面有東西擋住、或只看得穿一部分）"""
    mid = len(frame.ranges) // 2
    vx, vy, vyaw = float(frame.lx[mid]), float(frame.ly[mid]), float(frame.lyaw[mid])
    dx, dy = point[0] - vx, point[1] - vy
    d = math.hypot(dx, dy)
    if d < 1e-3:
        return 'blind'
    bearing = math.remainder(math.atan2(dy, dx) - vyaw, 2 * math.pi)
    half = math.atan2(half_width, d)
    diff = np.abs(np.remainder(frame.angles - bearing + math.pi, 2 * math.pi) - math.pi)
    sel = (diff <= half) & frame.valid & ~frame.self_mask
    if sel.sum() < min_bins:
        return 'blind'
    far = frame.ranges[sel] > d + margin
    return 'clear' if far.mean() >= clear_fraction else 'blocked'
