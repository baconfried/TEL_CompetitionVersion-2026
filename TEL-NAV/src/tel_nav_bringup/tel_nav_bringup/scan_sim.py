"""合成 LiDAR 掃描和測試路線（純 Python＋numpy，電腦上也能測）：還沒接 LiDAR 時測 AMCL。

fake_scan 節點（ROS）用 Scanner 發 /scan，amcl_test_rio（假的 roboRIO）用 Route、OdomModel 送 /rio/odom 和檢查
/pi/lidar/pose；兩邊用同一個 OdomModel 的預設值，算出來的「真實位姿」才一樣。

Scanner：跟 sllidar_ros2 的 /scan 一樣（見 scan_timing.py）
  - 720 格（0.5°），ROS 角度 −π～π；第 k 格的 ROS 角度 θ ↔ C1 本體角度 a = π − θ，本體角度 0 是一圈的開始，
    這一格在 一圈開始 + a / 2π × 一圈的時間 量到。每一格用它被量到那一刻的車子位姿：車子在動時一圈裡的點會歪，
    跟實車一樣。header.stamp = 一圈開始 + 幾 ms（STAMP_DELAY_SEC），scan_time = 一圈 − 幾 ms。
  - 世界：field_spec 的牆、九宮格板、柱子（跟地圖一樣），加上地圖上沒有的東西（CLUTTER_BOXES：一台對手、幾顆球），
    和車子自己的四個模組（laser_filters 要濾掉）。量測加高斯雜訊、隨機掉點（量不到 = inf，跟 sllidar 一樣）。
OdomModel：roboRIO 的里程計（odom）跟真實位姿（map）的關係，見 class 的說明。
Route：測試路線（起始框 → 射擊點停下來 AIM、SHOOT → 場地裡繞一圈 → 另一個射擊點 AIM、SHOOT）。
"""

import bisect
import math

import numpy as np

from . import field_map, field_spec

# ---------------- 位姿 ----------------


def wrap(a):
    return math.remainder(a, 2 * math.pi)


def compose(a, b):
    """a ∘ b：b 是在 a 座標系裡的位姿。"""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def pose_error(a, b):
    """(xy 距離, |θ 差|)"""
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(wrap(a[2] - b[2]))


# ---------------- 里程計 ----------------
DEFAULT_MAP_FROM_ODOM = (1.2, -0.7, 0.6)  # odom 座標系在 map 裡的位姿（roboRIO 開機後不會重設 odom，跟 map 不一樣）
DEFAULT_ODOM_SCALE = 1.02  # 里程計的位移比真的多 2%（輪子打滑、輪徑誤差）
DEFAULT_START = field_spec.START_POSES['right']


class OdomModel:
    """真實位姿（map）↔ roboRIO 的里程計（odom）。

    odom 座標系在 map 裡的位姿是 map_from_odom；里程計從起點（anchor，map 座標）開始算的位移比真的多 scale − 1。
    陀螺儀當作準的（θ 沒有誤差）。AMCL 要用掃描修正這兩種誤差，加上開賽時起點擺歪（amcl_test_rio 的 --initial-error）。
    """

    def __init__(self, map_from_odom=DEFAULT_MAP_FROM_ODOM, scale=DEFAULT_ODOM_SCALE, anchor=DEFAULT_START):
        self.map_from_odom = tuple(map_from_odom)
        self.scale = scale
        self.anchor_odom = compose(inverse(self.map_from_odom), anchor)

    def odom_from_true(self, pose):
        q = compose(inverse(self.map_from_odom), pose)
        ax, ay, _ = self.anchor_odom
        return (ax + (q[0] - ax) * self.scale, ay + (q[1] - ay) * self.scale, q[2])

    def true_from_odom(self, odom):
        ax, ay, _ = self.anchor_odom
        q = (ax + (odom[0] - ax) / self.scale, ay + (odom[1] - ay) / self.scale, odom[2])
        return compose(self.map_from_odom, q)

    def odom_velocity(self, pose, vel):
        """真實的速度（map 座標 vx, vy, ω）→ 里程計的速度（車身座標，跟 /rio/odom 一樣）。"""
        th = pose[2]
        vx = (math.cos(th) * vel[0] + math.sin(th) * vel[1]) * self.scale
        vy = (-math.sin(th) * vel[0] + math.cos(th) * vel[1]) * self.scale
        return vx, vy, vel[2]


# ---------------- 測試路線 ----------------
SHOOT_CENTER = (field_spec.WORK_AREA_DEPTH - 0.45, field_spec.FIELD_CENTER_Y, 0.0)  # FieldConstants.centerShootingPose
SHOOT_SIDE = (field_spec.WORK_AREA_DEPTH - 0.45, field_spec.FIELD_CENTER_Y + 0.9, 0.0)  # sideShootingPose（左欄）
# ('move', (x, y, θ)) 直線開過去（邊開邊轉）；('hold', 秒, 階段) 停著
DEFAULT_ROUTE = [
    ('hold', 1.0, 'DRIVE'),
    ('move', (1.6, 1.0, 0.4)),
    ('move', SHOOT_CENTER),
    ('hold', 2.0, 'AIM'),
    ('hold', 2.0, 'SHOOT'),
    ('move', (3.2, 3.3, 1.6)),
    ('move', (1.2, 3.0, 3.0)),
    ('move', (0.9, 1.2, -2.0)),
    ('move', (2.8, 0.8, -0.3)),
    ('move', SHOOT_SIDE),
    ('hold', 2.0, 'AIM'),
    ('hold', 2.0, 'SHOOT'),
]
LOOP_STEPS = DEFAULT_ROUTE[5:]  # 從中間射擊點射完之後的那一圈（多跑幾圈時接在後面）
ACCEL_FRACTION = 0.25  # 每一段前後各 1/4 的時間加速、減速


def _progress(u, f=ACCEL_FRACTION):
    """梯形速度的進度：u（0～1 的時間）→ (s, ds/du)。"""
    vhat = 1.0 / (1.0 - f)
    a = vhat / f
    if u <= 0:
        return 0.0, 0.0
    if u >= 1:
        return 1.0, 0.0
    if u < f:
        return 0.5 * a * u * u, a * u
    if u <= 1 - f:
        return 0.5 * vhat * f + vhat * (u - f), vhat
    return 1.0 - 0.5 * a * (1 - u) ** 2, a * (1 - u)


class Route:
    """路線：pose_at(t)、velocity_at(t)（map 座標）、phase_at(t)、moving(t)；t 從路線開始算（秒），之前、之後停在頭尾。

    每一段 move 是直線、梯形速度，車頭角跟著位移的比例轉（最短的方向）；時間取最高速度 vmax、加速度 amax、
    角速度 wmax 都不超過的最短時間。
    """

    def __init__(self, start=DEFAULT_START, steps=DEFAULT_ROUTE, vmax=2.0, amax=3.0, wmax=3.0):
        self.start = tuple(start)
        self.vmax = vmax
        self.segments = []  # (t0, t1, kind, p0, p1, phase)
        t, p = 0.0, self.start
        vhat = 1.0 / (1.0 - ACCEL_FRACTION)
        for step in steps:
            if step[0] == 'hold':
                self.segments.append((t, t + step[1], 'hold', p, p, step[2]))
                t += step[1]
            elif step[0] == 'move':
                q = tuple(step[1])
                d = math.hypot(q[0] - p[0], q[1] - p[1])
                dth = abs(wrap(q[2] - p[2]))
                dur = max(d * vhat / vmax, math.sqrt(d * vhat / (ACCEL_FRACTION * amax)),
                          dth * vhat / wmax, math.sqrt(dth * vhat / (ACCEL_FRACTION * 2 * wmax)), 0.1)
                self.segments.append((t, t + dur, 'move', p, q, 'DRIVE'))
                t += dur
                p = q
            else:
                raise ValueError(f'不認得的路線步驟：{step}')
        self.duration = t
        self.end = p
        self._starts = [s[0] for s in self.segments]

    def _segment(self, t):
        i = bisect.bisect_right(self._starts, t) - 1
        return self.segments[max(0, min(i, len(self.segments) - 1))]

    def pose_at(self, t):
        if t <= 0 or not self.segments:
            return self.start
        if t >= self.duration:
            return self.end
        t0, t1, kind, p, q, _ = self._segment(t)
        if kind == 'hold':
            return p
        s, _ = _progress((t - t0) / (t1 - t0))
        return (p[0] + (q[0] - p[0]) * s, p[1] + (q[1] - p[1]) * s, wrap(p[2] + wrap(q[2] - p[2]) * s))

    def velocity_at(self, t):
        if t <= 0 or t >= self.duration or not self.segments:
            return 0.0, 0.0, 0.0
        t0, t1, kind, p, q, _ = self._segment(t)
        if kind == 'hold':
            return 0.0, 0.0, 0.0
        _, ds = _progress((t - t0) / (t1 - t0))
        k = ds / (t1 - t0)
        return (q[0] - p[0]) * k, (q[1] - p[1]) * k, wrap(q[2] - p[2]) * k

    def phase_at(self, t):
        if t < 0 or not self.segments:
            return 'DRIVE'
        if t >= self.duration:
            return 'DONE'
        return self._segment(t)[5]

    def moving(self, t, min_speed=0.05):
        vx, vy, w = self.velocity_at(t)
        return math.hypot(vx, vy) > min_speed or abs(w) > min_speed


# ---------------- 掃描 ----------------
N_BINS = 720  # sllidar_ros2 的 angle_compensate：C1 一圈約 500 點，放進 720 格（0.5°）
ANGLE_MIN, ANGLE_MAX = -math.pi, math.pi
ANGLE_INCREMENT = (ANGLE_MAX - ANGLE_MIN) / (N_BINS - 1)
RANGE_MIN, RANGE_MAX = 0.05, 12.0
STAMP_DELAY_SEC = 0.003  # header.stamp 比一圈的開始晚多少（上一圈處理、發布的時間）
DEFAULT_NOISE = 0.02  # 距離雜訊 σ（m）：C1 規格書的精度約 ±3 cm
# 地圖上沒有的東西：一台對手（0.5 m 方形）、幾顆球（7 cm）。都不在 DEFAULT_ROUTE 上
CLUTTER_BOXES = [
    (2.05, 1.95, 2.55, 2.45),
    *[(x - 0.035, y - 0.035, x + 0.035, y + 0.035)
      for x, y in ((1.0, 2.0), (3.8, 0.6), (2.0, 3.6), (4.2, 3.4), (0.6, 3.3), (3.6, 2.6))],
]
# 車子自己的四個模組（車身座標，跟 TEL-RIO DriveConstants 一樣在 ±0.1875 m）：LiDAR 在車中心時約 0.2 m 處
MODULE_BOXES = [(sx * 0.1875 - 0.04, sy * 0.1875 - 0.04, sx * 0.1875 + 0.04, sy * 0.1875 + 0.04)
                for sx in (1, -1) for sy in (1, -1)]


def box_segments(boxes):
    segs = []
    for x0, y0, x1, y1 in boxes:
        segs += [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]
    return segs


def ray_distances(ox, oy, dx, dy, segments):
    """每條射線（起點 ox, oy，單位方向 dx, dy；numpy 陣列）打到 segments 的最近距離；打不到是 inf。"""
    if not len(segments):
        return np.full(np.shape(ox), np.inf)
    seg = np.asarray(segments, dtype=float)
    px, py = seg[:, 0][None, :], seg[:, 1][None, :]
    ex, ey = (seg[:, 2] - seg[:, 0])[None, :], (seg[:, 3] - seg[:, 1])[None, :]
    ox, oy, dx, dy = (np.asarray(v, dtype=float)[:, None] for v in (ox, oy, dx, dy))
    denom = dx * ey - dy * ex
    wx, wy = px - ox, py - oy
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (wx * ey - wy * ex) / denom
        u = (wx * dy - wy * dx) / denom
    ok = (np.abs(denom) > 1e-12) & (t > 1e-9) & (u >= 0.0) & (u <= 1.0)
    return np.where(ok, t, np.inf).min(axis=1)


class Scanner:
    """合成一圈掃描。mount = base_link → laser (x, y, yaw)；inverted 跟 sllidar 的參數一樣（倒過來裝）。"""

    def __init__(self, mount=(0.0, 0.0, 0.0), world_segments=None, clutter=True, modules=True, noise=DEFAULT_NOISE,
                 dropout=0.02, inverted=False, seed=0, n_bins=N_BINS):
        """clutter：True = CLUTTER_BOXES（一台對手、6 顆球）、False = 沒有、或自己給的長方形 [(x0, y0, x1, y1)]
        （第 5 部分：會動的對手用 scan() 的 dynamic，這裡只放球）。"""
        self.mount = tuple(mount)
        segs = list(field_map.obstacle_segments() if world_segments is None else world_segments)
        if clutter is True:
            segs += box_segments(CLUTTER_BOXES)
        elif clutter:
            segs += box_segments(clutter)
        self.world = segs
        self.modules = box_segments(MODULE_BOXES) if modules else []
        self.noise, self.dropout, self.inverted = noise, dropout, inverted
        self.rng = np.random.default_rng(seed)
        self.n = n_bins
        self.increment = (ANGLE_MAX - ANGLE_MIN) / (n_bins - 1)
        self.angles = ANGLE_MIN + self.increment * np.arange(n_bins)  # laser 座標系裡的角度（ROS）
        # C1 本體角度（順時針、0 是一圈的開始，0～2π）：沒倒過來 a = π − θ；倒過來（inverted）a = θ + π。
        # θ = +π 那格（沒倒過來）是一圈最早量到的，θ = −π 那格最晚（同一個方向，差一圈）
        device = (self.angles + math.pi) if inverted else (math.pi - self.angles)
        self.fraction = np.clip(device / (2 * math.pi), 0.0, 1.0)  # 第 k 格在一圈裡的時間比例

    def scan(self, pose_at, rev_start, period, substeps=24, dynamic=None):
        """pose_at(t) → 真實位姿（map）；回傳 ranges（numpy，量不到是 inf）。

        一圈分 substeps 段取位姿再內插（每一格都叫 pose_at 太慢）。dynamic(t) → 那一刻會動的東西的線段（第 5 部分的
        對手，opponent_sim.py）：每一段的光束用那一段中間的時間的線段，對手在動時一圈裡的點會歪，跟實車一樣。
        """
        ts = rev_start + period * np.linspace(0.0, 1.0, substeps + 1)
        poses = [compose(pose_at(float(t)), self.mount) for t in ts]
        lx = np.interp(self.fraction, np.linspace(0, 1, substeps + 1), [p[0] for p in poses])
        ly = np.interp(self.fraction, np.linspace(0, 1, substeps + 1), [p[1] for p in poses])
        lth = np.interp(self.fraction, np.linspace(0, 1, substeps + 1), np.unwrap([p[2] for p in poses]))
        phi = lth + self.angles
        r = ray_distances(lx, ly, np.cos(phi), np.sin(phi), self.world)
        if dynamic is not None:
            group = np.minimum((self.fraction * substeps).astype(int), substeps - 1)
            for g in range(substeps):
                segs = dynamic(rev_start + period * (g + 0.5) / substeps)
                idx = np.nonzero(group == g)[0]
                if len(segs) and len(idx):
                    r[idx] = np.minimum(r[idx], ray_distances(lx[idx], ly[idx], np.cos(phi[idx]), np.sin(phi[idx]), segs))
        if self.modules:
            # 模組跟著車子動：在車身座標裡算（射線起點、方向都固定）
            mx, my, myaw = self.mount
            rm = ray_distances(np.full(self.n, mx), np.full(self.n, my),
                               np.cos(myaw + self.angles), np.sin(myaw + self.angles), self.modules)
            r = np.minimum(r, rm)
        if self.noise:
            r = r + self.rng.normal(0.0, self.noise, self.n)
        if self.dropout:
            r = np.where(self.rng.random(self.n) < self.dropout, np.inf, r)
        return np.where((r < RANGE_MIN) | (r > RANGE_MAX) | ~np.isfinite(r), np.inf, r)


def scan_points(ranges, mount=(0.0, 0.0, 0.0), angles=None):
    """ranges → 車身座標的點 [(x, y)]（有量到的）。測試用。"""
    angles = ANGLE_MIN + ANGLE_INCREMENT * np.arange(len(ranges)) if angles is None else angles
    ok = np.isfinite(ranges)
    r, a = np.asarray(ranges)[ok], np.asarray(angles)[ok] + mount[2]
    return list(zip(mount[0] + r * np.cos(a), mount[1] + r * np.sin(a)))
