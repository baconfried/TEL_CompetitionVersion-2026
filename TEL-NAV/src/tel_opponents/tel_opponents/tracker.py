"""對手追蹤：每一圈的偵測（中心）→ 有編號的對手、α-β 濾波的位置和速度、在不在動（純 Python，電腦上也能測）。

計畫書 TEL-PI/plan.md「追蹤（pi_filters.py 的 OpponentTracker）」（那個檔案找不到，照計畫書重寫；參數在 opponent_spec.py）：
  - α-β 濾波（等速模型的穩態 Kalman），α、β 由量測雜訊 0.07 m、對手加速度 3 m/s² 和這一步的 dt 算出
    （opponent_spec.alpha_beta_gains）。α-β 的速度送給 roboRIO 預測對手等一下在哪（OpponentGuard 看 0.4 s 後）。
  - 在不在動：最近 1 s 的量測做直線擬合，速度 > 0.35 m/s 變成「在動」，在動時 < 0.18 m/s 才變回「停著」（遲滯）。
    α-β 的速度太吵（停著時約 0.1–0.2 m/s 亂跳），所以不用它判斷。還沒確定是對手的（都是「不確定」的偵測）用點的重心
    擬合：往後推的中心會跟著我們的視線轉，車子在動時一群球看起來也在動。
  - 配對：預測位置跟偵測最近的先配（GATE 內）；配不到的偵測開新的對手，連續 CONFIRM_HITS 圈都看到才送出去（擋掉偶爾
    一圈的假目標）。「不確定」的偵測（detection 的 ambiguous：都是小段，可能是兩三顆球、或只看得到輪子的對手）要等
    直線擬合判斷成「在動」才送（球不會自己動）；送過一次之後停下來也照樣送。
  - 看不到時用預測位置繼續送：那個方向看得穿（光束打到更遠的地方）LOST_VISIBLE_SEC 就刪，被擋住 LOST_OCCLUDED_SEC、
    在死角（自己的模組擋住）LOST_BLIND_SEC 才刪。預測最多往前推 MAX_COAST_EXTRAPOLATION 秒（之後停在那裡）；看不到的
    時候配對範圍每秒加大 GATE_GROWTH（從死角出來時離預測很遠也認得）。
  - 編號：確認時才給，從 1 開始，reset() 重來（換半場、新的一場）。

update() 的時間 t 是這一圈掃描的時間戳（秒，任何時間基準都可以，只要一直往前）。
"""

import math
from collections import deque
from dataclasses import dataclass

from . import opponent_spec as spec

MAX_COAST_EXTRAPOLATION = 0.5  # 看不到時預測最多往前推幾秒
MIN_DT, MAX_DT = 0.02, 0.5     # α-β 增益用的 dt 範圍（掉了幾圈時 dt 會變大）


@dataclass
class TrackParams:
    sigma_meas: float = spec.SIGMA_MEAS
    sigma_accel: float = spec.SIGMA_ACCEL
    gate: float = spec.GATE
    gate_growth: float = spec.GATE_GROWTH
    ambiguous_gate: float = spec.AMBIGUOUS_GATE
    ambiguous_gate_speed: float = spec.AMBIGUOUS_GATE_SPEED
    confirm_hits: int = spec.CONFIRM_HITS
    tentative_lost_sec: float = spec.TENTATIVE_LOST_SEC
    lost_visible_sec: float = spec.LOST_VISIBLE_SEC
    lost_occluded_sec: float = spec.LOST_OCCLUDED_SEC
    lost_blind_sec: float = spec.LOST_BLIND_SEC
    duplicate_distance: float = spec.MERGE_DISTANCE
    replace_missing_sec: float = spec.REPLACE_MISSING_SEC
    max_opponents: int = spec.MAX_OPPONENTS
    moving_window: float = spec.MOVING_WINDOW
    moving_on: float = spec.MOVING_ON
    moving_off: float = spec.MOVING_OFF
    min_fit_span: float = spec.MIN_FIT_SPAN
    min_fit_points: int = spec.MIN_FIT_POINTS
    # 送出去的中心限制在這個範圍 (x0, y0, x1, y1)：ROI 的牆往內 CENTER_WALL_MARGIN（預測、看不到時不會跑到牆外）
    bounds: tuple = (spec.ROI[0] + spec.CENTER_WALL_MARGIN, spec.ROI[1] + spec.CENTER_WALL_MARGIN, spec.ROI[2],
                     spec.ROI[3] - spec.CENTER_WALL_MARGIN)


class Track:
    def __init__(self, t, x, y, solid=True):
        self.id = 0             # 確認時才給
        self.solid_hits = 1 if solid else 0  # 幾圈是「確定是對手」的偵測（不是不確定的）
        self.x, self.y = x, y   # α-β 的位置（時間 self.t）
        self.vx = self.vy = 0.0
        self.t = t
        self.last_seen = t
        self.first_seen = t
        self.hits = 1
        self.confirmed = False
        self.moving = False
        self.fit_speed = None   # 最近一次直線擬合的速度（m/s）；量測不夠時 None
        self.history = deque([(t, x, y, x, y)])  # (t, 中心 x, y, 點的重心 x, y)
        self.replaced = False   # 被新確認的對手取代（update 最後拿掉）

    def predict(self, t):
        dt = min(max(t - self.t, 0.0), MAX_COAST_EXTRAPOLATION)
        return self.x + self.vx * dt, self.y + self.vy * dt

    def output(self, t):
        """(id, x, y, vx, vy, moving)：/tel/opponents 的一台。看不到超過 MAX_COAST_EXTRAPOLATION 時位置停在那裡，
        速度送 0（不然 roboRIO 用速度預測的位置會一直往前跑）。"""
        x, y = self.predict(t)
        if t - self.t > MAX_COAST_EXTRAPOLATION:
            return (self.id, x, y, 0.0, 0.0, 1 if self.moving else 0)
        return (self.id, x, y, self.vx, self.vy, 1 if self.moving else 0)


def fit_speed(history, t, window, min_span, min_points, centroid=False):
    """最近 window 秒的量測 [(t, x, y, 重心 x, 重心 y)] 做直線擬合（最小平方）→ 速度（m/s）；不夠判斷時 None。
    centroid：用點的重心（不確定的群）。"""
    pts = [(h[0], h[3], h[4]) if centroid else h[:3] for h in history if h[0] >= t - window]
    if len(pts) < min_points or pts[-1][0] - pts[0][0] < min_span:
        return None
    n = len(pts)
    tm = sum(p[0] for p in pts) / n
    xm = sum(p[1] for p in pts) / n
    ym = sum(p[2] for p in pts) / n
    stt = sum((p[0] - tm) ** 2 for p in pts)
    if stt <= 0:
        return None
    bx = sum((p[0] - tm) * (p[1] - xm) for p in pts) / stt
    by = sum((p[0] - tm) * (p[2] - ym) for p in pts) / stt
    return math.hypot(bx, by)


class OpponentTracker:

    def __init__(self, params=None):
        self.p = params or TrackParams()
        self.tracks = []
        self.next_id = 1
        self.last_t = None
        self.stats = {'confirmed': 0, 'dropped_clear': 0, 'dropped_blocked': 0, 'dropped_blind': 0,
                      'dropped_tentative': 0, 'duplicates': 0}

    def reset(self):
        self.tracks = []
        self.next_id = 1
        self.last_t = None

    def update(self, t, detections, view=None, robot_xy=None):
        """t：這圈的時間；detections：[(x, y)] 或 [(x, y, 不確定)] 對手的中心（map）；view(point) → 'clear'／'blocked'／
        'blind'（這圈在那個方向看到什麼，detection.view_through；None = 都當作被擋住）；robot_xy：我們的位置（太多台時送近的）。
        偵測可以多給點的重心：(x, y, 不確定, 重心 x, 重心 y)（判斷不確定的群在不在動用）。
        回傳要送的對手 [(id, x, y, vx, vy, moving)]（時間 t）。"""
        detections = [(d[0], d[1], bool(d[2]) if len(d) > 2 else False, *(d[3:5] if len(d) > 4 else d[:2]))
                      for d in detections]
        if self.last_t is not None and t <= self.last_t:
            return self.outputs(self.last_t, robot_xy)  # 時間倒退（重複的掃描）：不更新
        self.last_t = t
        p = self.p

        # 配對：預測位置跟偵測最近的先配
        pairs = []
        for i, tr in enumerate(self.tracks):
            px, py = tr.predict(t)
            gate = p.gate + p.gate_growth * max(0.0, t - tr.last_seen - 0.15)
            solid = tr.solid_hits >= p.confirm_hits
            amb_gate = min(gate, p.ambiguous_gate + p.ambiguous_gate_speed * math.hypot(tr.vx, tr.vy))
            for j, (zx, zy, amb, _, _) in enumerate(detections):
                d = math.hypot(zx - px, zy - py)
                if d <= (amb_gate if solid and amb else gate):
                    pairs.append((d, i, j))
        pairs.sort()
        used_t, used_d = set(), set()
        for _, i, j in pairs:
            if i in used_t or j in used_d:
                continue
            used_t.add(i)
            used_d.add(j)
            self._correct(self.tracks[i], t, *detections[j])

        # 沒配到的對手：看不到多久、那個方向看不看得穿
        keep = []
        updated = [tr for i, tr in enumerate(self.tracks) if i in used_t]
        for i, tr in enumerate(self.tracks):
            if i in used_t:
                keep.append(tr)
                continue
            missing = t - tr.last_seen
            if not tr.confirmed:
                if missing > p.tentative_lost_sec:
                    self.stats['dropped_tentative'] += 1
                    continue
                keep.append(tr)
                continue
            px, py = tr.predict(t)
            if any(math.hypot(px - u.x, py - u.y) < p.duplicate_distance for u in updated):
                self.stats['duplicates'] += 1  # 同一台被追成兩個：留有看到的那個
                continue
            seen = view(tr.predict(t)) if view is not None else 'blocked'
            limit = {'clear': p.lost_visible_sec, 'blind': p.lost_blind_sec}.get(seen, p.lost_occluded_sec)
            if missing > limit:
                self.stats['dropped_' + seen] = self.stats.get('dropped_' + seen, 0) + 1
                continue
            keep.append(tr)
        self.tracks = [tr for tr in keep if not tr.replaced]

        # 沒配到的偵測：新的對手（還沒確認）。離確認過的對手 duplicate_distance 內的不開（同一台的一部分、或旁邊的球）
        confirmed = [tr.predict(t) for tr in self.tracks if tr.confirmed]
        for j, (zx, zy, amb, gx, gy) in enumerate(detections):
            if j in used_d or any(math.hypot(zx - cx, zy - cy) < p.duplicate_distance for cx, cy in confirmed):
                continue
            tr = Track(t, zx, zy, solid=not amb)
            tr.history[0] = (t, zx, zy, gx, gy)
            self.tracks.append(tr)
        return self.outputs(t, robot_xy)

    def _correct(self, tr, t, zx, zy, ambiguous=False, gx=None, gy=None):
        p = self.p
        if not ambiguous:
            tr.solid_hits += 1
        dt = t - tr.t
        px, py = tr.x + tr.vx * dt, tr.y + tr.vy * dt
        a, b = spec.alpha_beta_gains(min(max(dt, MIN_DT), MAX_DT), p.sigma_meas, p.sigma_accel)
        rx, ry = zx - px, zy - py
        tr.x, tr.y = px + a * rx, py + a * ry
        dtb = max(dt, MIN_DT)
        tr.vx += b / dtb * rx
        tr.vy += b / dtb * ry
        tr.t = tr.last_seen = t
        tr.hits += 1
        tr.history.append((t, zx, zy, zx if gx is None else gx, zy if gy is None else gy))
        while tr.history and tr.history[0][0] < t - p.moving_window - 0.5:
            tr.history.popleft()
        tr.fit_speed = fit_speed(tr.history, t, p.moving_window, p.min_fit_span, p.min_fit_points,
                                 centroid=tr.solid_hits < p.confirm_hits)
        if tr.fit_speed is not None:
            if not tr.moving and tr.fit_speed > p.moving_on:
                tr.moving = True
            elif tr.moving and tr.fit_speed < p.moving_off:
                tr.moving = False
        # 確認：連續看到 confirm_hits 圈，而且其中 confirm_hits 圈是「確定是對手」（偶爾一圈雜訊讓兩顆球連成一段不算），
        # 或者在動（不確定的：兩三顆球、或只看得到輪子的對手）
        if not tr.confirmed and tr.hits >= p.confirm_hits and (tr.solid_hits >= p.confirm_hits or tr.moving):
            tr.confirmed = True
            tr.id = self.next_id
            self.next_id += 1
            self.stats['confirmed'] += 1
            # 舊的、已經一陣子沒看到的：多半是同一台躲進死角又從別的地方出來，刪掉（不然留下鬼影）
            for o in self.tracks:
                if o is not tr and o.confirmed and not o.replaced and t - o.last_seen >= p.replace_missing_sec:
                    o.replaced = True  # update() 最後拿掉（這時還在配對的迴圈裡）
                    self.stats['replaced'] = self.stats.get('replaced', 0) + 1

    def outputs(self, t, robot_xy=None):
        x0, y0, x1, y1 = self.p.bounds
        out = []
        for tr in self.tracks:
            if tr.confirmed:
                o = tr.output(t)
                out.append((o[0], min(max(o[1], x0), x1), min(max(o[2], y0), y1), *o[3:]))
        if robot_xy is not None and len(out) > self.p.max_opponents:
            out.sort(key=lambda o: math.hypot(o[1] - robot_xy[0], o[2] - robot_xy[1]))
        return out[:self.p.max_opponents]


def flatten(stamp, opponents):
    """/tel/opponents 的 data：[時間戳, 每台 id, x, y, vx, vy, moving]（tel_nav_bridge/nav_bridge.py 開頭的約定）。"""
    data = [float(stamp)]
    for o in opponents:
        data += [float(v) for v in o]
    return data
