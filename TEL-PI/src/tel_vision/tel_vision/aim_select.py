"""YOLO 瞄準：哪個框是目標格、偏角（純 Python＋numpy，電腦上也能測）。

目標編號跟 /rio/aim/target 一樣：欄 × 4 ＋ 排；欄 0 左、1 中、2 右（從操作區看過去），排 0 下、1 中、2 上、3 TEL。
洞的位置（hole_centers）：三欄在場地中線 +0.9、0、−0.9 m（左欄在 +y），洞中心高 1.2／1.8／2.4 m（九宮格 40 cm）、
2.9 m（TEL 20 cm）；板子往後仰（約 85°），越高的洞越後面（TEL 洞比底邊後退約 0.25 m）。板子的位置、欄距、TEL 洞的
高度用 led_rings 的 FieldGeometry（led_detector.yaml，LED 和 YOLO 共用一份），九宮格的高度在 BoardLayout（yolo_aim.yaml）。

每一幀（AimSelector.measure）：
  1. 拍照當下的位姿 → 相機在場地上的位姿 → 12 個洞投影到畫面上（預測的位置）
  2. 偵測框跟預測的位置對齊。框和洞都換成「水平方位角、仰角」（相機轉回水平後的角度）再比：車頭角、位姿不準時，
     整片洞的方位角一起偏同一個量（在像素上不是：相機仰著，高的洞左右移得比較少）。先找一個整體平移，讓最多框落在
     預測位置附近（gate_frac × 同種洞之間最近的角度），再一個框配一個洞。種類要對得上才配：九宮格的框配九宮格的洞、
     TEL 的框配 TEL 洞（哪些類別是哪一種見 yolo_aim.yaml）。平移超過 max_shift_deg 的不考慮：那麼大的偏差 roboRIO
     也不會用（修正上限 ±2.5°），而且隔壁欄在約 17° 外，限制在 5° 內，車頭角錯不到 12° 就不會整欄配錯。錯了一整欄
     （約 17°）時整片洞錯開一欄也對得上一部分：平移不限制時多配到超過 alias_margin 個就不送（inconsistent）。
     看得到完整三欄時（order_columns）先照左中右的順序認欄、用認出來的洞算整體平移（不受 max_shift_deg 限制），
     位置差半欄以上（打滑、起點擺歪）也認得對；認不出來（被擋住一欄、誤框）才走上面只靠位姿的做法
  3. 目標格有配到框、總共至少配到 min_matched 個洞 → 用框的中心（found）。目標格被擋住、但至少 min_neighbors 個
     別的洞有配到 → 用預測的方位角＋整體平移（neighbors，信心分數記 0；use_neighbors 關掉就不送）。其他 → 不送
  4. 偏角 = 水平方位角（往左為正，horizontal_yaw）：像素的視線用相機的仰角、roll 轉回水平再算。roboRIO 的
     AimHeadingTracker 拿它跟「照位姿，目標在哪個水平方向」比（2026/10/30 跟使用者確認）。相機沒仰、沒 roll 時
     就是 ORANGE_PI_NT.md 原本寫的 atan((cx − u) / fx)；仰 25° 時，偏離畫面中間的目標在 TEL 那排只有它的約 0.8 倍。
     相機在車上的偏角（camera_yaw_deg）不算進去：roboRIO 自己加 cameraMountYawRad（用實際射擊校正）
"""

import math
from dataclasses import dataclass, field as dc_field, replace

import numpy as np

from .camera_model import CameraPose

NUM_TARGETS = 12
TEL_ROW = 3
_COLUMN_SIDE = (1, 0, -1)  # 欄 0 左、1 中、2 右，相對場地中線（左欄在 +y，跟 led_rings 一樣）

# AimResult.status：found、neighbors 會送；其他不送
SENT = ('found', 'neighbors')


def target_cell(target):
    """目標編號 → (欄, 排)；不在 0–11 時 None。"""
    if not 0 <= target < NUM_TARGETS:
        return None
    return target // 4, target % 4


@dataclass(frozen=True)
class BoardLayout:
    """九宮格洞的高度和大小（計畫書「射擊幾何」：規則第 13 頁推算）★ 到駁二實量。"""

    row_heights: tuple = (1.2, 1.8, 2.4)  # 下、中、上排的洞中心離地（m）
    grid_hole_radius: float = 0.20        # 九宮格洞 40 cm（TEL 洞的半徑是 FieldGeometry.hole_radius）


def hole_centers(field, layout=BoardLayout()):
    """12 個洞的中心（12×3，場地座標），第 i 列是目標編號 i。"""
    tan_tilt = math.tan(math.radians(field.board_tilt_deg))
    pts = []
    for col in range(3):
        for row in range(4):
            h = layout.row_heights[row] if row < TEL_ROW else field.tel_height
            pts.append([field.board_x + h / tan_tilt, field.center_y + _COLUMN_SIDE[col] * field.column_spacing, h])
    return np.array(pts)


def hole_radius(target, field, layout=BoardLayout()):
    return field.hole_radius if target % 4 == TEL_ROW else layout.grid_hole_radius


def level_angles(u, v, K, mount):
    """像素 (u, v)（純量或陣列）的 (水平方位角, 仰角)（rad），相機轉回水平後的角度：方位角往左為正、相對相機朝的
    水平方向（不含 mount 的偏角），仰角往上為正。"""
    R = replace(mount, yaw_deg=0.0).rotation()  # 光學座標 → 只有仰角、roll 的車身座標
    xn = (np.asarray(u, dtype=float) - K.cx) / K.fx
    yn = (np.asarray(v, dtype=float) - K.cy) / K.fy
    d = np.stack([xn, yn, np.ones_like(xn)], axis=-1) @ R.T
    return np.arctan2(d[..., 1], d[..., 0]), np.arctan2(d[..., 2], np.hypot(d[..., 0], d[..., 1]))


def horizontal_yaw(u, v, K, mount):
    """像素 (u, v) 的水平方位角（rad，往左為正），相對相機朝的水平方向（不含 mount 的偏角）。"""
    return float(level_angles(u, v, K, mount)[0])


def level_to_pixel(az, el, K, mount):
    """level_angles 反過來：(方位角, 仰角) → 像素 (u, v)。"""
    R = replace(mount, yaw_deg=0.0).rotation()
    d = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)]) @ R  # 車身 → 光學
    return float(K.fx * d[0] / d[2] + K.cx), float(K.fy * d[1] / d[2] + K.cy)


def _iou(a, b):
    """兩個偵測框的 IoU。"""
    ix = max(0.0, min(a.x2, b.x2) - max(a.x1, b.x1))
    iy = max(0.0, min(a.y2, b.y2) - max(a.y1, b.y1))
    inter = ix * iy
    union = (a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - inter
    return inter / union if union > 0 else 0.0


@dataclass(frozen=True)
class AimParams:
    """選框的參數（tel_vision_bringup/config/yolo_aim.yaml）★ 有 TEL 模型、實拍資料後調。"""

    hole_classes: tuple = (0,)   # 九宮格洞（40 cm）的類別編號
    tel_classes: tuple = (1,)    # TEL 洞（20 cm）的類別編號；跟 hole_classes 一樣 = 不分種類（單一類別的模型）
    max_shift_deg: float = 5.0   # 整片洞最多偏預測位置幾度
    gate_frac: float = 0.4       # 框離（平移後的）預測位置多近才算配到：同種洞之間最近的角度的幾倍
    min_matched: int = 2         # 用框的中心時，總共至少要配到幾個洞（含目標格）：只有一個框可能是別的東西
    use_neighbors: bool = True   # 目標格沒偵測到時，用別的洞的整體平移推目標格的方位角
    min_neighbors: int = 3       # 推的時候至少要有幾個別的洞配到
    alias_margin: int = 2        # 平移不限制在 max_shift_deg 內（整片洞可以錯開一欄以上）時，多配到超過這麼多個框
                                 # = 位姿跟畫面差了一欄以上（車頭角錯約 17°），不送
    order_columns: bool = True   # 畫面裡看得到完整三欄時，照左中右的順序認欄（不靠位姿，見 _identify_by_order）
    column_gap_deg: float = 6.0  # 九宮格的框照方位角排好，相鄰兩個差超過這麼多度算不同欄（欄距在射擊區約 11–17°，
                                 # 同一欄上下排因為板子後仰只差約 1°）


@dataclass
class AimResult:
    """一幀的結果。status：found、neighbors（送）；few_matches（配到的洞太少）、not_found（目標格沒配到框、
    別的洞也不夠推）、no_detections（沒有種類對得上的框）、out_of_view（照位姿目標格不在畫面裡）、no_pose（沒有拍照當下的位姿）、
    inconsistent（位姿跟畫面差了一欄以上：例如車頭角錯了約 17°，整片洞錯開一欄也對得上一部分，見 alias_margin）。"""

    status: str
    target: int
    yaw: float | None = None       # 水平方位角（rad，往左為正）
    u: float | None = None         # 目標格在畫面上的位置（像素）
    v: float | None = None
    score: float = 0.0             # 目標格那個框的分數；neighbors 是 0
    pred_yaw: float | None = None  # 照位姿，目標格的水平方位角：yaw − pred_yaw 約等於 roboRIO 算出來的修正量
    pred_uv: tuple | None = None   # 照位姿，目標格在畫面上的位置
    shift: tuple = (0.0, 0.0)      # 整體平移（方位角, 仰角；rad）
    matches: dict = dc_field(default_factory=dict)  # 目標編號 → 偵測框的索引
    alt_matched: int = 0           # 平移不限制時最多配到幾個洞（比 len(matches) 多很多 = 位姿錯一欄以上）
    ordered: bool = False          # 這一幀是照左中右順序認欄的（_identify_by_order），整體平移不受 max_shift_deg 限制
    pred: np.ndarray | None = None  # 12×2：每個洞預測的像素（不在畫面裡的是 nan），畫除錯影像用

    @property
    def sent(self):
        return self.status in SENT

    def to_dict(self):
        """除錯 topic（/tel/vision/aim_debug）的內容。"""
        d = {'status': self.status, 'target': self.target, 'matched': len(self.matches), 'alt_matched': self.alt_matched}
        if self.ordered:
            d['ordered'] = True
        if self.yaw is not None:
            d['yaw'] = round(self.yaw, 5)
            d['uv'] = [round(self.u, 1), round(self.v, 1)]
            d['score'] = round(self.score, 3)
        if self.pred_yaw is not None:
            d['pred_yaw'] = round(self.pred_yaw, 5)
            d['pred_uv'] = [round(self.pred_uv[0], 1), round(self.pred_uv[1], 1)]
            d['shift_deg'] = [round(math.degrees(s), 2) for s in self.shift]
        return d


class AimSelector:
    """每一幀：偵測框 → 目標格的水平方位角。"""

    def __init__(self, field, mount, layout=BoardLayout(), params=AimParams()):
        self.field = field
        self.mount = mount
        self.layout = layout
        self.params = params
        self.centers = hole_centers(field, layout)
        self.is_tel = np.array([t % 4 == TEL_ROW for t in range(NUM_TARGETS)])

    def predict(self, cam, K):
        """12 個洞在畫面上的預測位置（12×2，在相機後面的是 nan）和深度（12）。"""
        u, v, z = cam.project(self.centers, K)
        uv = np.stack([u, v], axis=1)
        uv[z < 0.1] = np.nan
        return uv, z

    def compatible(self, detections):
        """D×12：第 i 個框可以配第 j 個洞（種類對得上）。"""
        p = self.params
        tel = np.array([d.cls in p.tel_classes for d in detections], bool)
        grid = np.array([d.cls in p.hole_classes for d in detections], bool)
        return (tel[:, None] & self.is_tel[None, :]) | (grid[:, None] & ~self.is_tel[None, :])

    def measure(self, detections, K, pose, target):
        """detections：Detection 的 list（原本影像的像素）；pose：拍照當下的位姿（有 x、y、theta，None = 沒有）；
        target：目標編號（0–11）。"""
        if target_cell(target) is None:
            raise ValueError(f'目標編號 {target} 不在 0–11')
        if pose is None:
            return AimResult('no_pose', target)
        p = self.params
        cam = CameraPose.from_robot(pose.x, pose.y, pose.theta, self.mount)
        pred, _ = self.predict(cam, K)
        res = AimResult('out_of_view', target, pred=pred)
        # 照位姿在畫面上（或差不多在：位姿可能偏一點）的洞才配；在相機後面的是 nan
        margin = K.fx * math.tan(math.radians(p.max_shift_deg))
        in_view = ((pred[:, 0] >= -margin) & (pred[:, 0] < K.width + margin)
                   & (pred[:, 1] >= -margin) & (pred[:, 1] < K.height + margin))
        if not in_view[target]:
            return res
        tu, tv = pred[target]
        res.pred_uv = (float(tu), float(tv))
        pred_ang = np.full((NUM_TARGETS, 2), np.nan)
        pred_ang[in_view] = np.stack(level_angles(pred[in_view, 0], pred[in_view, 1], K, self.mount), axis=1)
        res.pred_yaw = float(pred_ang[target, 0])
        comp = self.compatible(detections) & in_view[None, :] if detections else np.zeros((0, NUM_TARGETS), bool)
        if not comp.any():
            res.status = 'no_detections'
            return res

        det_uv = np.array([[d.u, d.v] for d in detections])
        det_ang = np.stack(level_angles(det_uv[:, 0], det_uv[:, 1], K, self.mount), axis=1)
        pred_ang = np.where(in_view[:, None], pred_ang, 0.0)  # 不在畫面裡的洞 comp 都是 False，值不會用到
        gate = p.gate_frac * self._min_spacing(pred_ang, in_view)
        # 2026/11/19：看得到完整三欄時照左中右順序認欄，整體平移用認出來的洞算、不受 max_shift_deg 限制。打滑、起點
        # 擺歪讓位置差了半欄以上時（11/18 實測：右 68 cm、短 33 cm），只靠位姿的平移會整片不配（不送）或錯開一欄配到隔壁欄
        ordered = self._identify_by_order(det_ang, detections, in_view) if p.order_columns else None
        if ordered:
            # 認出來的洞直接算配到；其他框（只有兩排的那欄）用平移配。位置差很多時欄距跟預測的不一樣（11/18 那次：
            # 預測 16.5°、其實約 14.8°），單一個平移對不齊所有洞，所以認出來的不再用平移重配
            shift = np.median([det_ang[i] - pred_ang[t] for t, i in ordered.items()], axis=0)
            used = set(ordered.values())
            rest = self._assign(det_ang, pred_ang + shift, comp, gate)
            res.matches = dict(ordered)
            for t, i in rest.items():
                if t not in res.matches and i not in used:
                    res.matches[t] = i
                    used.add(i)
            res.ordered = True
            res.shift = (float(shift[0]), float(shift[1]))
            res.alt_matched = len(res.matches)
        else:
            shift = self._best_shift(det_ang, pred_ang, comp, gate, math.radians(p.max_shift_deg))
            res.shift = (float(shift[0]), float(shift[1]))
            res.matches = self._assign(det_ang, pred_ang + shift, comp, gate)
            # 車頭角錯了一欄（約 17°）時，整片洞錯開一欄也有一部分（8 個）對得上、平移又在 max_shift_deg 內，會把隔壁欄當成
            # 目標格（11/18 實測：瞄右欄 TEL 卻送了中欄 TEL 的偏角）。檢查：平移不限制時能配到的洞明顯比較多（真正的位置，
            # 12 個）→ 位姿差了一欄以上，不送。位姿對的時候兩個一樣多；被擋住、誤框（球、對手）不會讓錯開一欄的配得更多
            alt = self._best_shift(det_ang, pred_ang, comp, gate, math.pi)
            res.alt_matched = len(self._assign(det_ang, pred_ang + alt, comp, gate))
            if res.alt_matched > len(res.matches) + p.alias_margin:
                res.status = 'inconsistent'
                return res

        if target in res.matches and len(res.matches) >= p.min_matched:
            d = detections[res.matches[target]]
            res.status, res.u, res.v, res.score = 'found', d.u, d.v, d.score
            res.yaw = float(det_ang[res.matches[target], 0])
        elif p.use_neighbors and target not in res.matches and len(res.matches) >= p.min_neighbors:
            az, el = pred_ang[target] + shift
            res.status, res.yaw = 'neighbors', float(az)
            res.u, res.v = level_to_pixel(az, el, K, self.mount)
        else:
            res.status = 'few_matches' if target in res.matches else 'not_found'
        return res

    def _identify_by_order(self, det_ang, detections, in_view):
        """照順序認欄：九宮格和 TEL 的框一起照水平方位角排好（往左為正，所以由大到小 = 左到右），相鄰差超過
        column_gap_deg 就切開。剛好三群、每群 2–4 個框、兩個欄距差不多（比例 0.5–2）→ 左群是欄 0、中群欄 1、右群欄 2。
        每群照仰角由下往上排，那群剛好 4 個框（3 個九宮格＋TEL）、或最上面那個框是 TEL 類別，
        就當成 TEL；其餘是九宮格，剛好 3 個才照仰角認排（下、中、上），不是 3 個（漏框）就只認 TEL。
        2026/11/20 實拍（練習日 661 張）：中欄 TEL 有 32% 被 tel-v1 標成九宮格類別，原本只用九宮格類別分群時那一欄變 4 個框、
        整張認不出來（124/661 張），改成這樣 367/661。跟 TEL 框重疊（IoU > 0.3）的九宮格框先拿掉（同一個 TEL 洞被框兩次）。
        回傳 {目標編號: 框的索引}；認不出來（少一欄、誤框多一群、一欄超過 4 個框或 3 個以上九宮格以外的框）回傳 None。"""
        p = self.params
        is_tel = [d.cls in p.tel_classes and d.cls not in p.hole_classes for d in detections]
        is_grid = [d.cls in p.hole_classes and d.cls not in p.tel_classes for d in detections]
        tel_boxes = [d for d, t in zip(detections, is_tel) if t]
        idx = [i for i, d in enumerate(detections)
               if is_tel[i] or (is_grid[i] and not any(_iou(d, t) > 0.3 for t in tel_boxes))]
        if len(idx) < 6:
            return None
        idx.sort(key=lambda i: -det_ang[i, 0])
        gap = math.radians(p.column_gap_deg)
        groups = [[idx[0]]]
        for a, b in zip(idx, idx[1:]):
            if det_ang[a, 0] - det_ang[b, 0] > gap:
                groups.append([])
            groups[-1].append(b)
        if len(groups) != 3 or any(not 2 <= len(g) <= 4 for g in groups):
            return None
        mid = [float(np.median(det_ang[g, 0])) for g in groups]
        d1, d2 = mid[0] - mid[1], mid[1] - mid[2]
        if not 0.5 <= d1 / d2 <= 2.0:
            return None
        ident = {}
        for col, g in enumerate(groups):
            g = sorted(g, key=lambda i: det_ang[i, 1])  # 由下往上
            top = g[-1]
            # 一欄最多 3 個九宮格＋1 個 TEL，所以框到 4 個時最上面一定是 TEL（不管類別；11/20 實拍 306 → 367 張）。框比較少時
            # 只看類別：不用大小判斷，因為只露出一半的九宮格洞框也比較小，會被誤當成 TEL
            top_is_tel = is_tel[top] or len(g) == 4
            grid = g[:-1] if top_is_tel else g
            if len(grid) > 3:
                return None
            if top_is_tel and in_view[col * 4 + TEL_ROW]:
                ident[col * 4 + TEL_ROW] = top
            if len(grid) == 3:
                for row, i in enumerate(grid):
                    if in_view[col * 4 + row]:
                        ident[col * 4 + row] = i
        return ident if len(ident) >= p.min_matched else None

    def _min_spacing(self, ang, in_view):
        """同種洞（九宮格和九宮格、TEL 和 TEL）之間最近的角度（rad）。"""
        best = math.inf
        for kind in (self.is_tel, ~self.is_tel):
            pts = ang[kind & in_view]
            if len(pts) >= 2:
                dist = np.linalg.norm(pts[:, None, :] - pts[None, :, :], axis=2)
                best = min(best, float(dist[np.triu_indices(len(pts), 1)].min()))
        return best if math.isfinite(best) else math.radians(10.0)  # 每種只有一個洞在畫面裡：約一排的距離

    @staticmethod
    def _best_shift(det, pred, comp, gate, max_shift):
        """整體平移：讓最多框落在（平移後的）預測位置 gate 以內；一樣多時取離 0 近的。再用配到的那些框的中位數修正。"""
        ii, jj = np.nonzero(comp)
        cands = det[ii] - pred[jj]
        cands = np.vstack([np.zeros((1, 2)), cands[np.linalg.norm(cands, axis=1) <= max_shift]])
        # 每個候選平移：每個框到可以配的洞（平移後）的最近距離
        diff = det[None, :, None, :] - (pred[None, None, :, :] + cands[:, None, None, :])  # C×D×12×2
        dist = np.where(comp[None], np.linalg.norm(diff, axis=3), np.inf)
        nearest = dist.min(axis=2)  # C×D
        count = (nearest <= gate).sum(axis=1)
        best = np.lexsort((np.linalg.norm(cands, axis=1), -count))[0]
        inliers = np.flatnonzero(nearest[best] <= gate)
        if inliers.size == 0:
            return np.zeros(2)
        j = dist[best].argmin(axis=1)
        return np.median(det[inliers] - pred[j[inliers]], axis=0)

    @staticmethod
    def _assign(det, pred, comp, gate):
        """一個框配一個洞：距離近的先配，超過 gate 的不配。回傳 {目標編號: 框的索引}。"""
        dist = np.where(comp, np.linalg.norm(det[:, None, :] - pred[None, :, :], axis=2), np.inf)
        matches, used = {}, set()
        for flat in np.argsort(dist, axis=None):
            i, j = divmod(int(flat), dist.shape[1])
            if dist[i, j] > gate:
                break
            if i in used or j in matches:
                continue
            matches[j] = i
            used.add(i)
        return matches
