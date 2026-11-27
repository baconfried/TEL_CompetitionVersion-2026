"""TEL 燈環：場地上的位置、投影成 ROI、紅色亮度、每一幀的判斷（純 Python＋numpy，電腦上也能測）。

燈環是 TEL 洞（20 cm）外約 5 cm 的紅色 LED 環（寬 14 mm），開賽哨音時三個亮一個，60 秒內不換格（計畫書「LED 指定格」）。
位置照 TEL-RIO 的 FieldConstants、GridRow：板子底邊 x = 7.5 m，三欄 y = 中線 ± 0.9 m，TEL 洞中心離地 2.9 m。
板子往後仰（傾斜約 85°），TEL 洞比底邊後退約 0.25 m：roboRIO 算射擊距離時沒算這個（影響很小），但投影 ROI 時不算的話，
在射擊點 ROI 會往上偏約一個燈環半徑。

每一幀（LedFrameJudge.evaluate）：
  1. 拍照當下的位姿（PoseBuffer 用影像的時間戳內插）→ 相機在場地上的位姿。沒有位姿、或轉得太快（|ω| > max_yaw_rate）
     → 這幀不看：位姿的時間差一點，ROI 就偏掉了。位姿在作業區（x 0–5、y 0–4 m）外超過 max_field_margin_m → off_field，
     也不看：位姿錯得離譜（練習時手動開了很久、里程計沒重設），ROI 可能投到透明側牆外隔壁場地亮著的燈環上
  2. 每個燈環的 ROI = 板面上以 TEL 洞為中心、半徑 roi_inner_m 到 roi_outer_m 的環形。挖掉洞本身（從洞看得到板子後面的燈、
     卡在洞裡的球）；外圈小於兩欄距離的一半，三個 ROI 不會重疊。有一個不完整在畫面裡 → 這幀不看
  3. 分數 = ROI 裡「紅色程度 R − max(G, B)」超過中位數的部分的平均。燈條只占 ROI 的幾 %，中位數就是背景：減掉它，
     整片板子被暖色燈照紅時不會被當成亮燈
  4. 最亮的分數 ≥ min_score、≥ 第二亮的 ratio 倍（2 倍），而且紅光的中心離燈環中心不超過 max_offset_m → 投這一格。
     最後這個檢查是防相機角度沒量準：亮的燈偏到隔壁格的 ROI 時，只有一部分在裡面，紅光中心會在 ROI 邊上。
     合成影像掃過相機偏角（config 寫 0°、實際偏 x°）：起始框 ≤ 1° 投對、1.5–5.5° 不投、6–7.5°（和 13° 左右）投錯格
     （亮的燈剛好落在別格的 ROI 中間）；射擊點 ≤ 2.5° 投對、3–14° 不投。起始框投錯的，開近了會變成 off_center，
     投票時收回來（led_voter）。偏移量記在除錯 topic（offsets），可以拿來校正相機角度
  5. 紅光要是一圈（not_ring 檢查）：夠亮的紅色像素繞「紅光中心」切 12 個扇形，至少要占 min_ring_coverage（0.6 → 8 個），
     而且中間是空的：離紅光中心不到燈環半徑一半的紅光（權重）不超過 max_center_fill（0.5）。不然是 not_ring（棄權）。
     0.5 是 11/20 駁二現場 rosbag 量的：亮的燈環遠處（起始框）光暈相對粗、中間會被填進去，center_fill 最大約 0.44
     （0.05 會擋掉大部分真的燈環）；實心的紅塊 4–6 cm 還擋得住（8 cm 有些位置、12 cm 以上擋不住）。11/18、11/20 LED 全暗時投了左欄 1 秒多：一小塊不是燈環的紅色
     （4 cm）分數就超過 min_score，另外兩格只有雜訊（約 0.3），2 倍一定成立；開近了視差讓它偏離中心 → off_center
     → 收回（TEL-PI 外的 scratchpad led_dark_sim.py 照 roboRIO 紀錄的路徑重現）
"""

import math
from dataclasses import dataclass

import numpy as np

from .camera_model import CameraMount, CameraPose

CELLS = (0, 1, 2)  # 0 左欄、1 中欄、2 右欄（/pi/vision/designated 的值，從操作區看過去）
_CELL_SIDE = (1, 0, -1)  # 相對場地中線：左欄在 +y

# 看得到三個燈環、判斷過的幀：佔投票的一個位子（vote 以外的四種是棄權）。no_pose、off_field、turning、out_of_view 不算
EVALUATED = ('vote', 'dim', 'unclear', 'off_center', 'not_ring')
RING_SECTORS = 12  # 檢查「紅光是一圈」時繞紅光中心切成幾個扇形


@dataclass(frozen=True)
class FieldGeometry:
    """TEL 燈環在場地上的位置（TEL-RIO 的 FieldConstants、GridRow）★ 到駁二實量。"""

    board_x: float = 7.5          # 九宮格板底邊的 x（作業區 5 m＋離邊界約 2.5 m）
    board_tilt_deg: float = 85.0  # 板子跟地面的夾角（往後仰）
    center_y: float = 2.0         # 場地中線的 y
    column_spacing: float = 0.90  # 三欄中心的距離
    tel_height: float = 2.90      # TEL 洞中心離地
    hole_radius: float = 0.10     # TEL 洞半徑（合成影像用）
    work_x: float = 5.0           # 作業區 x 0–work_x、y 0–work_y（位姿超出太多就不判斷）
    work_y: float = 4.0
    ring_radius: float = 0.15     # 燈環半徑：洞半徑＋洞外約 5 cm（畫除錯影像、合成影像用；判斷只看 ROI）

    def up_axis(self):
        """沿板面往上的單位向量。"""
        a = math.radians(self.board_tilt_deg)
        return np.array([math.cos(a), 0.0, math.sin(a)])

    @staticmethod
    def left_axis():
        """沿板面往左（+y）的單位向量。"""
        return np.array([0.0, 1.0, 0.0])

    def plane(self):
        """板面：(板面上的一點, 法向量)。"""
        a = math.radians(self.board_tilt_deg)
        return np.array([self.board_x, 0.0, 0.0]), np.array([math.sin(a), 0.0, -math.cos(a)])

    def ring_centers(self):
        """三個 TEL 洞的中心（3×3，依序是左欄 0、中欄 1、右欄 2）。"""
        lean = self.tel_height / math.tan(math.radians(self.board_tilt_deg))
        return np.array([[self.board_x + lean, self.center_y + side * self.column_spacing, self.tel_height]
                         for side in _CELL_SIDE])


@dataclass(frozen=True)
class LedParams:
    """判斷的參數（tel_vision_bringup/config/led_detector.yaml）★ 要用實拍的資料調。"""

    roi_inner_m: float = 0.10   # ROI 內圈：挖掉洞本身
    roi_outer_m: float = 0.35   # ROI 外圈：要小於兩欄距離的一半（0.45 m），三個 ROI 才不會重疊
    min_score: float = 2.0      # 最亮的分數至少要這麼多（紅色程度超過背景的平均，0–255）★
    ratio: float = 2.0          # 最亮的要是第二亮的幾倍（計畫書：2 倍）
    max_offset_m: float = 0.15  # 紅光中心離燈環中心最多幾 m（板面上）★
    max_yaw_rate: float = 1.0   # 角速度超過這個（rad/s）的幀不看（計畫書：約 1 rad/s）★
    min_roi_pixels: int = 30    # 每個 ROI 至少要有這麼多像素
    min_ring_coverage: float = 0.6  # 夠亮的紅光繞紅光中心至少要占 12 個扇形的這個比例（0.6 → 8 個）：一小塊紅色不是燈環 ★
    max_field_margin_m: float = 0.5  # 位姿在作業區（x 0–5、y 0–4 m）外超過這麼多 → 這幀不看（off_field）：位姿錯了，ROI 可能
                                     # 落在隔壁場地亮著的燈環上（11/20 rosbag：手動開、里程計跑到 y 7 m）
    max_center_fill: float = 0.5    # 離紅光中心不到燈環半徑一半的紅光最多占幾成（駁二現場亮的燈環最大約 0.44；實心小紅塊 4–6 cm 擋得住）


@dataclass(frozen=True)
class RingRoi:
    """一個燈環在畫面上的 ROI：外接框 [u0, u1) × [v0, v1)、TEL 洞中心的像素 (u, v)、外圈半徑（像素，約略）、到洞中心的距離（m）。"""

    u0: int
    v0: int
    u1: int
    v1: int
    u: float
    v: float
    radius_px: float
    distance: float


@dataclass(frozen=True)
class RingMeasure:
    """一個 ROI 的量測：分數、紅光中心相對 TEL 洞中心的偏移（板面上往左、往上，m；沒有紅光時 None）、ROI 的像素數、
    夠亮的紅光繞紅光中心占幾成的扇形（0–1）、紅光中心附近（燈環半徑一半以內）的紅光占幾成（center_fill，0–1）。"""

    score: float
    offset: tuple | None
    pixels: int
    coverage: float = 0.0
    center_fill: float = 1.0


def ring_rois(cam, K, field, params):
    """三個燈環的 ROI（依序左、中、右）；有一個不完整在畫面裡（或在相機後面）就回傳 None。"""
    s_axis, t_axis = field.left_axis(), field.up_axis()
    r = params.roi_outer_m
    rois = []
    for c in field.ring_centers():
        corners = [c + a * r * s_axis + b * r * t_axis for a in (-1, 1) for b in (-1, 1)]
        u, v, z = cam.project(np.array(corners + [c]), K)
        if np.any(z < 0.1):
            return None
        u0, u1 = math.floor(u[:4].min()), math.ceil(u[:4].max()) + 1
        v0, v1 = math.floor(v[:4].min()), math.ceil(v[:4].max()) + 1
        if u0 < 0 or v0 < 0 or u1 > K.width or v1 > K.height:
            return None
        dist = float(np.linalg.norm(c - cam.t))
        rois.append(RingRoi(u0, v0, u1, v1, float(u[4]), float(v[4]), K.fx * r / dist, dist))
    return rois


def redness(rgb):
    """紅色程度 R − max(G, B)（小於 0 當 0），int16。rgb 是 RGB 順序的 uint8 影像（h×w×3）。"""
    r = rgb[..., 0].astype(np.int16)
    return np.maximum(r - np.maximum(rgb[..., 1], rgb[..., 2]).astype(np.int16), 0)


def measure_rings(rgb, rois, cam, K, field, params):
    """三個 ROI 的量測（RingMeasure，依序左、中、右）；有一個 ROI 的像素太少就回傳 None。"""
    point, normal = field.plane()
    s_axis, t_axis = field.left_axis(), field.up_axis()
    r_in2, r_out2 = params.roi_inner_m ** 2, params.roi_outer_m ** 2
    out = []
    for roi, c in zip(rois, field.ring_centers()):
        vs, us = np.mgrid[roi.v0:roi.v1, roi.u0:roi.u1].astype(float)
        d = cam.intersect_plane(us, vs, K, point, normal) - c
        ds, dt = d @ s_axis, d @ t_axis
        with np.errstate(invalid='ignore'):
            r2 = ds * ds + dt * dt
            disk = r2 <= r_out2
            mask = disk & (r2 >= r_in2)  # 分數只看環形（挖掉洞）
        n = int(mask.sum())
        if n < params.min_roi_pixels:
            return None
        red = redness(rgb[roi.v0:roi.v1, roi.u0:roi.u1]).astype(np.float32)
        background = np.median(red[mask])
        score = float(np.maximum(red[mask] - background, 0.0).mean())
        offset, coverage, center_fill = _red_shape(red, background, disk, ds, dt, field.ring_radius)
        out.append(RingMeasure(score, offset, n, coverage, center_fill))
    return out


def _red_shape(red, background, disk, ds, dt, ring_radius):
    """ROI 外圈以內（含洞）紅光的 (中心（板面上往左、往上，m）, 扇形比例, center_fill)；沒有紅光時 (None, 0, 1)。

    算中心時不挖掉洞：燈環偏離 ROI 中心時，有一段會跑進洞的範圍，挖掉的話中心會被往外推（偏 0.1 m 時約多 4 cm）。
    只算夠亮的像素（最亮的 1/4 以上）：背景的雜訊很多但很暗，算進來會把中心拉向 ROI 中間。
    扇形比例：夠亮的像素繞紅光中心切 RING_SECTORS 個扇形，有像素的占幾成（燈環一圈約 1；一小塊紅色只占 1–3 個，
    但實心的一大塊也會滿，所以要再看 center_fill）。center_fill：夠亮的像素裡，離紅光中心不到燈環半徑一半的占幾成
    （照紅色程度加權；燈環是空心的約 0；實心一塊半徑 R 的紅色約 (燈環半徑 / 2R)²，R 到 ROI 外圈 0.35 m 都還有 4–5%，
    實際上一塊紅色比 ROI 小很多）。繞紅光中心算（不是 TEL 洞中心）：相機角度差一點時燈環整圈偏掉，還是一圈。
    """
    w = np.maximum(red[disk] - background, 0.0)
    if w.size == 0 or w.max() <= 0.0:
        return None, 0.0, 1.0
    strong = w >= 0.25 * w.max()
    ws, xs, ys = w[strong], ds[disk][strong], dt[disk][strong]
    cx, cy = float(ws @ xs / ws.sum()), float(ws @ ys / ws.sum())
    rx, ry = xs - cx, ys - cy
    sectors = np.floor((np.arctan2(ry, rx) + math.pi) / (2.0 * math.pi) * RING_SECTORS).astype(int) % RING_SECTORS
    coverage = len(np.unique(sectors)) / RING_SECTORS
    center_fill = float(ws[np.hypot(rx, ry) < 0.5 * ring_radius].sum() / ws.sum())
    return (cx, cy), coverage, center_fill


def judge(measures, params):
    """三個 ROI 的量測 → (投哪一格或 None, 狀態)。

    狀態：vote（投一票）、dim（最亮的太暗）、unclear（最亮的不到第二亮的 ratio 倍）、off_center（紅光離燈環中心太遠）、
    not_ring（紅光不是一圈：不是燈環）。off_center 先檢查：相機角度沒量準時 off_center 要能把結果收回來（led_voter）。
    """
    scores = [m.score for m in measures]
    best, second = sorted(range(len(scores)), key=lambda i: scores[i], reverse=True)[:2]
    if scores[best] < params.min_score:
        return None, 'dim'
    if scores[best] < params.ratio * scores[second]:
        return None, 'unclear'
    offset = measures[best].offset
    if offset is None or math.hypot(*offset) > params.max_offset_m:
        return None, 'off_center'
    if measures[best].coverage < params.min_ring_coverage or measures[best].center_fill > params.max_center_fill:
        return None, 'not_ring'
    return best, 'vote'


@dataclass
class FrameResult:
    """一幀的判斷。status：vote、dim、unclear、off_center、not_ring（判斷過，佔投票的一個位子）；no_pose（沒有拍照當下的位姿）、
    off_field（位姿在作業區外）、turning（轉太快）、out_of_view（燈環不完整在畫面裡）（這四種不算）。"""

    status: str
    vote: int | None = None
    rois: list | None = None
    measures: list | None = None
    cam: CameraPose | None = None

    @property
    def evaluated(self):
        return self.status in EVALUATED

    @property
    def ballot(self):
        """投進 DesignatedCellVoter 的值：0、1、2；'off_center'（ROI 對不準）；None（太暗、不到 2 倍、不是燈環：棄權）。"""
        if self.status == 'vote':
            return self.vote
        return self.status if self.status == 'off_center' else None

    def to_dict(self):
        """除錯 topic（/tel/vision/led_debug）的內容。"""
        d = {'status': self.status, 'vote': self.vote}
        if self.rois:
            d['range'] = round(self.rois[1].distance, 2)
            d['rois'] = [[round(r.u, 1), round(r.v, 1), round(r.radius_px, 1)] for r in self.rois]
        if self.measures:
            d['scores'] = [round(m.score, 2) for m in self.measures]
            d['offsets'] = [None if m.offset is None else [round(m.offset[0], 3), round(m.offset[1], 3)]
                            for m in self.measures]
            d['coverage'] = [round(m.coverage, 2) for m in self.measures]
            d['center_fill'] = [round(m.center_fill, 2) for m in self.measures]
        return d


class LedFrameJudge:
    """每一幀的判斷：拍照當下的位姿 → ROI → 分數 → 投哪一格。"""

    def __init__(self, field=FieldGeometry(), mount=CameraMount(), params=LedParams()):
        self.field = field
        self.mount = mount
        self.params = params

    def evaluate(self, rgb, K, pose, yaw_rate):
        """rgb：RGB 順序的 uint8 影像；K：Intrinsics；pose：拍照當下的位姿（有 x、y、theta，None = 沒有）；
        yaw_rate：那一刻的角速度（rad/s，None = 不知道）。"""
        if pose is None or yaw_rate is None:
            return FrameResult('no_pose')
        m = self.params.max_field_margin_m
        if not (-m <= pose.x <= self.field.work_x + m and -m <= pose.y <= self.field.work_y + m):
            return FrameResult('off_field')
        if abs(yaw_rate) > self.params.max_yaw_rate:
            return FrameResult('turning')
        cam = CameraPose.from_robot(pose.x, pose.y, pose.theta, self.mount)
        rois = ring_rois(cam, K, self.field, self.params)
        if rois is None:
            return FrameResult('out_of_view', cam=cam)
        measures = measure_rings(rgb, rois, cam, K, self.field, self.params)
        if measures is None:
            return FrameResult('out_of_view', rois=rois, cam=cam)
        vote, status = judge(measures, self.params)
        return FrameResult(status, vote, rois, measures, cam)


def ring_outline(cam, K, field, cell, radius, n=32):
    """板面上以某一格 TEL 洞為中心、半徑 radius（m）的圓投影到畫面上的點（n×2，像素），畫除錯影像用。"""
    a = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    pts = (field.ring_centers()[cell]
           + radius * (np.cos(a)[:, None] * field.left_axis() + np.sin(a)[:, None] * field.up_axis()))
    u, v, _ = cam.project(pts, K)
    return np.stack([u, v], axis=1)
