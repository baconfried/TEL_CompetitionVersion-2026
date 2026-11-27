"""合成影像：照相機的位姿畫出九宮格板上的三個 TEL 燈環（pytest 和 fake_camera 用，純 Python＋numpy＋OpenCV）。

render_rings：只畫三個燈環附近（板面上 ±0.45 m），其他地方都是板子的顏色：led_detector 只看燈環的 ROI，這樣就夠了。
  燈條用 1 像素寬的柔邊畫（遠處燈條只有約 1 像素寬，不柔邊會斷斷續續）；亮的燈環再往外暈開 bloom_px 像素。
render_board：整片板子（板面、9 個九宮格洞、3 個 TEL 洞和燈環），給 yolo_aim 測試用。markers=True 時每個洞中間畫一顆
  黃色的球：還沒有 TEL 模型時，FRC 的 fuel 模型（偵測黃色的球）看得到它，拿來測 NPU 和 yolo_aim 的整條流程
  （球的中心就是洞的中心，偏角應該跟照位姿算的一樣）。燈環用 OpenCV 畫線（Pi 上一張約 10 ms；render_rings 那種逐像素
  的畫法在射擊點要 30 ms 以上，fake_camera 出不了 30 fps），沒有雜訊，led_detector 一樣判斷得出來。
"""

import math
from dataclasses import dataclass

import cv2
import numpy as np

from .aim_select import BoardLayout, hole_centers, hole_radius

_DRAW_HALF_M = 0.45  # 每個燈環畫板面上 ±0.45 m 的範圍
_NEAR_Z = 0.1        # 比這個近（m，光軸方向）的部分不畫


@dataclass(frozen=True)
class SceneStyle:
    board_rgb: tuple = (16, 16, 18)     # 黑色板面（低曝光）
    hole_rgb: tuple = (45, 45, 45)      # 從洞看到板子後面
    ring_on_rgb: tuple = (255, 40, 30)  # 亮的燈環
    ring_off_rgb: tuple = (30, 28, 28)  # 沒亮的燈條
    ring_width_m: float = 0.014         # 燈條寬 14 mm
    bloom_px: float = 1.0               # 亮的燈環往外暈開幾個像素
    tint_rgb: tuple = (0, 0, 0)         # 加在整個畫面上，例如暖色燈 (25, 10, 0)
    noise_std: float = 2.0              # 雜訊（只加在燈環附近）


def render_rings(cam, K, field, lit, style=SceneStyle(), brightness=1.0, rng=None, base=None):
    """畫一張 RGB uint8 影像（K.height × K.width × 3）。

    lit：亮的那一格（0 左、1 中、2 右；None = 都不亮）。brightness：亮的燈環有多亮（0 = PWM 拍到暗的瞬間）。
    base：畫在這張影像上（會改到它）；None = 整張都是板子的顏色。
    """
    tint = np.asarray(style.tint_rgb, np.float32)
    if base is None:
        img = np.empty((K.height, K.width, 3), np.uint8)
        img[:] = np.clip(np.asarray(style.board_rgb, np.float32) + tint, 0, 255).astype(np.uint8)
    else:
        img = base
    point, normal = field.plane()
    for cell, c in enumerate(field.ring_centers()):
        box = _draw_box(cam, K, field, c)
        if box is None:
            continue
        u0, v0, u1, v1 = box
        vs, us = np.mgrid[v0:v1, u0:u1].astype(float)
        d = cam.intersect_plane(us, vs, K, point, normal) - c
        r = np.hypot(d @ field.left_axis(), d @ field.up_axis())
        m_per_px = float(np.linalg.norm(c - cam.t)) / K.fx  # 燈環那裡一個像素是幾 m
        on = cell == lit
        half = style.ring_width_m / 2.0 + (style.bloom_px * m_per_px if on else 0.0)
        region = img[v0:v1, u0:u1].astype(np.float32)
        with np.errstate(invalid='ignore'):
            alpha = np.nan_to_num(np.clip(1.0 - (np.abs(r - field.ring_radius) - half) / m_per_px, 0.0, 1.0))
            region[r < field.hole_radius] = np.asarray(style.hole_rgb, np.float32) + tint
        color = np.asarray(style.ring_off_rgb, np.float32)
        if on:
            color = color + brightness * (np.asarray(style.ring_on_rgb, np.float32) - color)
        region += alpha[..., None] * (color + tint - region)
        if style.noise_std > 0.0:
            rng = rng if rng is not None else np.random.default_rng()
            region += style.noise_std * rng.standard_normal(region.shape, dtype=np.float32)
        img[v0:v1, u0:u1] = np.clip(region, 0, 255).astype(np.uint8)
    return img


def _draw_box(cam, K, field, center):
    """一個燈環附近（板面上 ±0.45 m）在畫面上的外接框 (u0, v0, u1, v1)，超出畫面的部分切掉；
    看不到（或有一部分在相機後面）時 None。"""
    s_axis, t_axis = field.left_axis(), field.up_axis()
    pts = np.array([center + a * _DRAW_HALF_M * s_axis + b * _DRAW_HALF_M * t_axis for a in (-1, 1) for b in (-1, 1)])
    u, v, z = cam.project(pts, K)
    if np.any(z < 0.1):
        return None
    u0, u1 = max(math.floor(u.min()), 0), min(math.ceil(u.max()) + 1, K.width)
    v0, v1 = max(math.floor(v.min()), 0), min(math.ceil(v.max()) + 1, K.height)
    if u0 >= u1 or v0 >= v1:
        return None
    return u0, v0, u1, v1


@dataclass(frozen=True)
class BoardStyle:
    backdrop_rgb: tuple = (70, 66, 60)   # 板子外面（場地、牆）
    board_rgb: tuple = (16, 16, 18)      # 黑色板面（跟 SceneStyle 一樣）
    hole_rgb: tuple = (45, 45, 45)       # 從洞看到板子後面
    ball_rgb: tuple = (240, 200, 20)     # markers 的黃色球（FRC 的 fuel）
    ball_radius: float = 0.075           # 15 cm（FRC 2026 的 fuel）
    board_width: float = 3.10            # 310 cm
    board_height: float = 3.40           # 沿板面 340 cm


def render_board(cam, K, field, lit, layout=BoardLayout(), style=BoardStyle(), ring_style=SceneStyle(),
                 markers=False, brightness=1.0):
    """整片九宮格板（RGB uint8，K.height × K.width × 3）：板面、9 個九宮格洞、3 個 TEL 洞、燈環（lit 那格亮，
    brightness 跟 render_rings 一樣）。markers：每個洞中間畫一顆黃色的球（測試用，見檔案開頭）。
    只畫板子，地板、牆都是 backdrop 的顏色。"""
    img = np.empty((K.height, K.width, 3), np.uint8)
    img[:] = style.backdrop_rgb
    s_axis, t_axis = field.left_axis(), field.up_axis()
    bottom = np.array([field.board_x, field.center_y, 0.0])
    w, h = style.board_width / 2.0, style.board_height
    _fill_polygon(img, cam, K, [bottom - w * s_axis, bottom + w * s_axis,
                                bottom + w * s_axis + h * t_axis, bottom - w * s_axis + h * t_axis], style.board_rgb)
    a = np.linspace(0.0, 2.0 * math.pi, 48, endpoint=False)
    circle = np.cos(a)[:, None] * s_axis + np.sin(a)[:, None] * t_axis
    centers = hole_centers(field, layout)
    for target, c in enumerate(centers):
        _fill_polygon(img, cam, K, c + hole_radius(target, field, layout) * circle, style.hole_rgb)
    off, on = np.asarray(ring_style.ring_off_rgb, np.float32), np.asarray(ring_style.ring_on_rgb, np.float32)
    for cell, c in enumerate(field.ring_centers()):
        m_per_px = float(np.linalg.norm(c - cam.t)) / K.fx  # 燈環那裡一個像素是幾 m
        width = max(1, round(ring_style.ring_width_m / m_per_px))
        pts = c + field.ring_radius * circle
        if cell == lit:
            color = off + brightness * (on - off)
            if ring_style.bloom_px > 0 and brightness > 0:  # 往外暈開：先畫一圈寬一點、暗一點的
                glow = 0.5 * color + 0.5 * np.asarray(style.board_rgb, np.float32)
                _draw_polyline(img, cam, K, pts, glow, width + 2 * round(ring_style.bloom_px))
            _draw_polyline(img, cam, K, pts, color, width)
        else:
            _draw_polyline(img, cam, K, pts, off, width)
    if markers:
        for c in centers:
            _draw_ball(img, cam, K, c, style.ball_radius, style.ball_rgb)
    return img


def _fill_polygon(img, cam, K, pts, rgb):
    """場地上的凸多邊形（N×3）投影到畫面上塗滿；在相機後面的部分切掉。"""
    pc = cam.to_camera(np.asarray(pts, dtype=float))
    clipped = []
    for a, b in zip(pc, np.roll(pc, -1, axis=0)):  # 用 z = _NEAR_Z 的平面切（Sutherland–Hodgman）
        if a[2] >= _NEAR_Z:
            clipped.append(a)
        if (a[2] >= _NEAR_Z) != (b[2] >= _NEAR_Z):
            clipped.append(a + (b - a) * (_NEAR_Z - a[2]) / (b[2] - a[2]))
    if len(clipped) < 3:
        return
    q = np.array(clipped)
    uv = np.stack([K.fx * q[:, 0] / q[:, 2] + K.cx, K.fy * q[:, 1] / q[:, 2] + K.cy], axis=1)
    uv = np.clip(uv, -1e5, 1e5)
    # 小數點後 4 位（shift=4）：遠處的洞只有幾個像素，四捨五入到整數會變形
    cv2.fillPoly(img, [np.round(uv * 16).astype(np.int32)], tuple(int(x) for x in rgb), lineType=cv2.LINE_AA, shift=4)


def _draw_polyline(img, cam, K, pts, rgb, thickness):
    """場地上的封閉曲線（N×3）畫成線；有一點在相機後面就不畫。"""
    u, v, z = cam.project(np.asarray(pts, dtype=float), K)
    if np.any(z < _NEAR_Z):
        return
    uv = np.clip(np.stack([u, v], axis=1), -1e5, 1e5)
    cv2.polylines(img, [np.round(uv * 16).astype(np.int32)], True, tuple(int(x) for x in rgb), int(thickness),
                  lineType=cv2.LINE_AA, shift=4)


def _draw_ball(img, cam, K, center, radius, rgb):
    """一顆有明暗的球（光從左上前方來），邊緣柔一點。"""
    u, v, z = cam.project(np.asarray(center, dtype=float)[None], K)
    if z[0] < _NEAR_Z:
        return
    u, v, r = float(u[0]), float(v[0]), K.fx * radius / float(z[0])
    u0, u1 = max(int(u - r) - 1, 0), min(int(u + r) + 2, K.width)
    v0, v1 = max(int(v - r) - 1, 0), min(int(v + r) + 2, K.height)
    if u0 >= u1 or v0 >= v1 or r < 1.0:
        return
    vs, us = np.mgrid[v0:v1, u0:u1].astype(np.float32)
    dx, dy = (us + 0.5 - u) / r, (vs + 0.5 - v) / r
    rr = dx * dx + dy * dy
    nz = np.sqrt(np.clip(1.0 - rr, 0.0, 1.0))
    light = np.array([-0.4, -0.5, 0.77], np.float32)
    shade = 0.35 + 0.65 * np.clip(dx * light[0] + dy * light[1] + nz * light[2], 0.0, 1.0)
    alpha = np.clip((1.0 - np.sqrt(rr)) * r + 0.5, 0.0, 1.0)[..., None]  # 邊緣 1 像素柔邊
    region = img[v0:v1, u0:u1].astype(np.float32)
    region += alpha * (shade[..., None] * np.asarray(rgb, np.float32) - region)
    img[v0:v1, u0:u1] = np.clip(region, 0, 255).astype(np.uint8)
