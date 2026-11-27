"""render_board（fake_camera 的 scene:=board）：洞、球畫在對的地方；led_detector 在這種畫面上也判斷得出來。"""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from tel_vision.aim_select import hole_centers
from tel_vision.camera_model import CameraMount, CameraPose, Intrinsics
from tel_vision.led_rings import FieldGeometry, LedFrameJudge
from tel_vision.synthetic import BoardStyle, render_board

K = Intrinsics(fx=640.0, fy=640.0, cx=640.0, cy=360.0, width=1280, height=720)
FIELD = FieldGeometry()
MOUNT = CameraMount()


def cam_at(x, y, theta):
    return CameraPose.from_robot(x, y, theta, MOUNT)


def test_balls_holes_and_rings_are_where_projected():
    cam = cam_at(4.55, 2.0, 0.0)
    style = BoardStyle()
    img = render_board(cam, K, FIELD, lit=2, markers=True)
    u, v, _ = cam.project(hole_centers(FIELD), K)
    for t in range(12):  # 球的中心是黃色
        r, g, b = img[int(v[t]), int(u[t])].astype(int)
        assert r > 150 and g > 120 and b < 60, (t, (r, g, b))
    # 九宮格洞（40 cm）裡、球（15 cm）外面是洞的顏色
    cu, cv, _ = cam.project((hole_centers(FIELD)[5] + 0.15 * FIELD.left_axis())[None], K)
    assert tuple(img[int(cv[0]), int(cu[0])]) == style.hole_rgb
    # 亮的燈環（右欄 TEL）是紅的，沒亮的不是
    for cell, lit in ((2, True), (0, False)):
        p = FIELD.ring_centers()[cell] + FIELD.ring_radius * FIELD.left_axis()
        ru, rv, _ = cam.project(p[None], K)
        r, g, b = img[int(round(rv[0])), int(round(ru[0]))].astype(int)
        assert (r - max(g, b) > 100) == lit, (cell, (r, g, b))


@pytest.mark.parametrize('markers', [False, True])
@pytest.mark.parametrize('lit', [0, 1, 2])
def test_led_judge_works_on_board_scene(lit, markers):
    judge = LedFrameJudge(FIELD, MOUNT)
    for x, theta in ((4.55, 0.0), (2.5, 0.05)):  # 射擊點、開車途中
        img = render_board(cam_at(x, 2.0, theta), K, FIELD, lit, markers=markers)
        res = judge.evaluate(img, K, SimpleNamespace(x=x, y=2.0, theta=theta), 0.0)
        assert res.status == 'vote' and res.vote == lit, (x, res.status, res.vote)


def test_dark_frame_and_facing_away():
    judge = LedFrameJudge(FIELD, MOUNT)
    img = render_board(cam_at(4.55, 2.0, 0.0), K, FIELD, 1, brightness=0.0)  # PWM 拍到暗的瞬間
    assert judge.evaluate(img, K, SimpleNamespace(x=4.55, y=2.0, theta=0.0), 0.0).status == 'dim'
    img = render_board(cam_at(4.55, 2.0, math.pi), K, FIELD, 1, markers=True)  # 背對板子：整張是背景
    assert (img == np.asarray(BoardStyle().backdrop_rgb, np.uint8)).all()
