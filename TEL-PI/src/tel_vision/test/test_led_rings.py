import json
import math

import numpy as np
import pytest

from tel_vision.camera_model import CameraMount, CameraPose, Intrinsics
from tel_vision.led_rings import FieldGeometry, LedFrameJudge, LedParams, redness, ring_outline, ring_rois
from tel_vision.synthetic import SceneStyle, render_rings
from tel_vision_bridge.pose_buffer import Pose2D

K = Intrinsics(640.0, 640.0, 640.0, 360.0, 1280, 720)  # D455 彩色 1280×720 大約的內參
FIELD = FieldGeometry()
MOUNT = CameraMount()
PARAMS = LedParams()

# (x, y, θ)：兩個起始框、上半場射擊點（中間點）、下半場射擊點（左欄、右欄正前方）
START_RIGHT = (0.30, 0.30, 0.0)
START_LEFT = (0.30, 3.70, 0.0)
CENTER_SHOOT = (4.55, 2.0, 0.0)
SIDE_LEFT_SHOOT = (4.55, 2.9, 0.0)
SIDE_RIGHT_SHOOT = (4.55, 1.1, 0.0)


def facing(pose, cell):
    """站在 pose 的位置、車頭朝某一欄的 TEL 洞。"""
    c = FIELD.ring_centers()[cell]
    return pose[0], pose[1], math.atan2(c[1] - pose[1], c[0] - pose[0])


def frame(pose, lit, mount=MOUNT, style=SceneStyle(), brightness=1.0, seed=0):
    cam = CameraPose.from_robot(*pose, mount)
    return render_rings(cam, K, FIELD, lit, style, brightness, np.random.default_rng(seed))


def evaluate(img, pose, yaw_rate=0.0):
    return LedFrameJudge(FIELD, MOUNT, PARAMS).evaluate(img, K, Pose2D(0.0, *pose), yaw_rate)


def test_ring_centers_follow_tel_rio_field():
    c = FIELD.ring_centers()
    lean = 2.9 / math.tan(math.radians(85.0))
    assert lean == pytest.approx(0.254, abs=0.001)  # 板子往後仰：TEL 洞比底邊後退約 0.25 m
    assert c[:, 0] == pytest.approx([7.5 + lean] * 3)
    assert c[:, 1] == pytest.approx([2.9, 2.0, 1.1])  # 0 = 左欄（+y）
    assert c[:, 2] == pytest.approx([2.9] * 3)
    point, normal = FIELD.plane()
    assert (c - point) @ normal == pytest.approx([0.0] * 3, abs=1e-12)  # 洞中心在板面上
    assert 2 * PARAMS.roi_outer_m < FIELD.column_spacing  # 三個 ROI 不重疊


@pytest.mark.parametrize('spot', [START_RIGHT, START_LEFT, CENTER_SHOOT, SIDE_LEFT_SHOOT, SIDE_RIGHT_SHOOT])
@pytest.mark.parametrize('cell', [0, 1, 2])
def test_rois_in_view_at_start_and_shooting_points(spot, cell):
    pose = facing(spot, cell)
    rois = ring_rois(CameraPose.from_robot(*pose, MOUNT), K, FIELD, PARAMS)
    assert rois is not None
    assert rois[0].u < rois[1].u < rois[2].u  # 左欄在畫面左邊
    for r in rois:
        assert 20 < r.radius_px < 80


def test_rois_out_of_view():
    x, y, _ = CENTER_SHOOT
    assert ring_rois(CameraPose.from_robot(x, y, math.pi, MOUNT), K, FIELD, PARAMS) is None  # 背對板子
    assert ring_rois(CameraPose.from_robot(x, y, math.radians(60), MOUNT), K, FIELD, PARAMS) is None  # 右欄出了畫面
    res = evaluate(frame((x, y, math.radians(60)), 1), (x, y, math.radians(60)))
    assert res.status == 'out_of_view' and not res.evaluated


def test_redness():
    px = np.array([[[255, 40, 30], [200, 200, 200], [10, 50, 20], [0, 0, 0]]], np.uint8)
    assert redness(px).tolist() == [[215, 0, 0, 0]]


@pytest.mark.parametrize('spot', [START_RIGHT, START_LEFT, CENTER_SHOOT, SIDE_RIGHT_SHOOT])
@pytest.mark.parametrize('lit', [0, 1, 2])
def test_votes_for_lit_ring(spot, lit):
    pose = facing(spot, 1)
    res = evaluate(frame(pose, lit), pose)
    assert (res.status, res.vote, res.ballot) == ('vote', lit, lit)
    scores = [m.score for m in res.measures]
    assert scores[lit] > 2 * max(s for i, s in enumerate(scores) if i != lit)
    assert math.hypot(*res.measures[lit].offset) < 0.03


def test_no_lit_ring_or_dark_moment_is_dim():
    assert evaluate(frame(CENTER_SHOOT, None), CENTER_SHOOT).status == 'dim'
    res = evaluate(frame(CENTER_SHOOT, 1, brightness=0.0), CENTER_SHOOT)  # PWM 拍到暗的瞬間
    assert (res.status, res.vote, res.ballot) == ('dim', None, None)
    assert res.evaluated  # 佔投票的一個位子（棄權）


def test_two_lit_rings_is_unclear():
    img = np.maximum(frame(CENTER_SHOOT, 0), frame(CENTER_SHOOT, 2, seed=1))
    res = evaluate(img, CENTER_SHOOT)
    assert (res.status, res.vote) == ('unclear', None)


def test_warm_light_on_whole_board():
    # 整片板子偏紅（R − max(G, B) 到處都是 20）：減掉背景後不會當成亮燈；亮的那一個照樣認得出來
    warm = SceneStyle(tint_rgb=(30, 12, 0))
    assert redness(frame(CENTER_SHOOT, None, style=warm)[:50, :50]).mean() > 15
    assert evaluate(frame(CENTER_SHOOT, None, style=warm), CENTER_SHOOT).vote is None
    assert evaluate(frame(CENTER_SHOOT, 2, style=warm), CENTER_SHOOT).vote == 2


def test_white_light_in_another_roi_is_ignored():
    img = frame(CENTER_SHOOT, 1)
    r = evaluate(img, CENTER_SHOOT).rois[0]
    img[int(r.v) - 25:int(r.v) - 10, int(r.u) + 10:int(r.u) + 30] = 255  # 左欄 ROI 裡一塊白光（會場的燈）
    assert evaluate(img, CENTER_SHOOT).vote == 1


def test_red_light_outside_rois_is_ignored():
    img = frame(CENTER_SHOOT, 2)
    r = evaluate(img, CENTER_SHOOT).rois[1]
    v = int(r.v - 2.5 * r.radius_px)  # 中欄 TEL 洞上方，ROI 外面
    img[v - 10:v + 10, int(r.u) - 10:int(r.u) + 10] = (255, 0, 0)
    assert evaluate(img, CENTER_SHOOT).vote == 2


def test_red_blob_at_roi_edge_is_off_center():
    # 沒有燈亮，左欄 ROI 邊上有一塊紅光：夠亮也不投（紅光中心離燈環中心太遠）
    img = frame(CENTER_SHOOT, None)
    r = evaluate(img, CENTER_SHOOT).rois[0]
    u, v = int(r.u + 0.8 * r.radius_px), int(r.v)
    img[v - 6:v + 6, u - 6:u + 6] = (255, 30, 30)
    res = evaluate(img, CENTER_SHOOT)
    assert (res.status, res.vote) == ('off_center', None)
    assert res.ballot == 'off_center'  # 投票時算「ROI 對不準」（led_voter.OFF_CENTER）


@pytest.mark.parametrize('spot, du, dv, size', [
    (START_RIGHT, 0.4, 0.0, 4), (START_RIGHT, 0.35, 0.2, 8), (START_RIGHT, -0.3, 0.0, 14),
    (CENTER_SHOOT, 0.35, 0.2, 8), (CENTER_SHOOT, -0.3, 0.0, 14)])
def test_red_blob_that_is_not_a_ring_is_not_ring(spot, du, dv, size):
    # 沒有燈亮，左欄 ROI 的環形裡一塊實心的紅色（不是一圈）：夠亮、紅光中心也在 max_offset_m 內，原本會投左欄
    # （11/18、11/20 LED 全暗時投了左欄 1 秒多）；要是 not_ring（棄權）
    img = frame(spot, None)
    r = evaluate(img, spot).rois[0]
    u, v = int(r.u + du * r.radius_px), int(r.v + dv * r.radius_px)
    img[v - size // 2:v + size // 2 + 1, u - size // 2:u + size // 2 + 1] = (220, 30, 30)
    res = evaluate(img, spot)
    assert (res.status, res.vote, res.ballot) == ('not_ring', None, None)


@pytest.mark.parametrize('spot', [START_RIGHT, START_LEFT, CENTER_SHOOT])
def test_lit_ring_is_a_hollow_full_circle(spot):
    res = evaluate(frame(spot, 0), spot)
    m = res.measures[0]
    assert m.coverage == 1.0 and m.center_fill == 0.0
    d = res.to_dict()
    assert d['coverage'][0] == 1.0 and d['center_fill'][0] == 0.0


def test_small_camera_yaw_error_still_votes():
    # 相機實際往左偏 1°（config 寫 0°）：射擊點那邊偏約 6 cm，還在 max_offset_m 內
    for lit in range(3):
        assert evaluate(frame(CENTER_SHOOT, lit, mount=CameraMount(yaw_deg=1.0)), CENTER_SHOOT).vote == lit


@pytest.mark.parametrize('yaw', [-5.0, -3.0, 3.0, 5.0])
@pytest.mark.parametrize('spot', [START_RIGHT, START_LEFT, CENTER_SHOOT])
def test_large_camera_yaw_error_never_votes_wrong(yaw, spot):
    # 相機偏 3–5°：亮的燈偏出自己的 ROI、一部分落到隔壁格的 ROI，紅光中心在 ROI 邊上 → 不投，不會投錯格
    pose = facing(spot, 1)
    for lit in range(3):
        res = evaluate(frame(pose, lit, mount=CameraMount(yaw_deg=yaw)), pose)
        assert res.vote in (None, lit)


def test_turning_and_no_pose_are_not_judged():
    img = frame(CENTER_SHOOT, 1)
    assert evaluate(img, CENTER_SHOOT, yaw_rate=1.5).status == 'turning'
    assert evaluate(img, CENTER_SHOOT, yaw_rate=-1.5).status == 'turning'
    assert evaluate(img, CENTER_SHOOT, yaw_rate=0.9).vote == 1
    for pose, w in [(None, None), (Pose2D(0.0, *CENTER_SHOOT), None)]:
        res = LedFrameJudge().evaluate(img, K, pose, w)
        assert res.status == 'no_pose' and not res.evaluated


def test_debug_dict_is_json():
    res = evaluate(frame(CENTER_SHOOT, 0), CENTER_SHOOT)
    d = json.loads(json.dumps(res.to_dict()))
    assert d['status'] == 'vote' and d['vote'] == 0
    assert len(d['scores']) == 3 and len(d['offsets']) == 3 and len(d['rois']) == 3
    assert 3.5 < d['range'] < 4.5
    assert json.loads(json.dumps(evaluate(frame(CENTER_SHOOT, 0), CENTER_SHOOT, 2.0).to_dict())) == {
        'status': 'turning', 'vote': None}


def test_ring_outline_surrounds_roi_center():
    cam = CameraPose.from_robot(*CENTER_SHOOT, MOUNT)
    roi = ring_rois(cam, K, FIELD, PARAMS)[2]
    pts = ring_outline(cam, K, FIELD, 2, PARAMS.roi_outer_m)
    assert pts.shape == (32, 2)
    assert pts[:, 0].min() < roi.u < pts[:, 0].max()
    assert pts[:, 1].min() < roi.v < pts[:, 1].max()
    assert roi.u0 <= pts[:, 0].min() and pts[:, 0].max() <= roi.u1


@pytest.mark.parametrize('pose', [(5.18, 6.93, -0.40), (4.72, 5.03, -0.17), (-0.6, 2.0, 0.0), (5.6, 2.0, 0.0)])
def test_pose_outside_work_area_is_not_judged(pose):
    # 11/20 rosbag：手動開、里程計跑到作業區外，ROI 落到隔壁場地亮著的燈環上投了票。位姿在作業區外 → off_field（不算）
    res = evaluate(frame(CENTER_SHOOT, 0), pose)
    assert (res.status, res.evaluated) == ('off_field', False)


def test_pose_at_work_area_edge_is_judged():
    res = evaluate(frame((4.9, 2.0, 0.0), 1), (4.9, 2.0, 0.0))
    assert res.status == 'vote' and res.vote == 1
