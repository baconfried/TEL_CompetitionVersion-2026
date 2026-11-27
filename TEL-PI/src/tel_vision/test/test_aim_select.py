import math
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from tel_vision.aim_select import (AimParams, AimSelector, BoardLayout, hole_centers, hole_radius, horizontal_yaw,
                                   target_cell)
from tel_vision.camera_model import CameraMount, CameraPose, Intrinsics
from tel_vision.led_rings import FieldGeometry
from tel_vision.yolo_detect import Detection

K = Intrinsics(fx=640.0, fy=640.0, cx=640.0, cy=360.0, width=1280, height=720)
FIELD = FieldGeometry()
MOUNT = CameraMount()
SHOOT = (7.5 - 2.95, 2.0)  # 上半場的射擊點（車子中心）
HOLE, TEL = 0, 1
NO_ORDER = AimParams(order_columns=False)  # 只靠位姿（11/19 以前的做法）


def pose(x, y, theta):
    return SimpleNamespace(x=x, y=y, theta=theta)


def facing(target, x=SHOOT[0], y=SHOOT[1]):
    """車子在 (x, y)、車頭對著目標格那一欄的位姿。"""
    c = hole_centers(FIELD)[target]
    return pose(x, y, math.atan2(c[1] - y, c[0] - x))


def detections_for(p, mount=MOUNT, skip=(), noise=0.0, rng=None, single_class=False):
    """照真的位姿畫出每個洞的偵測框（中心 = 洞的中心），skip 的洞不畫（被擋住）。"""
    cam = CameraPose.from_robot(p.x, p.y, p.theta, mount)
    u, v, z = cam.project(hole_centers(FIELD), K)
    dets = []
    for t in range(12):
        if t in skip or z[t] < 0.1 or not (0 <= u[t] < K.width and 0 <= v[t] < K.height):
            continue
        r = K.fx * hole_radius(t, FIELD) / z[t]
        du, dv = (rng.normal(0.0, noise, 2) if noise else (0.0, 0.0))
        cls = HOLE if single_class or t % 4 != 3 else TEL
        dets.append(Detection(u[t] + du - r, v[t] + dv - r, u[t] + du + r, v[t] + dv + r, 0.8, cls))
    return dets


def true_yaw(p, target, mount=MOUNT):
    """目標格相對相機朝的水平方向的方位角（往左為正）：roboRIO 的 AimHeadingTracker 要的值。"""
    cam = CameraPose.from_robot(p.x, p.y, p.theta, mount)
    c = hole_centers(FIELD)[target]
    return math.remainder(math.atan2(c[1] - cam.t[1], c[0] - cam.t[0]) - p.theta - math.radians(mount.yaw_deg),
                          2 * math.pi)


def test_target_cell():
    assert target_cell(0) == (0, 0)
    assert target_cell(3) == (0, 3)    # 左欄 TEL
    assert target_cell(6) == (1, 2)    # 中欄上排
    assert target_cell(11) == (2, 3)   # 右欄 TEL
    assert target_cell(12) is None and target_cell(-1) is None


def test_hole_centers_match_led_rings_and_lean_back():
    c = hole_centers(FIELD)
    np.testing.assert_allclose(c[[3, 7, 11]], FIELD.ring_centers())  # TEL 洞跟 LED 用的一樣
    assert c[0, 1] == pytest.approx(2.9) and c[4, 1] == pytest.approx(2.0) and c[8, 1] == pytest.approx(1.1)
    np.testing.assert_allclose(c[:3, 2], BoardLayout().row_heights)
    assert c[0, 0] < c[1, 0] < c[2, 0] < c[3, 0]  # 越高越後面（板子往後仰）
    assert c[3, 0] - 7.5 == pytest.approx(2.9 / math.tan(math.radians(85.0)))
    assert hole_radius(5, FIELD) == 0.20 and hole_radius(7, FIELD) == 0.10


def test_horizontal_yaw_without_pitch_is_atan():
    level = CameraMount(pitch_deg=0.0)
    for u, v in [(640.0, 360.0), (900.0, 100.0), (100.0, 700.0)]:
        assert horizontal_yaw(u, v, K, level) == pytest.approx(math.atan((K.cx - u) / K.fx))


@pytest.mark.parametrize('mount', [
    CameraMount(),
    CameraMount(pitch_deg=30.0, roll_deg=3.0),
    CameraMount(y=0.1, yaw_deg=4.0, pitch_deg=20.0, roll_deg=-2.0),
])
@pytest.mark.parametrize('target', [0, 3, 6, 11])
def test_horizontal_yaw_is_bearing_for_pitched_camera(mount, target):
    # 車頭對著中欄，看別欄的洞：仰著的相機的像素 → 水平方位角，跟場地上的真實方位一樣
    p = facing(5)
    cam = CameraPose.from_robot(p.x, p.y, p.theta, mount)
    u, v, _ = cam.project(hole_centers(FIELD)[target][None], K)
    assert horizontal_yaw(u[0], v[0], K, mount) == pytest.approx(true_yaw(p, target, mount), abs=1e-9)


def test_atan_formula_is_off_for_pitched_camera():
    # 為什麼不用 atan((cx − u) / fx)：仰 25° 時，偏離中間 17° 的 TEL 洞會少算約 3°
    p = facing(5)
    cam = CameraPose.from_robot(p.x, p.y, p.theta, MOUNT)
    u, v, _ = cam.project(hole_centers(FIELD)[3][None], K)
    naive = math.atan((K.cx - u[0]) / K.fx)
    assert math.degrees(true_yaw(p, 3) - naive) == pytest.approx(3.1, abs=0.3)


@pytest.mark.parametrize('target', range(12))
def test_found_every_target(target):
    p = facing(target)
    sel = AimSelector(FIELD, MOUNT)
    res = sel.measure(detections_for(p), K, p, target)
    assert res.status == 'found' and res.sent
    assert res.yaw == pytest.approx(true_yaw(p, target), abs=1e-6)
    assert res.pred_yaw == pytest.approx(res.yaw, abs=1e-6)
    assert len(res.matches) == 12 and res.score == 0.8
    assert res.shift == pytest.approx((0.0, 0.0), abs=1e-6)


@pytest.mark.parametrize('err_deg', [-4.5, -2.0, 1.0, 3.0, 4.5])
def test_heading_error_is_measured(err_deg):
    # 位姿說車頭朝中欄，其實多轉了 err_deg：整片洞一起偏，還是配對到對的洞，量到的是真的方位
    believed = facing(6)
    actual = pose(believed.x, believed.y, believed.theta + math.radians(err_deg))
    res = AimSelector(FIELD, MOUNT).measure(detections_for(actual), K, believed, 6)
    assert res.status == 'found'
    assert len(res.matches) == 12
    assert res.yaw == pytest.approx(true_yaw(actual, 6), abs=1e-6)
    assert res.pred_yaw == pytest.approx(true_yaw(believed, 6), abs=1e-6)
    # roboRIO 會修正這麼多（車子轉的時候裝在前面的相機也跟著移，所以不剛好是 err_deg）
    assert math.degrees(res.yaw - res.pred_yaw) == pytest.approx(-err_deg, abs=0.4)
    assert math.degrees(res.shift[0]) == pytest.approx(-err_deg, abs=0.4)


def test_position_error_and_noise():
    rng = np.random.default_rng(1)
    believed = facing(11)
    actual = pose(believed.x + 0.10, believed.y - 0.08, believed.theta + math.radians(1.5))
    for _ in range(20):
        res = AimSelector(FIELD, MOUNT).measure(detections_for(actual, noise=2.0, rng=rng), K, believed, 11)
        assert res.status == 'found'
        assert math.degrees(abs(res.yaw - true_yaw(actual, 11))) < 0.5  # 2 像素的雜訊約 0.2°


def test_occluded_target_uses_neighbors():
    believed = facing(7)
    actual = pose(believed.x, believed.y, believed.theta - math.radians(2.0))
    dets = detections_for(actual, skip=(7, 6))  # 目標格和下面那格被擋住
    res = AimSelector(FIELD, MOUNT).measure(dets, K, believed, 7)
    assert res.status == 'neighbors' and res.sent and res.score == 0.0
    assert math.degrees(abs(res.yaw - true_yaw(actual, 7))) < 0.05
    # 推出來的位置換回像素，在真的位置附近（畫除錯影像用）
    cam = CameraPose.from_robot(actual.x, actual.y, actual.theta, MOUNT)
    u, v, _ = cam.project(hole_centers(FIELD)[7][None], K)
    assert (res.u, res.v) == pytest.approx((u[0], v[0]), abs=1.5)
    off = AimSelector(FIELD, MOUNT, params=AimParams(use_neighbors=False)).measure(dets, K, believed, 7)
    assert off.status == 'not_found' and not off.sent


def test_too_few_holes():
    p = facing(6)
    only_target = detections_for(p, skip=[t for t in range(12) if t != 6])
    assert AimSelector(FIELD, MOUNT).measure(only_target, K, p, 6).status == 'few_matches'
    two_others = detections_for(p, skip=[t for t in range(12) if t not in (2, 10)])
    assert AimSelector(FIELD, MOUNT).measure(two_others, K, p, 6).status == 'not_found'


def test_class_must_match_hole_kind():
    # TEL 洞的框都標成九宮格的類別：TEL 洞配不到，九宮格照常
    p = facing(3)
    dets = [replace(d, cls=HOLE) for d in detections_for(p)]
    sel = AimSelector(FIELD, MOUNT)
    assert AimSelector(FIELD, MOUNT, params=NO_ORDER).measure(dets, K, p, 3).status == 'neighbors'
    # 照順序認欄（預設）：每欄最上面、比較小的框當成 TEL（11/20 實拍：tel-v1 常把中欄 TEL 標成九宮格）
    res = sel.measure(dets, K, p, 3)
    assert res.status == 'found' and res.ordered
    assert res.yaw == pytest.approx(true_yaw(p, 3), abs=1e-6)
    assert sel.measure(dets, K, p, 2).status == 'found'
    # 單一類別的模型（FRC 的 fuel）：兩種都設成 0
    single = AimSelector(FIELD, MOUNT, params=AimParams(hole_classes=(0,), tel_classes=(0,)))
    res = single.measure(detections_for(p, single_class=True), K, p, 3)
    assert res.status == 'found' and len(res.matches) == 12
    # 別的類別（例如 COCO 的人）不算
    assert sel.measure([replace(d, cls=5) for d in detections_for(p)], K, p, 3).status == 'no_detections'


def test_false_positives_do_not_move_target():
    rng = np.random.default_rng(3)
    p = facing(9)
    dets = detections_for(p)
    for _ in range(15):  # 畫面上亂放的框（球、對手的車）
        u, v = rng.uniform(0, 1280), rng.uniform(0, 720)
        dets.append(Detection(u - 15, v - 15, u + 15, v + 15, 0.5, int(rng.integers(0, 2))))
    res = AimSelector(FIELD, MOUNT).measure(dets, K, p, 9)
    assert res.status == 'found'
    assert res.yaw == pytest.approx(true_yaw(p, 9), abs=1e-6)


def test_no_pose_out_of_view_no_detections():
    sel = AimSelector(FIELD, MOUNT)
    p = facing(6)
    assert sel.measure(detections_for(p), K, None, 6).status == 'no_pose'
    away = pose(p.x, p.y, math.pi)  # 背對板子
    assert sel.measure(detections_for(p), K, away, 6).status == 'out_of_view'
    assert sel.measure([], K, p, 6).status == 'no_detections'
    with pytest.raises(ValueError):
        sel.measure([], K, p, 12)


def test_to_dict():
    p = facing(6)
    d = AimSelector(FIELD, MOUNT).measure(detections_for(p), K, p, 6).to_dict()
    assert d['status'] == 'found' and d['target'] == 6 and d['matched'] == 12
    assert set(d) >= {'yaw', 'uv', 'score', 'pred_yaw', 'pred_uv', 'shift_deg'}
    assert d['alt_matched'] == 12
    assert AimSelector(FIELD, MOUNT).measure([], K, None, 6).to_dict() == {'status': 'no_pose', 'target': 6, 'matched': 0,
                                                                         'alt_matched': 0}


@pytest.mark.parametrize('err_deg', [-9.0, 8.0])
def test_large_heading_error_is_not_matched_to_wrong_column(err_deg):
    # 超過 max_shift_deg（5°）：不配，不會把隔壁欄（約 17° 外）當成目標格；平移不限制時整片都對得上 → inconsistent
    believed = facing(6)
    actual = pose(believed.x, believed.y, believed.theta + math.radians(err_deg))
    res = AimSelector(FIELD, MOUNT, params=NO_ORDER).measure(detections_for(actual), K, believed, 6)
    assert not res.sent and res.status == 'inconsistent' and res.alt_matched == 12
    # 照順序認欄（預設）：三欄都看得到，認得對，送真的方位
    res = AimSelector(FIELD, MOUNT).measure(detections_for(actual), K, believed, 6)
    assert res.status == 'found' and res.ordered
    assert res.yaw == pytest.approx(true_yaw(actual, 6), abs=1e-6)


@pytest.mark.parametrize('believed_target, actual_target', [(11, 6), (10, 5), (3, 6), (6, 2), (9, 5)])
def test_heading_off_by_one_column_is_inconsistent(believed_target, actual_target):
    # 11/18 實測：fake_rio 說車頭對著右欄（瞄右欄 TEL），實車對著中欄 → 整片洞錯開一欄，8 個對得上、平移又在 5° 內，
    # 原本會把中欄 TEL 當成右欄 TEL 送出去。現在要不送
    actual = facing(actual_target)
    believed = facing(believed_target)
    res = AimSelector(FIELD, MOUNT, params=NO_ORDER).measure(detections_for(actual), K, believed, believed_target)
    assert not res.sent and res.status == 'inconsistent'
    assert res.alt_matched > len(res.matches) + AimParams().alias_margin
    # 照順序認欄（預設）：送的是 believed_target 那一格真的方位，不是隔壁欄
    res = AimSelector(FIELD, MOUNT).measure(detections_for(actual), K, believed, believed_target)
    assert res.status == 'found' and res.ordered
    assert res.yaw == pytest.approx(true_yaw(actual, believed_target), abs=1e-6)


def test_alias_check_keeps_occlusion_and_false_positives():
    # 位姿對的時候：擋住一半的洞、再加一堆亂框（球、對手），還是要送
    rng = np.random.default_rng(7)
    p = facing(5)
    dets = detections_for(p, skip=(0, 1, 2, 4, 8))
    for _ in range(15):
        u, v = rng.uniform(0, 1280), rng.uniform(0, 720)
        dets.append(Detection(u - 15, v - 15, u + 15, v + 15, 0.5, int(rng.integers(0, 2))))
    res = AimSelector(FIELD, MOUNT).measure(dets, K, p, 5)
    assert res.status == 'found'
    assert res.yaw == pytest.approx(true_yaw(p, 5), abs=1e-6)
    assert res.alt_matched <= len(res.matches) + AimParams().alias_margin


# ---------------- 2026/11/19：照左中右順序認欄 ----------------
REAL_MOUNT = CameraMount(x=0.18, z=0.467, pitch_deg=26.0)  # 11/18 實量（led_detector.yaml）


def test_slip_case_1118_is_identified():
    # 11/18 實測：里程計說在 (4.437, 1.993)，其實打滑停在 (4.116, 1.322)（右 68 cm、短 33 cm）。只靠位姿 → 不送；
    # 照順序認欄 → 中欄的洞，方位是真的
    believed = pose(4.437, 1.993, math.radians(0.44))
    for th in (-3.0, 0.0, 2.0):
        actual = pose(4.116, 1.322, math.radians(th))
        dets = detections_for(actual, mount=REAL_MOUNT)
        old = AimSelector(FIELD, REAL_MOUNT, params=NO_ORDER).measure(dets, K, believed, 5)
        assert not old.sent
        res = AimSelector(FIELD, REAL_MOUNT).measure(dets, K, believed, 5)
        assert res.status == 'found' and res.ordered
        assert res.yaw == pytest.approx(true_yaw(actual, 5, REAL_MOUNT), abs=1e-6)


@pytest.mark.parametrize('target', [1, 5, 7, 9, 11])
@pytest.mark.parametrize('dy', [-0.9, -0.7, -0.5, -0.3, 0.3, 0.5, 0.7])
@pytest.mark.parametrize('dx', [-0.33, 0.0, 0.2])
def test_position_error_never_aims_at_wrong_column(target, dy, dx):
    # 只靠位姿時：左右偏 0.7 m 以上加上前後誤差會配到隔壁欄。照順序認欄：送的話一定是目標那一欄
    believed = pose(4.45, 2.0, 0.0)
    actual = pose(4.45 + dx, 2.0 + dy, 0.0)
    res = AimSelector(FIELD, REAL_MOUNT).measure(detections_for(actual, mount=REAL_MOUNT), K, believed, target)
    assert res.sent
    if res.status == 'found':
        assert res.yaw == pytest.approx(true_yaw(actual, target, REAL_MOUNT), abs=1e-6)
    else:  # 目標格照位姿推到畫面外：用鄰居推，還是在對的那一欄附近
        assert math.degrees(abs(res.yaw - true_yaw(actual, target, REAL_MOUNT))) < 5.0


def test_second_half_far_column_is_identified():
    # 下半場站我方（右）欄前、打對面（左）欄：欄距 16°、14.5° 不一樣，照樣認得出
    believed = pose(4.45, 1.10, 0.0)
    for dy in (-0.3, 0.3, 0.6):
        actual = pose(4.30, 1.10 + dy, math.radians(2.0))
        dets = detections_for(actual, mount=REAL_MOUNT)
        for target in (1, 9):
            res = AimSelector(FIELD, REAL_MOUNT).measure(dets, K, believed, target)
            assert res.status == 'found' and res.ordered
            assert res.yaw == pytest.approx(true_yaw(actual, target, REAL_MOUNT), abs=1e-6)


def test_hidden_column_falls_back_to_pose():
    # 一整欄被擋住（對手、球）：只剩兩群，認不出順序 → 照原本只靠位姿的做法
    p = facing(5)
    dets = detections_for(p, skip=(8, 9, 10))
    res = AimSelector(FIELD, MOUNT).measure(dets, K, p, 5)
    assert not res.ordered and res.status == 'found'
    assert res.yaw == pytest.approx(true_yaw(p, 5), abs=1e-6)


def test_false_positive_in_a_column_falls_back_to_pose():
    # 誤框（球）落在某一欄裡（那欄變 4 個框）或自成一群（變四群）：不照順序認，照原本的做法
    p = facing(6)
    dets = detections_for(p)
    cam = CameraPose.from_robot(p.x, p.y, p.theta, MOUNT)
    u, v, _ = cam.project(hole_centers(FIELD), K)
    in_column = Detection(u[5] - 10, v[5] + 60, u[5] + 10, v[5] + 80, 0.5, HOLE)
    far_side = Detection(10, 650, 40, 680, 0.5, HOLE)
    for extra in (in_column, far_side):
        res = AimSelector(FIELD, MOUNT).measure(dets + [extra], K, p, 6)
        assert not res.ordered and res.status == 'found'
        assert res.yaw == pytest.approx(true_yaw(p, 6), abs=1e-6)


def test_ordered_flag_in_debug_dict():
    p = facing(6)
    assert AimSelector(FIELD, MOUNT).measure(detections_for(p), K, p, 6).to_dict()['ordered'] is True
    assert 'ordered' not in AimSelector(FIELD, MOUNT, params=NO_ORDER).measure(detections_for(p), K, p, 6).to_dict()


# ---------------- 2026/11/20：TEL 被標成九宮格類別（練習日實拍）----------------
def test_center_tel_labelled_as_hole_is_still_ordered():
    # 中欄 TEL 被標成九宮格：原本那一欄變 4 個九宮格框、整張認不出來；現在最上面比較小的那個當 TEL
    believed = pose(4.45, 2.0, 0.0)
    actual = pose(4.12, 1.32, math.radians(1.0))
    dets = detections_for(actual, mount=REAL_MOUNT)
    cam = CameraPose.from_robot(actual.x, actual.y, actual.theta, REAL_MOUNT)
    u, v, _ = cam.project(hole_centers(FIELD), K)
    center_tel = min(range(len(dets)), key=lambda i: math.hypot(dets[i].u - u[7], dets[i].v - v[7]))
    dets[center_tel] = replace(dets[center_tel], cls=HOLE)
    for target in (5, 7):
        res = AimSelector(FIELD, REAL_MOUNT).measure(dets, K, believed, target)
        assert res.status == 'found' and res.ordered
        assert res.yaw == pytest.approx(true_yaw(actual, target, REAL_MOUNT), abs=1e-6)


def test_tel_box_duplicated_as_hole_is_dropped():
    # 同一個 TEL 洞同時有 TEL 框和九宮格框（IoU 高）：九宮格那個拿掉，照樣認得出順序
    p = facing(6)
    dets = detections_for(p)
    tel = [d for d in dets if d.cls == TEL]
    dets += [replace(t, cls=HOLE, score=0.5) for t in tel]
    res = AimSelector(FIELD, MOUNT).measure(dets, K, p, 6)
    assert res.status == 'found' and res.ordered
    assert res.yaw == pytest.approx(true_yaw(p, 6), abs=1e-6)


def test_missing_grid_hole_still_identifies_tel():
    # 一欄漏了一個九宮格洞（只剩 2 個＋TEL）：那欄不認排，但 TEL 還是認得；其他兩欄完整
    p = facing(7)
    dets = detections_for(p, skip=(4,))
    res = AimSelector(FIELD, MOUNT).measure(dets, K, p, 7)
    assert res.status == 'found' and res.ordered
    assert res.yaw == pytest.approx(true_yaw(p, 7), abs=1e-6)
    assert {7, 3, 11} <= set(res.matches)  # 三個 TEL 都配到


def test_four_boxes_in_a_column_means_top_is_tel():
    # 中欄 TEL 被標成九宮格、框又跟九宮格一樣大（燈環亮、框到外圈）：一欄 4 個框，最上面就是 TEL
    p = facing(6)
    dets = detections_for(p)
    cam = CameraPose.from_robot(p.x, p.y, p.theta, MOUNT)
    u, v, _ = cam.project(hole_centers(FIELD), K)
    i = min(range(len(dets)), key=lambda k: math.hypot(dets[k].u - u[7], dets[k].v - v[7]))
    d = dets[i]
    w = (d.x2 - d.x1)  # 放大到兩倍寬：大小看不出來是 TEL
    dets[i] = replace(d, x1=d.x1 - w / 2, x2=d.x2 + w / 2, y1=d.y1 - w / 2, y2=d.y2 + w / 2, cls=HOLE)
    for target in (6, 7):
        res = AimSelector(FIELD, MOUNT).measure(dets, K, p, target)
        assert res.status == 'found' and res.ordered
        assert res.matches[7] == i
        assert res.yaw == pytest.approx(true_yaw(p, target), abs=1e-6)
