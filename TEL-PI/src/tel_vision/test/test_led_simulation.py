"""整趟模擬：從右側起始框開到上半場射擊點，每秒 30 張合成影像，跑完整個判斷流程（PoseBuffer 內插、角速度、
ROI、分數、投票、到 AIM 固定）。看判斷對不對、多快判斷出來，而且任何時候都不能判斷錯。"""

import math

import numpy as np
import pytest

from tel_vision.camera_model import CameraMount, CameraPose, Intrinsics
from tel_vision.led_rings import FieldGeometry, LedFrameJudge, LedParams
from tel_vision.led_voter import LedMatchState
from tel_vision.synthetic import SceneStyle, render_rings
from tel_vision_bridge.pose_buffer import PoseBuffer

K = Intrinsics(640.0, 640.0, 640.0, 360.0, 1280, 720)
FIELD = FieldGeometry()
START = (0.30, 0.30)  # 右側起始框
SHOOT = (4.55, 2.0)   # 上半場射擊點（中間點）
WAIT_SEC = 0.3        # 開賽（LED 亮）後多久開始開
DRIVE_SEC = 2.5       # 開到射擊點要多久（中段最快約 2.7 m/s）
TURN_SEC = 0.25       # 一開始就把車頭轉向第一格（轉 17° 時最快約 1.8 rad/s）
ARRIVE = WAIT_SEC + DRIVE_SEC


def smoothstep(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * (3.0 - 2.0 * s)


def robot_pose(t, heading):
    s = smoothstep((t - WAIT_SEC) / DRIVE_SEC)
    return (START[0] + (SHOOT[0] - START[0]) * s,
            START[1] + (SHOOT[1] - START[1]) * s,
            heading * smoothstep((t - WAIT_SEC) / TURN_SEC))


def draw_red_ball(img, cam, center, radius, rgb=(200, 30, 30)):
    """場地上 center（m）、半徑 radius（m）的紅色球（實心圓，不在板面上）畫到影像上。"""
    u, v, z = cam.project(np.array([center]), K)
    if z[0] < 0.1:
        return
    r = K.fx * radius / z[0]
    u0, u1 = max(0, math.floor(u[0] - r - 1)), min(K.width, math.ceil(u[0] + r + 2))
    v0, v1 = max(0, math.floor(v[0] - r - 1)), min(K.height, math.ceil(v[0] + r + 2))
    if u0 >= u1 or v0 >= v1:
        return
    vs, us = np.mgrid[v0:v1, u0:u1]
    a = np.clip(r + 0.5 - np.hypot(us - u[0], vs - v[0]), 0.0, 1.0)[..., None]
    reg = img[v0:v1, u0:u1].astype(np.float32)
    img[v0:v1, u0:u1] = (reg + a * (np.asarray(rgb, np.float32) - reg)).astype(np.uint8)


def run_match(lit, real_mount=CameraMount(), style=SceneStyle(), dark_fraction=0.0, stamp_error=0.0,
              until=4.0, seed=0, red_ball=None):
    """跑一場，回傳 (state, [(影像時間, 狀態, 那時要送的值), …])。

    real_mount：相機實際的位置和角度（led_detector 用的是 config 的 CameraMount()）。
    stamp_error：影像時間戳的誤差（秒）。dark_fraction：PWM 拍到暗的瞬間的比例。
    red_ball：(x, y, z, 半徑)，畫面上多一顆不是燈環的紅色球。
    """
    rng = np.random.default_rng(seed)
    judge = LedFrameJudge(FIELD, CameraMount(), LedParams())
    state = LedMatchState()
    state.on_match_id(1)
    state.on_phase('DRIVE')
    poses = PoseBuffer()
    c = FIELD.ring_centers()[1 if lit is None else lit]
    heading = math.atan2(c[1] - SHOOT[1], c[0] - SHOOT[0])  # 車頭轉向亮燈那一欄
    pose_times = np.arange(0.0, until + 0.2, 0.02)  # roboRIO 50 Hz
    k = 0
    history = []
    for t in np.arange(0.0, until, 1.0 / 30.0):
        while k < len(pose_times) and pose_times[k] <= t + 0.03:  # 處理影像時，位姿已經收到拍照後 30 ms
            poses.add(pose_times[k], *robot_pose(pose_times[k], heading))
            k += 1
        if t >= ARRIVE and state.phase != 'AIM':
            state.on_phase('AIM')
        if not state.judging:
            continue
        cam = CameraPose.from_robot(*robot_pose(t, heading), real_mount)
        img = render_rings(cam, K, FIELD, lit, style, 0.0 if rng.random() < dark_fraction else 1.0, rng)
        if red_ball is not None:
            draw_red_ball(img, cam, red_ball[:3], red_ball[3])
        ts = t + stamp_error
        res = judge.evaluate(img, K, poses.interpolate(ts), poses.yaw_rate(ts))
        if res.evaluated:
            state.add(res.ballot)
        history.append((t, res.status, state.designated))
    return state, history


def first_time(history, value):
    return next((t for t, _, d in history if d == value), None)


@pytest.mark.parametrize('lit', [0, 1, 2])
def test_decides_before_arriving(lit):
    state, history = run_match(lit)
    assert all(d in (-1, lit) for _, _, d in history)  # 任何時候都沒有判斷錯
    assert first_time(history, lit) < 0.5  # 起始框就看得出來
    assert state.frozen and state.designated == lit  # 到 AIM 固定
    assert history[-1][0] == pytest.approx(ARRIVE, abs=0.04)  # 固定之後不再處理影像


def test_fast_turn_frames_are_skipped():
    _, history = run_match(0)
    statuses = [s for _, s, _ in history]
    assert 'turning' in statuses
    assert statuses.count('vote') > 0.8 * len(statuses)


def test_pwm_dark_frames_and_stamp_error():
    # 一半的幀拍到暗的瞬間，影像時間戳差 20 ms，整片板子偏紅
    state, history = run_match(2, style=SceneStyle(tint_rgb=(25, 10, 0)), dark_fraction=0.5, stamp_error=0.02, seed=3)
    assert all(d in (-1, 2) for _, _, d in history)
    assert first_time(history, 2) < 1.5
    assert state.designated == 2


def test_no_led_stays_unknown_and_keeps_voting_at_aim():
    state, history = run_match(None)
    assert all(d == -1 for _, _, d in history)
    assert {s for _, s, _ in history} <= {'dim', 'turning'}
    assert state.judging and not state.frozen  # 到 AIM 還沒判斷出來：繼續看
    assert history[-1][0] > ARRIVE + 1.0


@pytest.mark.parametrize('yaw', [-2.0, 2.0])
def test_camera_yaw_error_2_deg_decides_closer(yaw):
    # 相機實際偏 2°（config 寫 0°）：遠處紅光偏離太多不投，開近了才判斷得出來，但不會判斷錯
    state, history = run_match(0, real_mount=CameraMount(yaw_deg=yaw), until=4.5)
    assert all(d in (-1, 0) for _, _, d in history)
    assert state.designated == 0
    assert first_time(history, 0) > 0.5


@pytest.mark.parametrize('yaw', [-5.0, 5.0])
@pytest.mark.parametrize('lit', [0, 1, 2])
def test_camera_yaw_error_5_deg_never_wrong(yaw, lit):
    # 偏 5°：整趟都不投（或投對），不會判斷錯
    _, history = run_match(lit, real_mount=CameraMount(yaw_deg=yaw), until=3.5)
    assert all(d in (-1, lit) for _, _, d in history)


@pytest.mark.parametrize('yaw', [-6.5, 6.5])
@pytest.mark.parametrize('lit', [0, 1, 2])
def test_camera_yaw_error_6_5_deg_taken_back_before_aim(yaw, lit):
    # 偏 6.5°：起始框那幾幀亮的燈落在隔壁格的 ROI 中間，可能先判斷錯；開近了變成 off_center，到射擊點之前收回成 −1
    state, history = run_match(lit, real_mount=CameraMount(yaw_deg=yaw), until=3.5)
    assert all(d in (-1, lit) for t, _, d in history if t >= ARRIVE - 1.0)
    assert state.designated in (-1, lit)


@pytest.mark.parametrize('cell', [0, 1, 2])
@pytest.mark.parametrize('ahead, side, down, radius', [
    (0.5, 0.0, 0.15, 0.04),    # 原本：起始框就投這一格，開近了視差讓它偏離中心 → off_center → 收回（11/18、11/20 那樣）
    (0.5, 0.15, 0.15, 0.04),
    (0.0, 0.0, 0.0, 0.04),     # 板面上、TEL 洞正中間的一小塊紅色：原本一直投這一格
    (0.0, 0.15, 0.0, 0.04),    # 剛好在燈環上的一小塊紅色：原本投了又收、收了又投
    (0.5, 0.0, 0.3, 0.06),     # 大一點的實心紅色（max_center_fill 0.5：6 cm 以內擋得住；8 cm 有些位置擋不住）
    (0.5, 0.15, 0.3, 0.06),
])
def test_no_led_red_object_never_decides(cell, ahead, side, down, radius):
    # LED 全暗，某一格燈環附近有一個不是燈環的紅色東西（不在板面上的話開動時會有視差）：整趟都要是 −1
    c = FIELD.ring_centers()[cell]
    _, history = run_match(None, red_ball=(c[0] - ahead, c[1] + side, c[2] - down, radius), until=3.0)
    assert all(d == -1 for _, _, d in history), [(round(t, 2), s, d) for t, s, d in history if d != -1][:5]
