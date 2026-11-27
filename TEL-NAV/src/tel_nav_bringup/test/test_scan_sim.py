"""合成掃描（scan_sim.py）和時間戳（scan_timing.py）。"""

import math

import numpy as np
import pytest

from tel_nav_bringup import field_spec, scan_sim
from tel_nav_bringup.scan_sim import OdomModel, Route, Scanner, compose, inverse, pose_error, wrap
from tel_nav_bringup.scan_timing import ScanRestamper


# ---------------- 位姿 ----------------
def test_compose_inverse():
    a, b = (1.0, 2.0, 0.7), (-0.3, 0.5, -2.5)
    c = compose(a, b)
    back = compose(inverse(a), c)
    assert back == pytest.approx(b)
    assert compose(a, inverse(a)) == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)
    assert wrap(3 * math.pi) == pytest.approx(math.pi) or wrap(3 * math.pi) == pytest.approx(-math.pi)


def test_odom_model_round_trip_and_scale():
    m = OdomModel()
    start = scan_sim.DEFAULT_START
    p = (3.0, 2.5, 1.2)
    assert m.true_from_odom(m.odom_from_true(p)) == pytest.approx(p)
    # 從起點開始的位移，里程計多 2%
    o0, o1 = m.odom_from_true(start), m.odom_from_true(p)
    d_true = math.hypot(p[0] - start[0], p[1] - start[1])
    assert math.hypot(o1[0] - o0[0], o1[1] - o0[1]) == pytest.approx(d_true * m.scale)
    # odom 座標系跟 map 不一樣
    assert pose_error(o0, start)[0] > 0.5
    # 速度：車頭朝 +y、真的往 +y 開 1 m/s → 車身座標 vx = 1.02
    assert m.odom_velocity((0, 0, math.pi / 2), (0.0, 1.0, 0.3)) == pytest.approx((1.02, 0.0, 0.3))


# ---------------- 路線 ----------------
def test_route_limits_and_continuity():
    r = Route(vmax=2.0, amax=3.0, wmax=3.0)
    assert r.pose_at(-1) == scan_sim.DEFAULT_START
    assert r.pose_at(r.duration + 1) == pytest.approx(scan_sim.SHOOT_SIDE)
    dt = 0.002
    prev = r.pose_at(0.0)
    vmax_seen = amax_seen = 0.0
    prev_v = (0.0, 0.0, 0.0)
    for k in range(1, int(r.duration / dt) + 2):
        t = k * dt
        p, v = r.pose_at(t), r.velocity_at(t)
        # 位置連續，速度跟位置的差分一致
        assert math.hypot(p[0] - prev[0], p[1] - prev[1]) < 2.0 * dt * 1.01 + 1e-9
        assert abs(wrap(p[2] - prev[2])) < 3.0 * dt * 1.01 + 1e-9
        speed = math.hypot(v[0], v[1])
        vmax_seen = max(vmax_seen, speed)
        amax_seen = max(amax_seen, math.hypot(v[0] - prev_v[0], v[1] - prev_v[1]) / dt)
        assert abs(v[2]) <= 3.0 + 1e-9
        prev, prev_v = p, v
    assert vmax_seen <= 2.0 + 1e-9 and vmax_seen > 1.5
    assert amax_seen <= 3.0 * 1.05
    # 路線都在場地裡（車框 0.25 m 不碰牆）
    for k in range(int(r.duration / 0.05) + 1):
        x, y, _ = r.pose_at(k * 0.05)
        assert 0.25 <= x <= field_spec.WORK_AREA_DEPTH - 0.25 and 0.25 <= y <= field_spec.WORK_AREA_WIDTH - 0.25


def test_route_phases_and_velocity():
    r = Route()
    phases = [r.phase_at(t / 10) for t in range(int(r.duration * 10) + 5)]
    assert phases[0] == 'DRIVE' and phases[-1] == 'DONE'
    assert phases.count('AIM') > 30 and phases.count('SHOOT') > 30
    t = next(s[0] + 0.5 for s in r.segments if s[5] == 'AIM')
    assert r.velocity_at(t) == (0.0, 0.0, 0.0) and not r.moving(t)
    t = next((s[0] + s[1]) / 2 for s in r.segments if s[2] == 'move')
    assert r.moving(t)
    # 數值微分 ≈ velocity_at
    p0, p1 = r.pose_at(t - 1e-4), r.pose_at(t + 1e-4)
    v = r.velocity_at(t)
    assert ((p1[0] - p0[0]) / 2e-4, (p1[1] - p0[1]) / 2e-4) == pytest.approx(v[:2], rel=1e-3)


# ---------------- 掃描 ----------------
def test_scan_sees_walls_from_start():
    s = Scanner(clutter=False, modules=False, noise=0.0, dropout=0.0)
    x, y, th = field_spec.START_POSES['right']
    r = s.scan(lambda t: (x, y, th), 0.0, 0.1)
    assert len(r) == scan_sim.N_BINS

    def at(angle):
        return r[int(round((angle - scan_sim.ANGLE_MIN) / scan_sim.ANGLE_INCREMENT))]

    assert at(-math.pi / 2) == pytest.approx(y, abs=1e-3)  # 右邊的牆
    assert at(math.pi) == pytest.approx(x, abs=1e-3)  # 後面（操作區那側）
    assert at(math.pi / 2) == pytest.approx(field_spec.WORK_AREA_WIDTH - y, abs=1e-3)  # 左邊的牆


def test_scan_mount_yaw_and_modules():
    # LiDAR 裝反（yaw = π）：laser 的 0° 朝車尾
    s = Scanner(mount=(0.0, 0.0, math.pi), clutter=False, modules=False, noise=0.0, dropout=0.0)
    r = s.scan(lambda t: (2.0, 2.0, 0.0), 0.0, 0.1)
    zero = int(round((0.0 - scan_sim.ANGLE_MIN) / scan_sim.ANGLE_INCREMENT))
    assert r[zero] == pytest.approx(2.0, abs=0.01)  # 朝車尾 2 m 是操作區那側的隔板
    # 模組在 45° 方向約 0.21 m（0.1875√2 − 0.04√2）
    s = Scanner(clutter=False, noise=0.0, dropout=0.0)
    r = s.scan(lambda t: (2.0, 2.0, 0.0), 0.0, 0.1)
    k = int(round((math.pi / 4 - scan_sim.ANGLE_MIN) / scan_sim.ANGLE_INCREMENT))
    assert r[k] == pytest.approx((0.1875 - 0.04) * math.sqrt(2), abs=0.01)


def test_scan_skew_while_moving():
    # 往 +x 開 2 m/s：後方的隔板（ROS 角度 ±π）一圈開始時量（a = 0）比一圈結束時量（a ≈ 2π）近 0.2 m
    s = Scanner(clutter=False, modules=False, noise=0.0, dropout=0.0)
    r = s.scan(lambda t: (2.0 + 2.0 * t, 2.0, 0.0), 0.0, 0.1)
    assert r[-1] == pytest.approx(2.0, abs=0.01)  # θ = +π ↔ a = 0：一圈的開始
    assert r[0] == pytest.approx(2.2, abs=0.01)  # θ = −π ↔ a = 2π：一圈的最後
    # 倒過來裝（inverted）：時間順序跟著反過來
    s = Scanner(clutter=False, modules=False, noise=0.0, dropout=0.0, inverted=True)
    r = s.scan(lambda t: (2.0 + 2.0 * t, 2.0, 0.0), 0.0, 0.1)
    assert r[0] == pytest.approx(2.0, abs=0.01) and r[-1] == pytest.approx(2.2, abs=0.01)


def test_scan_noise_dropout_and_clutter():
    s = Scanner(noise=0.01, dropout=0.1, seed=1)
    r = s.scan(lambda t: (1.6, 1.0, 0.4), 0.0, 0.1)
    assert 0.03 < np.mean(~np.isfinite(r)) < 0.25
    # 對手（2.05～2.55, 1.95～2.45）在 (1.6, 1.0) 的左前方：那個方向比牆近很多
    clean = Scanner(clutter=False, modules=False, noise=0.0, dropout=0.0).scan(lambda t: (1.6, 1.0, 0.4), 0, 0.1)
    with_opp = Scanner(modules=False, noise=0.0, dropout=0.0).scan(lambda t: (1.6, 1.0, 0.4), 0, 0.1)
    assert np.sum(with_opp < clean - 0.5) > 10


def test_scan_points_round_trip():
    s = Scanner(clutter=False, modules=False, noise=0.0, dropout=0.0)
    pose = (1.0, 1.0, 0.3)
    r = s.scan(lambda t: pose, 0.0, 0.1)
    for px, py in scan_sim.scan_points(r)[::40]:
        wx, wy, _ = compose(pose, (px, py, 0.0))
        # 每個點都在某一面牆、板子、柱子上
        assert min(_dist_to_segment(wx, wy, sg) for sg in s.world) < 1e-6


def _dist_to_segment(x, y, seg):
    x0, y0, x1, y1 = seg
    ex, ey = x1 - x0, y1 - y0
    t = max(0.0, min(1.0, ((x - x0) * ex + (y - y0) * ey) / (ex * ex + ey * ey)))
    return math.hypot(x - x0 - t * ex, y - y0 - t * ey)


# ---------------- 時間戳 ----------------
def test_restamper_middle_of_revolution():
    r = ScanRestamper()
    # 一般情況：stamp = 一圈開始 + 3 ms，scan_time = 97 ms → 中間 = 開始 + 50 ms
    for k in range(50):
        start = 1_000_000_000 + k * 100_000_000
        new = r.update(start + 3_000_000, 0.097)
        assert new == pytest.approx(start + 50_000_000, abs=1_000)
    assert r.late == 0
    # 處理來不及：grab 馬上回傳（scan_time 0.5 ms），stamp 已經在這一圈結束之後 → 一樣推回中間
    start = 1_000_000_000 + 50 * 100_000_000
    new = r.update(start + 100_000_000 + 1_000_000, 0.0005)
    assert new == pytest.approx(start + 51_500_000, abs=200_000)
    assert r.late == 1


def test_restamper_fraction_and_period():
    r = ScanRestamper(fraction=1.0)
    assert r.update(0, 0.1) == 100_000_000  # 一圈結束
    r = ScanRestamper(fraction=0.0, nominal_period=0.1)
    for k in range(200):  # 實際 8 Hz（0.125 s），一圈開始 = 結束 − 0.125
        new = r.update(k * 125_000_000, 0.125)
    assert r.period == pytest.approx(0.125, rel=0.01)
    assert new == pytest.approx(199 * 125_000_000, abs=2_000_000)
    with pytest.raises(ValueError):
        ScanRestamper(fraction=1.5)
