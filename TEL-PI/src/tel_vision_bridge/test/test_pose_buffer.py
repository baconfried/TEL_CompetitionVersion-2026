import math

import pytest

from tel_vision_bridge.pose_buffer import PoseBuffer, wrap_angle


def fill(buf, t0, n, dt=0.02, x0=0.0, vx=0.0, th0=0.0, w=0.0):
    for i in range(n):
        t = t0 + i * dt
        buf.add(t, x0 + vx * (t - t0), 0.0, th0 + w * (t - t0))


def test_wrap_angle():
    assert wrap_angle(0.0) == 0.0
    assert wrap_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)
    assert wrap_angle(-3 * math.pi / 2) == pytest.approx(math.pi / 2)
    assert -math.pi <= wrap_angle(math.pi) < math.pi


def test_empty_and_out_of_range():
    buf = PoseBuffer()
    assert buf.interpolate(1.0) is None
    assert buf.latest() is None
    fill(buf, 10.0, 5)  # 10.00 … 10.08
    assert buf.interpolate(9.99) is None  # 比最舊一筆還早
    assert buf.interpolate(10.08 + 0.06) is None  # 超過外插上限 0.05 s


def test_linear_interpolation_and_exact_hit():
    buf = PoseBuffer()
    fill(buf, 10.0, 5, vx=1.0)  # x = t − 10
    p = buf.interpolate(10.03)
    assert p.t == pytest.approx(10.03)
    assert p.x == pytest.approx(0.03)
    assert buf.interpolate(10.04).x == pytest.approx(0.04)
    assert buf.latest().t == pytest.approx(10.08)


def test_extrapolation_limited():
    buf = PoseBuffer(max_extrapolate_sec=0.05)
    fill(buf, 10.0, 5, vx=1.0)
    assert buf.interpolate(10.12).x == pytest.approx(0.12)
    buf_no = PoseBuffer(max_extrapolate_sec=0.0)
    fill(buf_no, 10.0, 5, vx=1.0)
    assert buf_no.interpolate(10.081) is None
    assert buf_no.interpolate(10.08).x == pytest.approx(0.08)


def test_theta_interpolates_across_pi():
    buf = PoseBuffer()
    buf.add(1.00, 0, 0, math.pi - 0.1)
    buf.add(1.02, 0, 0, -math.pi + 0.1)  # 只轉了 0.2 rad，跨過 ±π
    th = buf.interpolate(1.01).theta
    assert abs(wrap_angle(th - math.pi)) < 1e-9
    assert buf.yaw_rate(1.01) == pytest.approx(0.2 / 0.02)


def test_gap_refuses_interpolation():
    buf = PoseBuffer(max_gap_sec=0.1)
    buf.add(1.0, 0, 0, 0)
    buf.add(1.5, 1, 0, 0)  # 中間掉了 0.5 s
    assert buf.interpolate(1.2) is None
    assert buf.interpolate(1.5).x == 1


def test_window_drops_old_samples():
    buf = PoseBuffer(window_sec=1.0)
    fill(buf, 0.0, 101)  # 0.00 … 2.00
    assert buf.interpolate(0.5) is None
    assert buf.interpolate(1.5) is not None
    assert len(buf) <= 51


def test_clock_restart_clears_buffer():
    buf = PoseBuffer(window_sec=1.0)
    fill(buf, 500.0, 10, x0=5.0)
    buf.add(3.0, 1.0, 2.0, 0.5)  # roboRIO 重開機：FPGA 時間從頭開始
    assert len(buf) == 1
    assert buf.latest().x == 1.0
    assert buf.interpolate(500.1) is None


def test_out_of_order_and_duplicate():
    buf = PoseBuffer()
    buf.add(1.00, 0.0, 0, 0)
    buf.add(1.04, 4.0, 0, 0)
    buf.add(1.02, 2.0, 0, 0)  # 晚到的一筆插回中間
    assert buf.interpolate(1.01).x == pytest.approx(1.0)
    buf.add(1.02, 3.0, 0, 0)  # 同一個時間：覆蓋
    assert len(buf) == 3
    assert buf.interpolate(1.02).x == pytest.approx(3.0)


def test_yaw_rate():
    buf = PoseBuffer()
    fill(buf, 20.0, 50, th0=3.0, w=1.5)  # 1.5 rad/s，中間會跨過 ±π
    for t in (20.1, 20.5, 20.97, 20.98, 21.0):
        assert buf.yaw_rate(t) == pytest.approx(1.5, rel=1e-6), t
    assert buf.yaw_rate(19.0) is None
    still = PoseBuffer()
    fill(still, 0.0, 10)
    assert still.yaw_rate(0.1) == pytest.approx(0.0)
    single = PoseBuffer()
    single.add(1.0, 0, 0, 0)
    assert single.yaw_rate(1.0) is None
