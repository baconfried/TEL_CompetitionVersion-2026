import math

import numpy as np
import pytest

from tel_vision.camera_model import CameraMount, CameraPose, Intrinsics

K = Intrinsics(fx=640.0, fy=640.0, cx=640.0, cy=360.0, width=1280, height=720)


def test_straight_ahead_is_image_center():
    cam = CameraPose.from_robot(1.0, 2.0, 0.0, CameraMount(x=0.2, y=0.0, z=0.5, pitch_deg=0.0))
    u, v, z = cam.project(np.array([[11.2, 2.0, 0.5]]), K)
    assert (u[0], v[0], z[0]) == pytest.approx((K.cx, K.cy, 10.0))


def test_left_is_smaller_u_and_up_is_smaller_v():
    cam = CameraPose.from_robot(0.0, 0.0, 0.0, CameraMount(x=0.0, z=0.5, pitch_deg=0.0))
    u, v, _ = cam.project(np.array([[5.0, 1.0, 0.5], [5.0, 0.0, 1.5]]), K)
    assert u[0] == pytest.approx(K.cx - K.fx * 1.0 / 5.0)  # 往左 1 m
    assert v[0] == pytest.approx(K.cy)
    assert u[1] == pytest.approx(K.cx)
    assert v[1] == pytest.approx(K.cy - K.fy * 1.0 / 5.0)  # 往上 1 m


def test_pitch_up_25_deg():
    # 相機仰 25°：仰角 25° 方向的點在畫面中心
    cam = CameraPose.from_robot(0.0, 0.0, 0.0, CameraMount(x=0.0, z=0.5, pitch_deg=25.0))
    a = math.radians(25.0)
    u, v, z = cam.project(np.array([[4.0 * math.cos(a), 0.0, 0.5 + 4.0 * math.sin(a)]]), K)
    assert (u[0], v[0], z[0]) == pytest.approx((K.cx, K.cy, 4.0))


def test_robot_heading_and_mount_offset_yaw():
    # 車頭朝 +y（90°），相機裝在車子中心前 0.3 m、左 0.1 m，再往左轉 10°：場地上方位角 100° 的點在畫面中心
    cam = CameraPose.from_robot(1.0, 1.0, math.pi / 2, CameraMount(x=0.3, y=0.1, z=0.5, yaw_deg=10.0, pitch_deg=0.0))
    np.testing.assert_allclose(cam.t, [1.0 - 0.1, 1.0 + 0.3, 0.5], atol=1e-12)
    a = math.radians(100.0)
    u, v, _ = cam.project((cam.t + 3.0 * np.array([math.cos(a), math.sin(a), 0.0]))[None], K)
    assert (u[0], v[0]) == pytest.approx((K.cx, K.cy))


def test_roll_tilts_horizon():
    # 相機右邊往下（roll > 0）：同樣高度、在右邊的點，畫面上看起來比較高
    cam = CameraPose.from_robot(0.0, 0.0, 0.0, CameraMount(x=0.0, z=0.5, pitch_deg=0.0, roll_deg=5.0))
    u, v, _ = cam.project(np.array([[5.0, -1.0, 0.5]]), K)
    assert u[0] > K.cx
    assert v[0] < K.cy


def test_behind_camera_has_negative_depth():
    cam = CameraPose.from_robot(2.0, 2.0, 0.0, CameraMount())
    _, _, z = cam.project(np.array([[-3.0, 2.0, 0.5]]), K)
    assert z[0] < 0


def test_intersect_plane_inverts_project():
    cam = CameraPose.from_robot(2.0, 1.5, 0.3, CameraMount())
    tilt = math.radians(85.0)
    point = np.array([7.5, 0.0, 0.0])
    normal = np.array([math.sin(tilt), 0.0, -math.cos(tilt)])
    up = np.array([math.cos(tilt), 0.0, math.sin(tilt)])
    pts = np.array([[7.5, y, 0.0] + h * up for y, h in [(1.1, 2.9), (2.0, 2.5), (2.9, 3.1)]])
    u, v, z = cam.project(pts, K)
    assert np.all(z > 0)
    np.testing.assert_allclose(cam.intersect_plane(u, v, K, point, normal), pts, atol=1e-9)
    # 往天花板看的視線打不到板面（在相機後面）→ nan
    back = cam.intersect_plane(np.array([640.0]), np.array([-1e6]), K, point, normal)
    assert np.isnan(back).all()


def test_intrinsics_from_camera_info_k():
    k = [615.0, 0.0, 640.5, 0.0, 616.0, 362.0, 0.0, 0.0, 1.0]
    K2 = Intrinsics.from_k(k, 1280, 720)
    assert (K2.fx, K2.fy, K2.cx, K2.cy, K2.width, K2.height) == (615.0, 616.0, 640.5, 362.0, 1280, 720)
