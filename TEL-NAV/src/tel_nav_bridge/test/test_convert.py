"""convert.py：四元數、AMCL 的 σ、/initialpose 的共變異數、/tel/opponents 的格式。"""

import math

import pytest

from tel_nav_bridge.convert import (initial_pose_covariance, parse_phases, quaternion_to_yaw, respread_due,
                                    sigmas_from_covariance, split_opponents, yaw_to_quaternion)


@pytest.mark.parametrize('theta', [0.0, 0.3, -0.3, 1.5, -1.5, 3.0, -3.0, math.pi - 1e-9])
def test_yaw_round_trip(theta):
    q = yaw_to_quaternion(theta)
    assert q[0] == 0.0 and q[1] == 0.0
    assert math.hypot(q[2], q[3]) == pytest.approx(1.0)
    assert quaternion_to_yaw(*q) == pytest.approx(theta, abs=1e-9)


def test_yaw_wraps_to_pi():
    assert quaternion_to_yaw(*yaw_to_quaternion(2 * math.pi + 0.5)) == pytest.approx(0.5)
    assert quaternion_to_yaw(*yaw_to_quaternion(-4.0)) == pytest.approx(-4.0 + 2 * math.pi)


def test_yaw_with_small_tilt():
    # 繞 z 轉 0.7 rad，再繞 x 轉 0.02 rad（q = q_z * q_x）：yaw 還是 0.7
    cz, sz = math.cos(0.35), math.sin(0.35)
    cx, sx = math.cos(0.01), math.sin(0.01)
    x, y, z, w = cz * sx, sz * sx, sz * cx, cz * cx
    assert quaternion_to_yaw(x, y, z, w) == pytest.approx(0.7, abs=1e-9)


def test_sigmas_from_amcl_covariance():
    cov = [0.0] * 36
    cov[0], cov[7], cov[35] = 0.03 ** 2, 0.04 ** 2, 0.02 ** 2
    cov[1] = cov[6] = 0.0005  # x、y 的相關項不影響
    assert sigmas_from_covariance(cov) == pytest.approx((0.03, 0.04, 0.02))


def test_sigmas_reject_bad_covariance():
    good = [0.0] * 36
    assert sigmas_from_covariance(good) == (0.0, 0.0, 0.0)  # 0 照送：roboRIO 的 LidarPoseGate 會擋
    bad = list(good)
    bad[7] = -1e-6
    assert sigmas_from_covariance(bad) is None
    bad[7] = float('nan')
    assert sigmas_from_covariance(bad) is None
    assert sigmas_from_covariance([0.0] * 9) is None


def test_initial_pose_covariance():
    cov = initial_pose_covariance(0.05, 0.1)
    assert len(cov) == 36
    assert cov[0] == pytest.approx(0.0025) and cov[7] == pytest.approx(0.0025) and cov[35] == pytest.approx(0.01)
    assert sum(cov) == pytest.approx(0.0025 * 2 + 0.01)


def test_split_opponents():
    stamp, opp = split_opponents([1700000000.25, 1, 3.0, 2.0, 0.5, 0.0, 1, 2, 4.0, 1.0, 0.0, 0.0, 0])
    assert stamp == 1700000000.25
    assert opp == [1.0, 3.0, 2.0, 0.5, 0.0, 1.0, 2.0, 4.0, 1.0, 0.0, 0.0, 0.0]
    assert split_opponents([12.5]) == (12.5, [])  # 沒有對手


@pytest.mark.parametrize('data', [[], [1.0, 1, 2, 3], [1.0] * 8, [1.0, 1, 2, 3, 4, 5, float('nan')]])
def test_split_opponents_rejects_bad_layout(data):
    assert split_opponents(data) is None


def test_parse_phases():
    assert parse_phases('AIM') == ('AIM',)
    assert parse_phases(' aim, SHOOT ,') == ('AIM', 'SHOOT')
    assert parse_phases('') == ()


def test_respread_due():
    phases = ('AIM',)
    assert respread_due('DRIVE', 'AIM', phases)
    assert respread_due('SHOOT', 'AIM', phases)  # 射完一顆再瞄下一個
    assert respread_due(None, 'AIM', phases)  # nav_bridge 重開時已經在 AIM
    assert not respread_due('AIM', 'AIM', phases)
    assert not respread_due('AIM', 'SHOOT', phases)
    assert not respread_due('DRIVE', 'AIM', ())
    assert respread_due('AIM', 'SHOOT', ('AIM', 'SHOOT'))
