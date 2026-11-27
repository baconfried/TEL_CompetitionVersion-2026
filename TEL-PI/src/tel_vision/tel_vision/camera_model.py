"""相機模型：針孔投影、相機在場地上的位姿（純 Python＋numpy，電腦上也能測）。

座標系
  場地：跟 roboRIO 一樣，原點在作業區「靠操作區、右手邊」的角落，+x 朝九宮格板，+y 朝左，+z 朝上。
  車身：x 往前、y 往左、z 往上（ROS 的 base_link），原點在車子中心的地面上。
  相機：光學座標，x 往右、y 往下、z 往前（影像的 u 往右、v 往下）。

相機裝在車上的位置和角度（CameraMount）★ 還沒量，先用估計值；參數在 tel_vision_bringup/config/led_detector.yaml。
鏡頭畸變不算：D455 彩色鏡頭的畸變很小，LED 的 ROI 留的餘量蓋得過。
"""

import math
from dataclasses import dataclass

import numpy as np

# 相機朝正前方時，光學座標的三個軸在車身座標的方向（每一行是一個軸）：x 右 = −y、y 下 = −z、z 前 = +x
_OPTICAL_TO_BODY = np.array([
    [0.0, 0.0, 1.0],
    [-1.0, 0.0, 0.0],
    [0.0, -1.0, 0.0],
])


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


@dataclass(frozen=True)
class CameraMount:
    """相機裝在車上的位置（車身座標，m）和角度（度）★ 還沒量。"""

    x: float = 0.20          # 往前
    y: float = 0.0           # 往左
    z: float = 0.50          # 離地
    yaw_deg: float = 0.0     # 往左轉為正
    pitch_deg: float = 25.0  # 往上仰為正（計畫書「相機校正」：仰約 25°）
    roll_deg: float = 0.0    # 繞光軸轉，畫面右邊往下為正

    def rotation(self):
        """光學座標 → 車身座標的旋轉矩陣。"""
        return (rot_z(math.radians(self.yaw_deg))
                @ rot_y(-math.radians(self.pitch_deg))
                @ rot_x(math.radians(self.roll_deg))
                @ _OPTICAL_TO_BODY)


@dataclass(frozen=True)
class Intrinsics:
    """針孔相機的內參（像素）。D455 彩色 1280×720 約 fx = fy = 640（水平視角約 90°）。"""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @classmethod
    def from_k(cls, k, width, height):
        """從 sensor_msgs/CameraInfo 的 k（3×3，一列一列排）。"""
        return cls(float(k[0]), float(k[4]), float(k[2]), float(k[5]), int(width), int(height))


class CameraPose:
    """相機在場地上的位姿：R 把光學座標的方向轉成場地座標，t 是相機在場地上的位置。"""

    def __init__(self, R, t):
        self.R = np.asarray(R, dtype=float)
        self.t = np.asarray(t, dtype=float)

    @classmethod
    def from_robot(cls, x, y, theta, mount):
        """車子在 (x, y)、車頭角 theta（rad）時，裝在 mount 的相機的位姿。"""
        Rz = rot_z(theta)
        return cls(Rz @ mount.rotation(), np.array([x, y, 0.0]) + Rz @ np.array([mount.x, mount.y, mount.z]))

    def to_camera(self, points):
        """場地座標的點（N×3）→ 光學座標（N×3）。"""
        return (np.asarray(points, dtype=float) - self.t) @ self.R

    def project(self, points, K):
        """場地座標的點（N×3）→ 像素 u、v 和深度 z（光軸方向的距離）。z ≤ 0 的點在相機後面，u、v 沒有意義。"""
        pc = self.to_camera(points)
        z = pc[:, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            u = K.fx * pc[:, 0] / z + K.cx
            v = K.fy * pc[:, 1] / z + K.cy
        return u, v, z

    def rays(self, u, v, K):
        """像素（u、v 同形狀的陣列）的視線方向，場地座標（沒有正規化），形狀是 u.shape + (3,)。"""
        d = np.stack([(u - K.cx) / K.fx, (v - K.cy) / K.fy, np.ones_like(u, dtype=float)], axis=-1)
        return d @ self.R.T

    def intersect_plane(self, u, v, K, plane_point, plane_normal):
        """每個像素的視線打到平面上的點（場地座標，形狀 u.shape + (3,)）；打不到（平行或在相機後面）的是 nan。"""
        d = self.rays(u, v, K)
        n = np.asarray(plane_normal, dtype=float)
        with np.errstate(divide='ignore', invalid='ignore'):
            lam = float((np.asarray(plane_point, dtype=float) - self.t) @ n) / (d @ n)
        lam = np.where(lam > 0.0, lam, np.nan)
        return self.t + d * lam[..., None]
