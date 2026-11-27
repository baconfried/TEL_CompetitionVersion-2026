"""/rio/pose 的緩衝與內插（純 Python，電腦上也能測）。

roboRIO 每 20 ms 送一筆融合位姿（x, y, θ, 時間）。led_detector 要用「拍照當下」的位姿把三個燈環投影成 ROI：
保留最近約 1 秒，用影像的擷取時間內插；車子轉得快的幀不投票，所以也算那一刻的角速度。

時間（秒）用哪個時鐘都可以，只要存進去和查詢時是同一個。vision_bridge 把 /rio/pose 的時間換成 ROS 時間、
發到 /tel/rio_pose；led_detector 存 ROS 時間，查的時候用影像的 header.stamp。
"""

import bisect
import math
from typing import NamedTuple


def wrap_angle(a):
    """換到 [−π, π)。"""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Pose2D(NamedTuple):
    t: float
    x: float
    y: float
    theta: float


def _lerp(a, b, t, max_gap_sec):
    """a、b 之間（或 b 之後）t 時刻的位姿；兩筆差超過 max_gap_sec（中間掉了資料）時回傳 None。"""
    dt = b.t - a.t
    if dt <= 0.0 or dt > max_gap_sec:
        return None
    s = (t - a.t) / dt
    return Pose2D(
        t,
        a.x + s * (b.x - a.x),
        a.y + s * (b.y - a.y),
        wrap_angle(a.theta + s * wrap_angle(b.theta - a.theta)),
    )


class PoseBuffer:
    """依時間排好的位姿，只留最新一筆往前 window_sec 秒內的資料。

    max_gap_sec：前後兩筆差超過這麼久（掉資料）就不內插。roboRIO 每 20 ms 送一筆。
    max_extrapolate_sec：查詢時間比最新一筆還新時，最多用最後兩筆往後外插這麼久；0 = 不外插。
    """

    def __init__(self, window_sec=1.0, max_gap_sec=0.1, max_extrapolate_sec=0.05):
        self.window_sec = window_sec
        self.max_gap_sec = max_gap_sec
        self.max_extrapolate_sec = max_extrapolate_sec
        self._times = []
        self._poses = []

    def __len__(self):
        return len(self._poses)

    def clear(self):
        self._times.clear()
        self._poses.clear()

    def latest(self):
        """最新一筆（Pose2D），沒有資料時是 None。"""
        return self._poses[-1] if self._poses else None

    def add(self, t, x, y, theta):
        """加一筆。

        比最新一筆早超過 window_sec：當成時鐘重來了（roboRIO 重開機，FPGA 時間從 0 開始），清掉舊的。
        同一個時間：覆蓋。比最新一筆早但在 window_sec 內（順序亂了）：插到對的位置。
        """
        t = float(t)
        if self._times and t < self._times[-1] - self.window_sec:
            self.clear()
        pose = Pose2D(t, float(x), float(y), wrap_angle(float(theta)))
        i = bisect.bisect_left(self._times, t)
        if i < len(self._times) and self._times[i] == t:
            self._poses[i] = pose
        else:
            self._times.insert(i, t)
            self._poses.insert(i, pose)
        k = bisect.bisect_left(self._times, self._times[-1] - self.window_sec)
        if k > 0:
            del self._times[:k]
            del self._poses[:k]

    def interpolate(self, t):
        """t 時刻的位姿（Pose2D）。

        查不到時回傳 None：比最舊一筆還早、比最新一筆晚超過 max_extrapolate_sec、t 前後兩筆差超過 max_gap_sec。
        """
        n = len(self._times)
        if n == 0:
            return None
        if t > self._times[-1]:
            if n < 2 or t - self._times[-1] > self.max_extrapolate_sec:
                return None
            return _lerp(self._poses[-2], self._poses[-1], t, self.max_gap_sec)
        i = bisect.bisect_left(self._times, t)
        if self._times[i] == t:
            return self._poses[i]
        if i == 0:
            return None
        return _lerp(self._poses[i - 1], self._poses[i], t, self.max_gap_sec)

    def yaw_rate(self, t, half_window_sec=0.04):
        """t 前後 half_window_sec 內的平均角速度（rad/s，逆時針為正）；資料不夠時回傳 None。

        LED 投票用：轉得快（約 1 rad/s 以上）的幀，位姿時間差一點 ROI 就偏掉，不投票。
        """
        if self.interpolate(t) is None:
            return None
        t0 = max(t - half_window_sec, self._times[0])
        t1 = min(t + half_window_sec, self._times[-1])
        if t1 - t0 < 1e-3:
            # 最新一筆附近（外插的範圍）：用最後兩筆
            if len(self._times) < 2:
                return None
            t0, t1 = self._times[-2], self._times[-1]
        a = self.interpolate(t0)
        b = self.interpolate(t1)
        if a is None or b is None:
            return None
        return wrap_angle(b.theta - a.theta) / (t1 - t0)
