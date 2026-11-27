"""掃描的時間戳（純 Python，電腦上也能測）：把 sllidar_ros2 的 /scan 改成「一圈中間」的時間（scan_stamp 節點用）。

sllidar_ros2（commit 3430009，src/sllidar_node.cpp 的 work_loop）是這樣蓋時間戳的：

    start_scan_time = now();
    grabScanDataHq(nodes, count);        // 等到這一圈收完（約 0.1 s）
    end_scan_time = now();
    publish_scan(..., start_scan_time, end_scan_time − start_scan_time, ...)
                                         // header.stamp = start_scan_time、scan_time = 等了多久

grabScanDataHq 等的是「正在收的這一圈收完」（SDK 收到下一圈的第一個點時通知）。上一圈發出去之後馬上又呼叫，所以
**header.stamp ≈ 這一圈的開始**（晚幾 ms），header.stamp + scan_time ≈ 這一圈收完的時間。迴圈來不及（CPU 忙）時
grab 會馬上回傳已經收好的那一圈，scan_time ≈ 0、header.stamp 已經在這一圈結束之後；用「收完的時間 − 一圈的時間」
推回去，兩種情況都對。ROS 的角度 θ = π − C1 本體角度，本體角度 0° 是一圈的開始，所以 /scan 裡角度最大（+π）的那格
最早量到、−π 那格最晚（time_increment 的方向是反的；AMCL、laser_filters 都不看它）。

AMCL 用 header.stamp 查 odom → base_link，拿整圈的點去對地圖。車子在動時，整圈對到的大約是一圈中間的位置，所以時間戳
要改成一圈中間，AMCL 查到的里程計、nav_bridge 送給 roboRIO 的擷取時間才對得上。不改的話差半圈：v × 0.05 s，2 m/s 時
10 cm（實測見 HANDOFF「進度」第 3 部分）。
"""


class ScanRestamper:
    """sllidar 的 (header.stamp, scan_time) → 新的時間戳。

    fraction：0 = 一圈開始、0.5 = 一圈中間（預設）、1 = 一圈結束。一圈的時間用連續兩圈「收完的時間」的差估計
    （指數平均；差太多的，例如 LiDAR 重開，不用），一開始用 nominal_period。
    """

    def __init__(self, fraction=0.5, nominal_period=0.1, smoothing=0.1):
        if not 0.0 <= fraction <= 1.0:
            raise ValueError(f'fraction 要在 0～1：{fraction}')
        self.fraction = fraction
        self.nominal_period = nominal_period
        self.smoothing = smoothing
        self.period = nominal_period
        self.late = 0  # scan_time 不到半圈（grab 馬上回傳：處理來不及）的次數
        self._last_end_ns = None

    def update(self, stamp_ns, scan_time):
        """回傳新的 header.stamp（ns）。"""
        if scan_time < 0.5 * self.period:
            self.late += 1
        end_ns = stamp_ns + int(round(max(scan_time, 0.0) * 1e9))
        if self._last_end_ns is not None:
            dt = (end_ns - self._last_end_ns) / 1e9
            if 0.5 * self.nominal_period <= dt <= 1.5 * self.nominal_period:
                self.period += self.smoothing * (dt - self.period)
        self._last_end_ns = end_ns
        return end_ns - int(round((1.0 - self.fraction) * self.period * 1e9))
