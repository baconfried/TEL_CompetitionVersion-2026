"""nav_bridge 用的數學和格式換算（純 Python，不依賴 rclpy、ntcore，電腦上也能測）。

車頭角 θ（rad，逆時針為正）↔ ROS 的四元數（只有繞 z 軸）、AMCL 共變異數 → σ、/initialpose 的共變異數、
/tel/opponents（對手追蹤的結果）→ /pi/opponents 的陣列、什麼時候重新散開 AMCL 的粒子。
"""

import math


def yaw_to_quaternion(theta):
    """θ → (x, y, z, w)，只繞 z 軸轉。"""
    return 0.0, 0.0, math.sin(theta / 2.0), math.cos(theta / 2.0)


def quaternion_to_yaw(x, y, z, w):
    """四元數 → 繞 z 軸的角（−π～π）。AMCL 的位姿只有 z、w，但照完整公式算，有一點 roll／pitch 也對。"""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def sigmas_from_covariance(cov):
    """AMCL 的 6×6 共變異數（列優先，36 個數）→ (σx, σy, σθ)：對角線的 x、y、yaw 開根號。

    數值不對（不是 36 個、有 NaN、變異數是負的）回傳 None，不要送。
    """
    if len(cov) != 36:
        return None
    var = (cov[0], cov[7], cov[35])
    if not all(math.isfinite(v) and v >= 0.0 for v in var):
        return None
    return tuple(math.sqrt(v) for v in var)


def initial_pose_covariance(sigma_xy, sigma_theta):
    """/initialpose 的 6×6 共變異數（列優先）：x、y 的 σ = sigma_xy，yaw 的 σ = sigma_theta，其他是 0。"""
    cov = [0.0] * 36
    cov[0] = cov[7] = sigma_xy * sigma_xy
    cov[35] = sigma_theta * sigma_theta
    return cov


# /pi/opponents：擷取時間, 然後每台對手 id, x, y, vx, vy, moving(0/1)
OPPONENT_FIELDS = 6


def split_opponents(data):
    """/tel/opponents（std_msgs/Float64MultiArray）的 data → (擷取時間（ROS 時間，秒）, 對手的數字)。

    格式：[這一圈掃描的時間戳（ROS 時間，秒）, 然後每台對手 id, x, y, vx, vy, moving(0/1)]（跟 /pi/opponents 一樣，
    只是時間是 ROS 時間；nav_bridge 換成 NT server 時間再送）。長度不是 1 + 6n、有 NaN 的回傳 None。
    """
    data = [float(v) for v in data]
    if not data or (len(data) - 1) % OPPONENT_FIELDS != 0:
        return None
    if not all(math.isfinite(v) for v in data):
        return None
    return data[0], data[1:]


def parse_phases(text):
    """'AIM, SHOOT' → ('AIM', 'SHOOT')；空字串 → ()（不重新散開）。"""
    return tuple(p.strip().upper() for p in str(text).split(',') if p.strip())


def respread_due(old_phase, new_phase, respread_phases):
    """階段剛從別的階段變成 respread_phases 裡的一個：nav_bridge 用最近的 AMCL 位姿發一次 /initialpose，讓粒子重新散開。

    為什麼：停著（AIM、SHOOT）時 nav_bridge 10 Hz 叫 request_nomotion_update，這種更新不加里程計的雜訊，AMCL 一直
    重新取樣，粒子縮成幾個點，停下來那一刻的誤差就一直留著（σ 卻縮到 1 cm 以下），roboRIO 的靜止累積平均也平均不掉。
    重新散開之後，接下來的 nomotion 更新會收到掃描最符合的地方（TEL-NAV/HANDOFF.md「進度」第 3 部分有實測）。
    """
    return new_phase in respread_phases and old_phase != new_phase
