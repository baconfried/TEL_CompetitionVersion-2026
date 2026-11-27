"""AMCL 重開（或這片 Pi 重開機）時，用 roboRIO 的位姿重設 AMCL（純 Python，不依賴 rclpy，電腦上也能測）。

問題：AMCL 當掉、launch 重開它（respawn）、lifecycle_manager 重新啟動之後，AMCL 從 amcl.yaml 的 initial_pose（起始框）
開始。比賽中車子早就不在那裡：AMCL 會把錯的位姿送給 roboRIO（LidarPoseGate 當成大跳動擋掉，但錯得很一致的話連續
20 筆就會接受，剛撞過只要 5 筆），自己也可能找不回來。這片 Pi 斷電重開機也一樣。

nav_bridge 的做法（AmclWatch 做判斷；nav_bridge 每 0.5 s 問一次 AMCL 的 lifecycle 狀態 /amcl/get_state）：
  1. AMCL 變成 active（nav_bridge 開起來之後第一次看到，或從不是 active 變成 active）→ pending。
  2. 等 AMCL 跟上：剛開好的 AMCL 收 TF 會落後（11/10 量到 0.44 s），排隊的舊掃描會在重設之後才處理，AMCL 把重設的
     位姿當成那張舊掃描的時間，車子在動時就偏掉（實測 40 cm、19°）。所以等它送出一筆夠新的 /amcl_pose（LIVE_AGE_SEC 內）
     再重設；車子停著 AMCL 不會更新，開好 LIVE_TIMEOUT_SEC 之後就直接重設。
  3. 比賽中（MatchTracker.in_match）、這場開始超過 grace_sec（開賽時 roboRIO 自己會送 /rio/initial_pose）、/rio/pose 是
     max_pose_age 內的：用它（OdomBuffer.transport 用里程計推到最新的時間）發 /initialpose。σ 照速度加大（reset_sigmas：
     AMCL 會把它當成下一張掃描那一刻的位姿，下一張的時間差最多約 ±50 ms）。
  4. 重設之後先確認：AMCL 的位姿跟 /rio/pose（用里程計推到同一個時間）連續 AGREE_COUNT 筆都在 AGREE_XY／AGREE_TH 內才
     開始送；VERIFY_TIMEOUT_SEC 還對不上就照常送（roboRIO 的位姿也可能漂了，交給 LidarPoseGate）。
  - 比賽中、上面 1–4 還沒完成、或 AMCL 不是 active 時，/amcl_pose 不送給 roboRIO。從來沒看到過 /amcl/get_state（fake_nav2
    的假 AMCL）、或不在比賽中時照常送（跟以前一樣）。
  - /rio/initial_pose 用掉時全部清掉（開賽前就開好的情況：開賽時 roboRIO 送的起點就是對的）。
nav_bridge 自己重開（AMCL 沒事）時也會重設一次：roboRIO 融合後的位姿本來就跟 AMCL 差不多，只是粒子散開一點。

什麼算「重開」（11/11 改）：以前問不到（None）再變成 active 就算，但 DDS 收不到一陣子（程式其實沒事，11/11 在 Pi 上
重現過：服務、節點都在，get_state 一直沒回應）也會這樣，比賽中就會停送 LiDAR 位姿、等 /rio/pose 重設。現在：
  - 問不到要連續 MISS_LIMIT 次（每 0.5 s 一次，約 2 s）才算不見了；之前照舊。
  - 之後又 active，只有「中間看到它不是 active」（重開的 AMCL 一定先回答 unconfigured：lifecycle_watchdog 等 3 s 才
    configure）或「身分換了」（ident：/amcl_pose 發布者的 GID，新的程式會換）才算重開；不然只是又問得到了，照常送。
"""

import bisect
import math
from collections import deque

LIVE_AGE_SEC = 0.25
LIVE_TIMEOUT_SEC = 2.0
AGREE_COUNT = 3
AGREE_XY = 0.15
AGREE_TH = math.radians(5.0)
VERIFY_TIMEOUT_SEC = 5.0
MISS_LIMIT = 4  # 連續問不到幾次才算 AMCL 不見了
NEXT_SCAN_SEC = 0.05  # 重設的位姿跟 AMCL 下一張掃描的時間最多差多少


def compose(a, b):
    """a ∘ b（2D 位姿 (x, y, θ)）：b 是在 a 座標系裡的位姿。"""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.remainder(a[2] + b[2], 2 * math.pi))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], math.remainder(-a[2], 2 * math.pi))


def pose_difference(a, b):
    """(xy 距離, |θ 差|)"""
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(math.remainder(a[2] - b[2], 2 * math.pi))


def reset_sigmas(base_xy, base_th, speed, omega, dt=NEXT_SCAN_SEC):
    """重設用的 σ：roboRIO 位姿本身的 σ，加上「下一張掃描的時間差 dt」這段時間車子走的距離、轉的角度。"""
    return base_xy + abs(speed) * dt, base_th + abs(omega) * dt


class OdomBuffer:
    """最近幾秒的里程計（ROS 時間戳 ns, x, y, θ；odom 座標）：把某個時間的位姿用里程計推到另一個時間。"""

    def __init__(self, keep_sec=2.0):
        self.keep_ns = int(keep_sec * 1e9)
        self.t = deque()
        self.p = deque()

    def add(self, stamp_ns, x, y, theta):
        if self.t and stamp_ns <= self.t[-1]:
            return
        if self.p:  # θ 展開，內插時不會從 +π 跳到 −π
            theta = self.p[-1][2] + math.remainder(theta - self.p[-1][2], 2 * math.pi)
        self.t.append(stamp_ns)
        self.p.append((x, y, theta))
        while self.t[-1] - self.t[0] > self.keep_ns:
            self.t.popleft()
            self.p.popleft()

    def latest(self):
        """(時間戳 ns, (x, y, θ))；沒有資料回傳 None。"""
        return (self.t[-1], self.p[-1]) if self.t else None

    def at(self, stamp_ns):
        """內插那個時間的里程計；超出範圍（太舊、比最新的還新）回傳 None。"""
        if not self.t or not self.t[0] <= stamp_ns <= self.t[-1]:
            return None
        i = bisect.bisect_left(self.t, stamp_ns)
        if self.t[i] == stamp_ns:
            return self.p[i]
        t0, t1 = self.t[i - 1], self.t[i]
        a = (stamp_ns - t0) / (t1 - t0)
        p0, p1 = self.p[i - 1], self.p[i]
        return tuple(p0[k] + (p1[k] - p0[k]) * a for k in range(3))

    def transport(self, pose, from_ns, to_ns):
        """map 裡 from_ns 那一刻的位姿 → to_ns 那一刻的位姿：pose ∘ (odom(from)⁻¹ ∘ odom(to))。不在範圍裡回傳 None。"""
        a, b = self.at(from_ns), self.at(to_ns)
        if a is None or b is None:
            return None
        return compose(pose, compose(inverse(a), b))

    def propagate(self, pose, stamp_ns):
        """推到最新一筆里程計的時間：回傳 (位姿, 時間戳 ns)。stamp_ns 不在範圍裡（沒有里程計、太舊）就原樣回傳。"""
        latest = self.latest()
        moved = None if latest is None else self.transport(pose, stamp_ns, latest[0])
        if moved is None:
            return tuple(pose), stamp_ns
        return moved, latest[0]


class AmclWatch:
    """判斷 AMCL 是不是剛開好（位姿可能是錯的）、什麼時候用 /rio/pose 重設、/amcl_pose 能不能送。now 都是 time.monotonic()。"""

    def __init__(self, grace_sec=1.0, max_pose_age=0.5):
        self.grace_sec = grace_sec
        self.max_pose_age = max_pose_age
        self.state_seen = False  # 看過 /amcl/get_state（真的 AMCL，有 lifecycle）
        self.active = None  # 最近一次：True／False；None = 問不到（AMCL 沒開、當掉了）
        self.pending = False  # 剛開好，還沒重設
        self.live = False  # 剛開好之後，AMCL 送過夠新的 /amcl_pose 了
        self.verifying = False  # 重設了，還在確認跟 /rio/pose 對得上
        self.activations = 0  # AMCL 變成 active 幾次（nav_bridge 開起來之後）
        self.misses = 0  # 連續問不到幾次
        self.restarted = False  # 上次 active 之後，看到它不是 active、或身分換了
        self._ident = None
        self._activated_at = None
        self._verify_since = None
        self._agree = 0

    def on_state(self, active, now, ident=None):
        """問到的 lifecycle 狀態（True = active；False = 回答了、不是 active；None = 服務不在、沒回應）。ident：AMCL 這個
        程式的身分（None = 不知道）。回傳 True = AMCL 剛變成 active（第一次、或重開了）。"""
        if active is None:
            self.misses += 1
            if self.misses < MISS_LIMIT and self.active is not None:
                return False  # 一兩次沒回應不算：照舊
        else:
            self.misses = 0
            self.state_seen = True
        if ident is not None:
            if self._ident is not None and ident != self._ident:
                self.restarted = True
            self._ident = ident
        if active is False:
            self.restarted = True
        became = active is True and (self.active is not True or self.restarted) and             (self.activations == 0 or self.restarted)
        self.active = active
        if became:
            self.restarted = False
            self.pending, self.live, self.verifying = True, False, False
            self.activations += 1
            self._activated_at = now
        return became

    def on_amcl_pose(self, age):
        """收到一筆 /amcl_pose（age = 現在 − 它的時間戳，秒）：剛開好時看 AMCL 跟上了沒。"""
        if self.pending and age is not None and age <= LIVE_AGE_SEC:
            self.live = True

    def reset_due(self, in_match, since_match_start, pose_age, now):
        """現在要用 /rio/pose 重設 AMCL 嗎。since_match_start：這場開始多久（秒，None = 不知道）；pose_age：/rio/pose
        多舊（秒，None = 沒有、還沒對時）。"""
        caught_up = self.live or (self._activated_at is not None and now - self._activated_at >= LIVE_TIMEOUT_SEC)
        return (self.pending and self.active is True and in_match and caught_up
                and since_match_start is not None and since_match_start >= self.grace_sec
                and pose_age is not None and -0.05 <= pose_age <= self.max_pose_age)

    def reset_sent(self, now):
        self.pending = False
        self.verifying = True
        self._verify_since = now
        self._agree = 0

    def on_compare(self, err_xy, err_th):
        """重設之後，AMCL 的位姿跟 /rio/pose（推到同一個時間）差多少。回傳 True = 確認好了（開始送）。"""
        if not self.verifying:
            return False
        self._agree = self._agree + 1 if err_xy <= AGREE_XY and err_th <= AGREE_TH else 0
        if self._agree >= AGREE_COUNT:
            self.verifying = False
            return True
        return False

    def verify_timed_out(self, now):
        """確認太久（VERIFY_TIMEOUT_SEC）：不等了，照常送。回傳 True = 這次逾時。"""
        if self.verifying and now - self._verify_since >= VERIFY_TIMEOUT_SEC:
            self.verifying = False
            return True
        return False

    def forward_ok(self, in_match):
        """/amcl_pose 可以送給 roboRIO 嗎：比賽中、AMCL 不是 active、還沒重設、或重設後還在確認時不送。"""
        if not self.state_seen or not in_match:
            return True
        return self.active is True and not self.pending and not self.verifying

    def initial_pose_applied(self):
        """roboRIO 的 /rio/initial_pose 發給 AMCL 了：起點是對的，不用再重設、確認。"""
        self.pending = self.verifying = False
