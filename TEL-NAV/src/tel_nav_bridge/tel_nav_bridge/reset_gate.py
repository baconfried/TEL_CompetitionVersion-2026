"""開賽重設起點之後，先等 AMCL 套用、清掉 costmap 的假障礙物，再把目標點交給 Nav2（純 Python，電腦上也能測：
test/test_reset_gate.py）。第 6 部分（11/12）roboRIO 模擬對接時發現的。

問題：開機時 AMCL 在 amcl.yaml 的起點（右邊起始框）。車子擺在左邊起始框、停著不動時 AMCL 不會更新（要移動 2 cm 以上），
一直以為車子在右邊：
  1. 開賽時 roboRIO 送 /rio/initial_pose（nav_bridge 轉成 /initialpose），約 40 ms 後就送第一個目標點。AMCL 要等下一圈掃描
     才套用新的起點、更新 TF map → odom；Nav2 收到目標時還在用舊的位姿規劃（11/12 實測：從 (0.30, 0.30) 規劃到中間射擊點，
     「Could not generate path」），第一段就回報失敗、roboRIO 改走直線（沒有避障）。
  2. 開賽前那段時間，掃描用錯的位姿換到 map，scan_obstacles 把牆當成「地圖上沒有的東西」標進兩個 costmap（例如左邊的牆被
     標在 y ≈ 0.6 m）。這些假障礙物在光束掃不到的地方一直留著，重設之後也還在（實測：「Either of the start or goal pose are an
     obstacle」）。

做法：收到開賽的 /rio/initial_pose 時 start()；這之後要送給 Nav2 的目標先留著（holding），等
  - AMCL 套用了：收到的 /amcl_pose 離新的起點 tol_xy、tol_theta 內（AMCL 處理完下一圈掃描，約 0.1 s），或等了 hold_sec；
  - 再清兩個 costmap（Nav2 的 clear_entirely_*，下一圈掃描會重新標上真的障礙物），等回應或 clear_sec；
然後才送。roboRIO 收到新目標後等第一個速度指令最多 0.5 s（navFirstCommandTimeoutSec），這裡最多擋 hold_sec ＋ clear_sec，
Theta* 規劃約 0.1 s，來得及。「導航中」照樣馬上回報（GoalTracker）。

hold_sec = 0 = 不擋（沒開 AMCL 時，例如 e2e_test.sh 用假的 AMCL：nav.launch.py 照 localization 設）。
"""

import math

DEFAULT_HOLD_SEC = 0.35  # 等 AMCL 套用最多多久
DEFAULT_CLEAR_SEC = 0.25  # 等清 costmap 的回應最多多久
TOL_XY = 0.3  # /amcl_pose 離新的起點多近算 AMCL 套用了（m）
TOL_THETA = 0.3  # rad

WAIT_AMCL, CLEARING = 'amcl', 'clear'


class ResetGate:
    """start(起點, now) 之後 holding 是 True；每次 poll(now) 看下一步：'clear'（現在叫 Nav2 清 costmap）、'release'（現在把留著的
    目標送出去）或 None。on_amcl(位姿, now) 餵 /amcl_pose；cleared() 是清 costmap 的一個回應回來了。now 一律是 time.monotonic()。"""

    def __init__(self, hold_sec=DEFAULT_HOLD_SEC, clear_sec=DEFAULT_CLEAR_SEC, clears=2, tol_xy=TOL_XY,
                 tol_theta=TOL_THETA):
        self.hold_sec = hold_sec
        self.clear_sec = clear_sec
        self.clears = clears  # 要等幾個 costmap 的回應（沒有 Nav2 時 0）
        self.tol_xy = tol_xy
        self.tol_theta = tol_theta
        self.state = None
        self.pose = None
        self.since = None
        self.clear_since = None
        self.applied_after = None  # AMCL 套用花了幾秒（None = 等到逾時）
        self._cleared = 0

    @property
    def holding(self):
        return self.state is not None

    def start(self, pose, now):
        """收到開賽的 /rio/initial_pose（已經發 /initialpose 了）。hold_sec 0 = 不擋。"""
        if self.hold_sec <= 0:
            return
        self.state = WAIT_AMCL
        self.pose = tuple(pose)
        self.since = now
        self.applied_after = None
        self._cleared = 0

    def on_amcl(self, pose, now):
        """/amcl_pose（x, y, θ）。回傳 True = 這一筆表示 AMCL 套用了新的起點。"""
        if self.state != WAIT_AMCL or self.applied_after is not None:
            return False
        dxy = math.hypot(pose[0] - self.pose[0], pose[1] - self.pose[1])
        dth = abs(math.remainder(pose[2] - self.pose[2], 2 * math.pi))
        if dxy <= self.tol_xy and dth <= self.tol_theta:
            self.applied_after = now - self.since
            return True
        return False

    def cleared(self):
        self._cleared += 1

    def poll(self, now):
        if self.state == WAIT_AMCL and (self.applied_after is not None or now - self.since >= self.hold_sec):
            if self.clears <= 0:
                self.state = None
                return 'release'
            self.state = CLEARING
            self.clear_since = now
            return 'clear'
        if self.state == CLEARING and (self._cleared >= self.clears or now - self.clear_since >= self.clear_sec):
            self.state = None
            return 'release'
        return None

    def waited(self, now):
        """從 start 到現在幾秒。"""
        return now - self.since if self.since is not None else 0.0
