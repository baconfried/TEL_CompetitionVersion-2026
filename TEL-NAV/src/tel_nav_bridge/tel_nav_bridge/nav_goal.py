"""/rio/nav/goal ↔ Nav2 的 NavigateToPose ↔ /pi/nav/status 的判斷（純 Python，不依賴 rclpy，電腦上也能測）。

規則（TEL-RIO/ORANGE_PI_NT.md，roboRIO 端是 DriveToShootingPointCommand）：

- /rio/nav/goal 是 double[4]（目標點編號, x, y, θ）或 double[1]（編號：取消）。編號跟現在的目標不一樣就是新目標
  （roboRIO 重開機後從 1 重來）；一樣的是 NT 重送的，不理。取消的編號不是現在的目標就不理（已經換掉的舊目標）。
- /pi/nav/status 是 [目標點編號, 狀態]：0 待命、1 導航中、2 到達、3 失敗。收到新目標馬上回 1；roboRIO 要看過一次 1，
  之後的 2 才算數，所以 Nav2 太快到達時（車子本來就在目標點上），2 等 1 送出後 min_navigating_sec 才回報
  （roboRIO 50 Hz 只讀最新值，1、2 一起到的話它只看得到 2；而且沒 sendAll 的 topic 5 ms 內 set 兩次只會送最後一個）。
  roboRIO 取消後回 0（編號照舊）。
- /pi/nav/cmd_vel 要填正在執行的目標編號：只有現在的目標、Nav2 已經接受、還沒失敗時才轉送 Nav2 的速度指令
  （到達之後、roboRIO 還沒取消前照轉：Nav2 最後的減速、0 速度也要給 roboRIO）。
- 跟 roboRIO 斷線（reset）：目標作廢、Nav2 停下來。roboRIO 重開機會斷線，重連後收到的目標都當新的，編號從 1
  重來也不會被當成重送。

Nav2 這邊（nav_bridge 照 take_actions() 做，結果再告訴這裡）：
- 新目標直接送，不先取消舊的：Nav2 的 bt_navigator 收到新目標會搶先（preempt），舊目標被中止（ABORTED）。
  roboRIO 換目標時同一個迴圈送「取消舊的」和「新目標」，一起處理時只送新目標。
- roboRIO 取消、而且 Nav2 已經接受了才送取消；還沒接受的等接受了再取消。
- 取消之後馬上來新目標也直接送：Nav2（Jazzy 1.3）的 SimpleActionServer 有排隊的目標時只看排隊的那個有沒有被取消
  （is_cancel_requested），新目標不會被一起取消，舊的被搶先中止。
- 結果只認「現在的目標」：舊目標（被取消、被換掉）的結果不理。
"""

import math

IDLE, NAVIGATING, ARRIVED, FAILED = 0, 1, 2, 3
STATUS_NAMES = {IDLE: '待命', NAVIGATING: '導航中', ARRIVED: '到達', FAILED: '失敗'}

# Nav2 的結果（nav_bridge 把 action 的 GoalStatus 換成這幾個）
SUCCEEDED, CANCELED, ABORTED = 'succeeded', 'canceled', 'aborted'

# 「導航中」至少維持這麼久才回報「到達」（roboRIO 50 Hz，loop 慢的時候 40–60 ms 一圈）
MIN_NAVIGATING_SEC = 0.15


class Goal:
    """一個目標點。nav_bridge 用這個物件對應 Nav2 的 goal handle：編號在 roboRIO 重開機後會重複，不能拿來當 key。"""

    def __init__(self, goal_id, x, y, theta, received_at):
        self.id = goal_id
        self.x, self.y, self.theta = x, y, theta
        self.received_at = received_at  # 收到的時間（time.monotonic()）＝送出「導航中」的時間
        self.state = NAVIGATING  # NAVIGATING、ARRIVED、FAILED（取消的目標不再是 GoalTracker.goal）
        self.sent = False  # 送給 Nav2 了
        self.accepted = None  # Nav2 接受了沒（None = 還沒回應）
        self.done = False  # Nav2 那邊結束了（有結果、被拒絕、送不出去）
        self.cancel_sent = False
        self.arrive_at = None  # Nav2 太快到達：這個時間才回報「到達」

    def __repr__(self):
        return f'Goal({self.id}, {self.x:.2f}, {self.y:.2f}, {self.theta:.2f})'


class GoalTracker:
    """看 /rio/nav/goal 的每一筆和 Nav2 的回應，決定要送什麼給 Nav2、/pi/nav/status 是什麼、速度指令填哪個編號。

    on_nt_goals、on_goal_response、on_result、poll、reset 之後：take_actions() 拿要做的事（('send', Goal)、
    ('cancel', Goal)），status 是要送的 /pi/nav/status（(編號, 狀態)，有變化時送），cmd_goal_id() 是速度指令要填的編號。
    now 一律是 time.monotonic()。
    """

    def __init__(self, min_navigating_sec=MIN_NAVIGATING_SEC):
        self.min_navigating_sec = min_navigating_sec
        self.goal = None  # 現在的目標（roboRIO 要的、還沒取消的）
        self.status = (0, IDLE)  # 開機、斷線之後：沒有目標
        self._live = None  # 送給 Nav2、還沒結束的目標（被取消的也算，直到 Nav2 結束它）
        self._actions = []

    def take_actions(self):
        actions, self._actions = self._actions, []
        return actions

    def cmd_goal_id(self):
        """Nav2 的速度指令要填的目標編號；None = 現在不轉送（沒有目標、Nav2 還沒接受、失敗了）。"""
        g = self.goal
        if g is not None and g.accepted and g.state in (NAVIGATING, ARRIVED):
            return g.id
        return None

    # ---------------- roboRIO ----------------
    def on_nt_goals(self, values, now):
        """一次收到的 /rio/nav/goal（照順序）。回傳每一筆的結果給 log：
        ('new', Goal)、('cancel', 編號)、('duplicate', 編號)、('stale_cancel', 編號)、('invalid', 值)。"""
        events = [self._on_nt_goal(list(v), now) for v in values]
        self._reconcile()
        return events

    def _on_nt_goal(self, v, now):
        if not v or not all(isinstance(a, (int, float)) and math.isfinite(a) for a in v) or len(v) in (2, 3):
            return ('invalid', v)
        goal_id = int(round(v[0]))
        if len(v) >= 4:
            if self.goal is not None and goal_id == self.goal.id:
                return ('duplicate', goal_id)
            self.goal = Goal(goal_id, float(v[1]), float(v[2]), float(v[3]), now)
            self.status = (goal_id, NAVIGATING)
            return ('new', self.goal)
        if self.goal is None or goal_id != self.goal.id:
            return ('stale_cancel', goal_id)
        self.goal = None
        self.status = (goal_id, IDLE)
        return ('cancel', goal_id)

    def reset(self):
        """跟 roboRIO 斷線：目標作廢、Nav2 停下來、狀態回到「沒有目標」。回傳作廢的目標（沒有時 None）。"""
        old, self.goal = self.goal, None
        self.status = (0, IDLE)
        self._reconcile()
        return old

    # ---------------- Nav2 ----------------
    def on_goal_response(self, goal, accepted):
        """Nav2 回應了 goal（accepted = 接受了沒；送不出去，例如 Nav2 沒開，也當成不接受）。
        回傳 ('failed', Goal, 'rejected')（現在的目標被拒絕）、('accepted', Goal) 或 None（舊目標）。"""
        goal.accepted = bool(accepted)
        if not accepted:
            goal.done = True
            if self._live is goal:
                self._live = None
            if goal is self.goal and goal.state == NAVIGATING:
                self._set(goal, FAILED)
                return ('failed', goal, 'rejected')
            return None
        self._reconcile()  # 等接受的這段時間被取消了：現在才送得出取消
        return ('accepted', goal) if goal is self.goal else None

    def on_result(self, goal, result, now):
        """Nav2 的結果（SUCCEEDED、CANCELED、ABORTED）。回傳 ('arrived', Goal)、('arrived_hold', Goal)（太快到達，
        晚一點才回報）、('failed', Goal, result) 或 ('ignored', Goal, result)（舊目標、已經有結果的）。"""
        goal.done = True
        if self._live is goal:
            self._live = None
        if goal is not self.goal or goal.state != NAVIGATING or goal.arrive_at is not None:
            return ('ignored', goal, result)
        if result == SUCCEEDED:
            hold_until = goal.received_at + self.min_navigating_sec
            if now < hold_until:
                goal.arrive_at = hold_until
                return ('arrived_hold', goal)
            self._set(goal, ARRIVED)
            return ('arrived', goal)
        # 沒有要求就被取消（例如 Nav2 被關掉）也是失敗
        self._set(goal, FAILED)
        return ('failed', goal, result)

    def poll(self, now):
        """定時呼叫（50 Hz）：太快到達的目標時間到了才回報「到達」。有回報時回傳 ('arrived', Goal)。"""
        g = self.goal
        if g is not None and g.state == NAVIGATING and g.arrive_at is not None and now >= g.arrive_at:
            self._set(g, ARRIVED)
            return ('arrived', g)
        return None

    # ----------------
    def _set(self, goal, state):
        goal.state = state
        self.status = (goal.id, state)

    def _reconcile(self):
        g = self.goal
        if g is not None and g.state == NAVIGATING and not g.sent:
            g.sent = True
            self._live = g  # 之前送的（被取消、被換掉的）由 Nav2 搶先中止，不用另外取消
            self._actions.append(('send', g))
        live = self._live
        if live is not None and live is not g and live.accepted and not live.done and not live.cancel_sent:
            live.cancel_sent = True
            self._actions.append(('cancel', live))
