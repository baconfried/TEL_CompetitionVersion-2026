"""map_server、AMCL 當掉重開後，把它們重新 configure、activate（純 Python，lifecycle_watchdog 節點用）。

為什麼不用 lifecycle_manager 的 bond（attempt_respawn_reconnection）：AMCL 當掉後 launch 2 秒就把它重開（respawn），
lifecycle_manager 4 秒沒收到 bond 才發現，接著對 AMCL 送 deactivate（Nav2 1.3.13 的 change_state 沒有逾時）。這個請求
送到死掉的舊 AMCL（DDS 還沒發現它不在）或剛開、還沒 configure 的新 AMCL（不能 deactivate），manager 就一直等下去，AMCL
再也不會被啟動（11/10 amcl_test.sh --kill-amcl 試 6 次卡了 2 次；連 manager 自己都關不掉）。所以 lifecycle_manager 只
負責開機時啟動（bond_timeout: 0 = 不用 bond），當掉重開由這裡負責：每個呼叫都有逾時，失敗下次再試。

Supervisor 的判斷（每 0.5 s 對每個節點問一次 get_state）：
  - active：沒事。
  - unconfigured 持續 grace_sec 秒 → configure；成功的話一變成 inactive 馬上 activate。inactive 持續 grace_sec 秒（不是
    這裡 configure 的）→ activate。開機時 lifecycle_manager 1 秒內就會啟動好，grace_sec（3 s）比它長，不會兩邊搶。
  - 照 node_names 的順序：前面的節點（map_server）不是 active 時，後面的（amcl）先不動。前面的全部 active 之後，
    下一個節點從那一刻起再等 grace_sec 才動（第 4 部分 11/10 遇過：Nav2 開機時 lifecycle_manager 先 configure 全部、再照
    順序 activate，planner_server 等 TF 等了一陣子，後面的 velocity_smoother 早就 inactive 超過 3 s，planner 一好
    watchdog 就搶著 activate 它，manager 接著 activate 同一個節點失敗、整個開機中止）。
  - 轉換中（configuring 等）、問不到（服務不在：程式還沒開、當掉了）：等。finalized：只能重開程式，記一次錯誤。
  - 問不到要連續 miss_limit 次（預設 4 次，約 2 s）才算（11/11）：節點正在 activate、等 TF 時（controller_server 沒有
    roboRIO 時一直這樣）它的 executor 在忙，get_state 也會沒回應；一兩次沒回應就記成「不見了」會誤判。問不到的期間
    照舊記著上一次問到的狀態（log 不會一直「→ None」），但判斷時當成問不到（不動作、後面的也先不動）：正在 activate 的節點
    看起來還是 inactive，這時送 activate 就是 11/10 跟 lifecycle_manager 搶的那種情況。
"""

MISS_LIMIT = 4

UNCONFIGURED, INACTIVE, ACTIVE, FINALIZED = 1, 2, 3, 4  # lifecycle_msgs/msg/State
CONFIGURE, ACTIVATE = 1, 3  # lifecycle_msgs/msg/Transition
TRANSITION_STATES = {10, 11, 12, 13, 14, 15}  # configuring、cleaningup、shuttingdown、activating、deactivating、errorprocessing
STATE_NAMES = {0: 'unknown', 1: 'unconfigured', 2: 'inactive', 3: 'active', 4: 'finalized', 10: 'configuring',
               11: 'cleaningup', 12: 'shuttingdown', 13: 'activating', 14: 'deactivating', 15: 'errorprocessing'}


class Supervisor:
    """node_names 照啟動的順序。update(name, state, now) 記下問到的狀態（None = 問不到）；actions(now) 回傳現在要做的
    [(名稱, transition id)]。"""

    def __init__(self, node_names, grace_sec=3.0, miss_limit=MISS_LIMIT):
        self.names = list(node_names)
        self.grace_sec = grace_sec
        self.miss_limit = miss_limit
        self.misses = dict.fromkeys(self.names, 0)  # 連續問不到幾次
        self.state = dict.fromkeys(self.names)
        self.since = dict.fromkeys(self.names)  # 進入目前這個狀態的時間
        self.busy = set()  # 已經送了 change_state、還沒回來的
        self.chain = set()  # 這裡 configure 成功的：一變成 inactive 就 activate

    def update(self, name, state, now):
        """記下問到的狀態；state None（問不到）連續 miss_limit 次才記成 None（之前照舊）。回傳記下來的狀態。"""
        if state is None:
            self.misses[name] += 1
            if self.misses[name] < self.miss_limit and self.state[name] is not None:
                return self.state[name]
        else:
            self.misses[name] = 0
        if state != self.state[name]:
            self.state[name] = state
            self.since[name] = now
        return self.state[name]

    def actions(self, now):
        out = []
        ready_since = None  # 前面的節點最後一個變成 active 的時間
        for name in self.names:
            st = None if self.misses[name] else self.state[name]  # 這次問不到：不知道現在的狀態，等
            if st != ACTIVE:
                start = self.since[name]
                if start is not None and ready_since is not None:
                    start = max(start, ready_since)
                waited = start is not None and now - start >= self.grace_sec
                if name not in self.busy and st == UNCONFIGURED and waited:
                    out.append((name, CONFIGURE))
                elif name not in self.busy and st == INACTIVE and (waited or name in self.chain):
                    self.chain.discard(name)
                    out.append((name, ACTIVATE))
                break  # 前面的還沒好，後面的先不動
            ready_since = self.since[name] if ready_since is None else max(ready_since, self.since[name])
        return out

    def started(self, name):
        self.busy.add(name)

    def finished(self, name, now, ok=False, transition=None):
        """change_state 回來了（成功、失敗、逾時都算）：失敗的話 grace_sec 後再試；configure 成功就接著 activate。"""
        self.busy.discard(name)
        self.since[name] = now
        if ok and transition == CONFIGURE:
            self.chain.add(name)
