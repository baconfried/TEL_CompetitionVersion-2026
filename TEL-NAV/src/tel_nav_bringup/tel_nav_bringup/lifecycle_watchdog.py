"""lifecycle_watchdog 節點：map_server、AMCL 當掉重開後，把它們重新 configure、activate（判斷和原因見 lifecycle_watch.py）。

參數：node_names（照啟動順序，預設 map_server、amcl）、grace_sec（3）、call_timeout_sec（change_state 的逾時，5）、
get_timeout_sec（get_state 的逾時，1：問到剛死掉的程式時不要等太久）。
AMCL 重新啟動後從 amcl.yaml 的起始框開始，nav_bridge 看到它重開會用 roboRIO 的 /rio/pose 重設（tel_nav_bridge/amcl_watch.py）。

11/11：也訂閱每個節點的 transition_event。節點開始轉換（例如 inactive → activating）時會先發一筆，轉換的 callback
（on_activate）跑完才回答 get_state；controller_server 沒有 roboRIO 時一直卡在 activating 等 TF，以前 watchdog 就記成
「→ None」。現在問不到、而最後一筆 transition_event 說它正在轉換時，記成那個轉換中的狀態（activating 等），不是 None。
"""

import time

import rclpy
from lifecycle_msgs.msg import Transition, TransitionEvent
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .lifecycle_watch import STATE_NAMES, TRANSITION_STATES, Supervisor

POLL_SEC = 0.5


class LifecycleWatchdog(Node):

    def __init__(self):
        super().__init__('lifecycle_watchdog')
        names = list(self.declare_parameter('node_names', ['map_server', 'amcl']).value)
        grace = self.declare_parameter('grace_sec', 3.0).value
        self.timeout = self.declare_parameter('call_timeout_sec', 5.0).value
        self.get_timeout = self.declare_parameter('get_timeout_sec', 1.0).value
        self.sup = Supervisor(names, grace)
        self.get = {n: self.create_client(GetState, f'/{n}/get_state') for n in names}
        self.change = {n: self.create_client(ChangeState, f'/{n}/change_state') for n in names}
        self.last_event = dict.fromkeys(names)  # 名稱 → 最後一筆 transition_event 的 goal_state.id
        for n in names:
            self.create_subscription(TransitionEvent, f'/{n}/transition_event',
                                     lambda m, n=n: self.last_event.__setitem__(n, m.goal_state.id), 10)
        self.pending_get = {}  # 名稱 → (future, 送出的時間)
        self.pending_change = {}  # 名稱 → (future, 送出的時間, transition)
        self.create_timer(POLL_SEC, self.tick)
        self.get_logger().info(f'看著 {", ".join(names)}：當掉重開後 {grace:.0f} s 還沒啟動就自己 configure、activate')

    def tick(self):
        now = time.monotonic()
        for name, client in self.get.items():
            entry = self.pending_get.get(name)
            if entry is not None:
                future, sent = entry
                if not future.done() and now - sent < self.get_timeout:
                    continue
                if not future.done():
                    client.remove_pending_request(future)
                    self._set_state(name, self._busy_state(name), now)
                del self.pending_get[name]
            if not client.service_is_ready():
                self._set_state(name, None, now)
                continue
            future = client.call_async(GetState.Request())
            future.add_done_callback(lambda f, n=name: self._on_state(n, f))
            self.pending_get[name] = (future, now)
        for name, (future, sent, transition) in list(self.pending_change.items()):
            if not future.done() and now - sent >= self.timeout:
                self.change[name].remove_pending_request(future)
                del self.pending_change[name]
                self.sup.finished(name, now)
                self.get_logger().error(f'{name} 的 change_state（{transition}）{self.timeout:.0f} s 沒回應，等一下再試')
        for name, transition in self.sup.actions(now):
            if not self.change[name].service_is_ready():
                continue
            req = ChangeState.Request()
            req.transition.id = transition
            future = self.change[name].call_async(req)
            future.add_done_callback(lambda f, n=name, t=transition: self._on_change(n, t, f))
            self.pending_change[name] = (future, now, transition)
            self.sup.started(name)
            self.get_logger().warning(
                f'{name} 是 {STATE_NAMES.get(self.sup.state[name], self.sup.state[name])} 超過 {self.sup.grace_sec:.0f} s'
                f'（當掉重開了？）：{"configure" if transition == Transition.TRANSITION_CONFIGURE else "activate"}')

    def _busy_state(self, name):
        """get_state 沒回應：最後一筆 transition_event 說正在轉換（activating 等）就是那個狀態，不然 None。"""
        ev = self.last_event[name]
        return ev if ev in TRANSITION_STATES else None

    def _set_state(self, name, state, now):
        old = self.sup.state[name]
        new = self.sup.update(name, state, now)
        if new != old:
            why = '' if new is not None or old is None else                 f'（連續 {self.sup.miss_limit} 次問不到：當掉了、正在 activate 等 TF，或 DDS 收不到）'
            self.get_logger().info(f'{name}：{STATE_NAMES.get(old, old)} → {STATE_NAMES.get(new, new)}{why}')

    def _on_state(self, name, future):
        try:
            state = future.result().current_state.id
        except Exception:  # noqa: BLE001（服務在回應前不見了）
            state = None
        self._set_state(name, state, time.monotonic())

    def _on_change(self, name, transition, future):
        self.pending_change.pop(name, None)
        try:
            ok = future.result().success
        except Exception:  # noqa: BLE001
            ok = False
        self.sup.finished(name, time.monotonic(), ok, transition)
        what = 'configure' if transition == Transition.TRANSITION_CONFIGURE else 'activate'
        if ok:
            self.get_logger().info(f'{name} {what} 好了')
        else:
            self.get_logger().error(f'{name} {what} 失敗，等一下再試')


def main(args=None):
    rclpy.init(args=args)
    node = LifecycleWatchdog()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
