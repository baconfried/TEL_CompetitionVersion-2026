"""lifecycle_watch.py：map_server、AMCL 當掉重開後什麼時候 configure、activate。"""

from tel_nav_bringup.lifecycle_watch import ACTIVATE, ACTIVE, CONFIGURE, INACTIVE, MISS_LIMIT, UNCONFIGURED, Supervisor


def test_nothing_known_yet():
    s = Supervisor(['map_server', 'amcl'])
    assert s.actions(100.0) == []  # 還沒問到任何狀態（程式還沒開）
    s.update('map_server', None, 1.0)
    assert s.actions(100.0) == []


def test_boot_left_to_lifecycle_manager():
    s = Supervisor(['map_server', 'amcl'], grace_sec=5.0)
    s.update('map_server', UNCONFIGURED, 0.0)
    s.update('amcl', UNCONFIGURED, 0.0)
    assert s.actions(1.0) == []  # 開機：lifecycle_manager 1 秒內就啟動好，不搶
    s.update('map_server', ACTIVE, 0.6)
    s.update('amcl', ACTIVE, 0.9)
    assert s.actions(10.0) == []


def test_restart_configure_then_activate_right_away():
    s = Supervisor(['map_server', 'amcl'], grace_sec=5.0)
    s.update('map_server', ACTIVE, 0.0)
    s.update('amcl', ACTIVE, 0.0)
    for k in range(MISS_LIMIT):  # 當掉：連續問不到
        s.update('amcl', None, 20.0 + 0.5 * k)
    assert s.state['amcl'] is None
    assert s.actions(21.0) == []  # 問不到：等
    s.update('amcl', UNCONFIGURED, 22.0)  # launch 重開了
    assert s.actions(26.9) == []
    assert s.actions(27.0) == [('amcl', CONFIGURE)]
    s.started('amcl')
    assert s.actions(27.5) == []  # 送了還沒回來：不重送
    s.finished('amcl', 27.6, ok=True, transition=CONFIGURE)
    s.update('amcl', INACTIVE, 27.6)
    assert s.actions(27.6) == [('amcl', ACTIVATE)]  # 這裡 configure 的：馬上 activate
    s.started('amcl')
    s.finished('amcl', 27.7, ok=True, transition=ACTIVATE)
    s.update('amcl', ACTIVE, 27.7)
    assert s.actions(60.0) == []


def test_inactive_not_ours_waits_grace():
    s = Supervisor(['amcl'], grace_sec=5.0)
    s.update('amcl', INACTIVE, 0.0)  # 別人 configure 的（例如 lifecycle_manager 正在啟動）
    assert s.actions(4.9) == []
    assert s.actions(5.0) == [('amcl', ACTIVATE)]


def test_failed_call_retries_after_grace():
    s = Supervisor(['amcl'], grace_sec=5.0)
    s.update('amcl', UNCONFIGURED, 0.0)
    assert s.actions(5.0) == [('amcl', CONFIGURE)]
    s.started('amcl')
    s.finished('amcl', 10.0)  # 逾時或失敗，狀態沒變
    assert s.actions(14.0) == []
    assert s.actions(15.0) == [('amcl', CONFIGURE)]


def test_order_map_server_first():
    s = Supervisor(['map_server', 'amcl'], grace_sec=5.0)
    s.update('map_server', UNCONFIGURED, 0.0)
    s.update('amcl', INACTIVE, 0.0)
    assert s.actions(10.0) == [('map_server', CONFIGURE)]  # amcl 等 map_server 好了再說
    s.update('map_server', None, 11.0)  # map_server 不見了：amcl 也先不動
    assert s.actions(20.0) == []
    s.update('map_server', ACTIVE, 21.0)
    assert s.actions(21.0) == []  # 前面的剛好全部 active：amcl 從現在開始等 grace_sec
    assert s.actions(26.0) == [('amcl', ACTIVATE)]


def test_nav2_boot_does_not_race_lifecycle_manager():
    """Nav2 開機（11/10 遇過）：lifecycle_manager 先 configure 全部，再照順序 activate；planner_server 等 TF 卡了 10 s，
    後面的 velocity_smoother 早就 inactive 超過 grace_sec。planner 一好，manager 馬上 activate velocity_smoother，
    watchdog 不能搶（搶了 manager 會 activate 失敗、整個開機中止）。"""
    names = ['controller_server', 'planner_server', 'velocity_smoother', 'bt_navigator']
    s = Supervisor(names, grace_sec=3.0)
    s.update('controller_server', ACTIVE, 0.0)
    s.update('planner_server', INACTIVE, 0.0)
    s.update('velocity_smoother', INACTIVE, 0.0)
    s.update('bt_navigator', INACTIVE, 0.0)
    assert s.actions(0.5) == []
    s.update('planner_server', None, 0.6)  # activate 中、等 TF：問不到
    for k in range(20):
        assert s.actions(1.0 + k * 0.5) == []
    s.update('planner_server', ACTIVE, 11.0)
    assert s.actions(11.0) == []
    assert s.actions(13.9) == []  # velocity_smoother inactive 很久了，但 planner 剛好：再等 3 s
    s.update('velocity_smoother', ACTIVE, 11.2)  # manager activate 它了
    s.update('bt_navigator', ACTIVE, 12.0)
    assert s.actions(20.0) == []
    # 之後 bt_navigator 當掉重開：照常 grace_sec 後 configure
    s.update('bt_navigator', UNCONFIGURED, 30.0)
    assert s.actions(32.9) == []
    assert s.actions(33.0) == [('bt_navigator', CONFIGURE)]


def test_manager_gave_up_watchdog_finishes_bringup():
    # manager 開機失敗、停在半路：前面的 active 之後，下一個等 grace_sec 由 watchdog 接著做
    s = Supervisor(['planner_server', 'velocity_smoother'], grace_sec=3.0)
    s.update('planner_server', ACTIVE, 0.0)
    s.update('velocity_smoother', INACTIVE, 0.0)
    assert s.actions(1.0) == []
    assert s.actions(3.0) == [('velocity_smoother', ACTIVATE)]


def test_single_miss_not_counted():
    # 一兩次沒回應（節點忙著 activate、DDS 慢一下）不算不見了，照舊記著；連續 MISS_LIMIT 次才算
    s = Supervisor(['amcl'], grace_sec=5.0)
    s.update('amcl', ACTIVE, 0.0)
    for k in range(MISS_LIMIT - 1):
        assert s.update('amcl', None, 1.0 + k) == ACTIVE
    assert s.update('amcl', ACTIVE, 5.0) == ACTIVE and s.since['amcl'] == 0.0  # 中間又回答了：重新算
    for k in range(MISS_LIMIT - 1):
        s.update('amcl', None, 6.0 + k)
    assert s.state['amcl'] == ACTIVE
    assert s.update('amcl', None, 10.0) is None and s.since['amcl'] == 10.0
    # 從來沒問到過：第一次問不到就是 None
    s2 = Supervisor(['amcl'])
    assert s2.update('amcl', None, 0.0) is None


def test_no_action_while_not_answering():
    # inactive 很久的節點，問不到一次（可能正在 activate）：雖然還記著 inactive，也不能送 activate
    s = Supervisor(['amcl'], grace_sec=3.0)
    s.update('amcl', INACTIVE, 0.0)
    s.update('amcl', None, 10.0)
    assert s.state['amcl'] == INACTIVE and s.actions(10.0) == []
    s.update('amcl', INACTIVE, 10.5)  # 又回答 inactive：照常（since 沒變，已經等超過 grace）
    assert s.actions(10.5) == [('amcl', ACTIVATE)]


def test_activating_waits_and_blocks_later_nodes():
    # 問不到但 transition_event 說 activating（controller_server 等 TF）：不動作、後面的也先不動
    s = Supervisor(['controller_server', 'planner_server'], grace_sec=3.0)
    s.update('controller_server', INACTIVE, 0.0)
    s.update('planner_server', INACTIVE, 0.0)
    assert s.update('controller_server', 13, 1.0) == 13  # activating
    assert s.actions(100.0) == []
    s.update('controller_server', ACTIVE, 101.0)
    assert s.actions(104.0) == [('planner_server', ACTIVATE)]
