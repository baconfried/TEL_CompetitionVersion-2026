"""GoalTracker：/rio/nav/goal、取消、Nav2 的回應 → 要送給 Nav2 的事、/pi/nav/status、速度指令的編號。"""

from tel_nav_bridge.nav_goal import (ABORTED, ARRIVED, CANCELED, FAILED, IDLE, NAVIGATING, SUCCEEDED,
                                     GoalTracker)


def kinds(tracker):
    return [(kind, g.id) for kind, g in tracker.take_actions()]


def start(tracker, goal_id=1, now=0.0, xytheta=(4.0, 2.0, 0.3)):
    """收到一個新目標、Nav2 接受。回傳 Goal。"""
    events = tracker.on_nt_goals([[goal_id, *xytheta]], now)
    assert events[0][0] == 'new'
    goal = events[0][1]
    assert kinds(tracker) == [('send', goal_id)]
    assert tracker.on_goal_response(goal, True) == ('accepted', goal)
    return goal


def test_boot_status_is_idle_without_goal():
    t = GoalTracker()
    assert t.status == (0, IDLE)
    assert t.cmd_goal_id() is None
    assert t.take_actions() == []


def test_new_goal_reports_navigating_before_nav2_answers():
    t = GoalTracker()
    events = t.on_nt_goals([[1, 4.0, 2.0, 0.3]], 10.0)
    goal = events[0][1]
    assert (goal.id, goal.x, goal.y, goal.theta) == (1, 4.0, 2.0, 0.3)
    assert t.status == (1, NAVIGATING)
    assert kinds(t) == [('send', 1)]
    assert t.cmd_goal_id() is None  # Nav2 還沒接受：速度指令還不是這個目標的
    t.on_goal_response(goal, True)
    assert t.cmd_goal_id() == 1
    assert t.take_actions() == []


def test_same_id_is_a_resend_not_a_new_goal():
    t = GoalTracker()
    start(t, 3)
    events = t.on_nt_goals([[3, 9.0, 9.0, 0.0]], 1.0)
    assert events == [('duplicate', 3)]
    assert t.take_actions() == []
    assert t.goal.x == 4.0


def test_arrived_after_navigating_long_enough():
    t = GoalTracker()
    goal = start(t, 1, now=0.0)
    assert t.on_result(goal, SUCCEEDED, 2.0) == ('arrived', goal)
    assert t.status == (1, ARRIVED)
    assert t.cmd_goal_id() == 1  # 到達後 roboRIO 還沒取消前照轉（Nav2 最後的 0 速度）
    events = t.on_nt_goals([[1]], 2.1)  # roboRIO 接手（enterFinal）就取消
    assert events == [('cancel', 1)]
    assert t.status == (1, IDLE)
    assert t.cmd_goal_id() is None
    assert t.take_actions() == []  # Nav2 已經結束了，不用再取消


def test_fast_arrival_holds_navigating_first():
    # 車子本來就在目標點上：Nav2 馬上成功，但 roboRIO 要先看過一次「導航中」，「到達」才算數
    t = GoalTracker(min_navigating_sec=0.15)
    goal = start(t, 2, now=5.0)
    assert t.on_result(goal, SUCCEEDED, 5.03) == ('arrived_hold', goal)
    assert t.status == (2, NAVIGATING)
    assert t.cmd_goal_id() == 2
    assert t.poll(5.10) is None
    assert t.status == (2, NAVIGATING)
    assert t.poll(5.15) == ('arrived', goal)
    assert t.status == (2, ARRIVED)
    assert t.poll(5.2) is None


def test_cancel_during_hold_never_reports_arrived():
    t = GoalTracker(min_navigating_sec=0.15)
    goal = start(t, 2, now=5.0)
    t.on_result(goal, SUCCEEDED, 5.01)
    t.on_nt_goals([[2]], 5.05)
    assert t.status == (2, IDLE)
    assert t.poll(5.5) is None
    assert t.status == (2, IDLE)


def test_aborted_reports_failed_and_stops_forwarding():
    t = GoalTracker()
    goal = start(t, 4)
    assert t.on_result(goal, ABORTED, 1.0) == ('failed', goal, ABORTED)
    assert t.status == (4, FAILED)
    assert t.cmd_goal_id() is None
    t.on_nt_goals([[4]], 1.1)  # roboRIO 改走直線時取消
    assert t.status == (4, IDLE)
    assert t.take_actions() == []


def test_unrequested_cancel_by_nav2_is_failure():
    t = GoalTracker()
    goal = start(t, 4)
    assert t.on_result(goal, CANCELED, 1.0)[0] == 'failed'
    assert t.status == (4, FAILED)


def test_rejected_or_nav2_missing_reports_failed():
    t = GoalTracker()
    goal = t.on_nt_goals([[7, 1.0, 1.0, 0.0]], 0.0)[0][1]
    assert kinds(t) == [('send', 7)]
    assert t.on_goal_response(goal, False) == ('failed', goal, 'rejected')
    assert t.status == (7, FAILED)
    assert t.cmd_goal_id() is None
    t.on_nt_goals([[7]], 0.1)
    assert t.take_actions() == []  # 沒有在 Nav2 上的目標，不用取消


def test_cancel_sends_cancel_to_nav2():
    t = GoalTracker()
    goal = start(t, 5)
    assert t.on_nt_goals([[5]], 1.0) == [('cancel', 5)]
    assert t.status == (5, IDLE)
    assert kinds(t) == [('cancel', 5)]
    assert t.cmd_goal_id() is None
    # Nav2 回報取消了：舊目標的結果不理
    assert t.on_result(goal, CANCELED, 1.05) == ('ignored', goal, CANCELED)
    assert t.status == (5, IDLE)
    assert t.take_actions() == []


def test_cancel_before_nav2_accepts_waits_for_accept():
    t = GoalTracker()
    goal = t.on_nt_goals([[5, 1.0, 1.0, 0.0]], 0.0)[0][1]
    assert kinds(t) == [('send', 5)]
    t.on_nt_goals([[5]], 0.01)
    assert t.take_actions() == []  # 還沒有 goal handle，取消送不出去
    assert t.on_goal_response(goal, True) is None
    assert kinds(t) == [('cancel', 5)]


def test_stale_cancel_is_ignored():
    t = GoalTracker()
    start(t, 6)
    assert t.on_nt_goals([[5]], 1.0) == [('stale_cancel', 5)]
    assert t.status == (6, NAVIGATING)
    assert t.take_actions() == []
    assert t.cmd_goal_id() == 6


def test_regoal_in_same_loop_preempts_without_cancel():
    # roboRIO 換目標：同一個迴圈送「取消舊的」和「新目標」（sendAll，兩筆一起到）
    t = GoalTracker()
    old = start(t, 1)
    events = t.on_nt_goals([[1], [2, 3.0, 1.5, 0.2]], 1.0)
    assert [e[0] for e in events] == ['cancel', 'new']
    assert t.status == (2, NAVIGATING)
    assert kinds(t) == [('send', 2)]  # Nav2 收到新目標會搶先中止舊的，不用另外取消
    assert t.cmd_goal_id() is None  # 新目標 Nav2 還沒接受
    new = t.goal
    # 舊目標被搶先中止（ABORTED）：不能當成新目標失敗
    assert t.on_result(old, ABORTED, 1.01)[0] == 'ignored'
    assert t.status == (2, NAVIGATING)
    t.on_goal_response(new, True)
    assert t.cmd_goal_id() == 2
    assert t.on_result(new, SUCCEEDED, 3.0) == ('arrived', new)
    assert t.status == (2, ARRIVED)


def test_new_goal_without_cancel_also_preempts():
    t = GoalTracker()
    start(t, 1)
    t.on_nt_goals([[2, 3.0, 1.5, 0.2]], 1.0)
    assert kinds(t) == [('send', 2)]


def test_cancel_then_new_goal_next_loop():
    # 取消後下一個迴圈才來新目標（換了一個開車的指令）：取消照送、新目標也直接送
    t = GoalTracker()
    old = start(t, 3)
    t.on_nt_goals([[3]], 1.0)
    assert kinds(t) == [('cancel', 3)]
    t.on_nt_goals([[4, 2.0, 2.0, 0.0]], 1.02)
    assert kinds(t) == [('send', 4)]
    assert t.status == (4, NAVIGATING)
    new = t.goal
    t.on_result(old, ABORTED, 1.03)  # Nav2 把被取消的舊目標中止（被新目標搶先）
    assert t.status == (4, NAVIGATING)
    t.on_goal_response(new, True)
    assert t.cmd_goal_id() == 4


def test_late_accept_of_replaced_goal_does_not_cancel_new_one():
    t = GoalTracker()
    first = t.on_nt_goals([[1, 1.0, 1.0, 0.0]], 0.0)[0][1]
    t.on_nt_goals([[2, 2.0, 2.0, 0.0]], 0.01)
    assert kinds(t) == [('send', 1), ('send', 2)]
    assert t.on_goal_response(first, True) is None
    assert t.take_actions() == []  # 舊的會被 Nav2 搶先中止，不用取消（取消的話是送給舊的 handle，也不會影響新的）
    assert t.cmd_goal_id() is None


def test_disconnect_resets_and_same_id_after_reboot_is_new():
    # roboRIO 重開機：先斷線（目標作廢、Nav2 取消），重連後編號從 1 重來
    t = GoalTracker()
    start(t, 1, xytheta=(4.0, 2.0, 0.3))
    old = t.reset()
    assert old.id == 1
    assert t.status == (0, IDLE)
    assert kinds(t) == [('cancel', 1)]
    assert t.cmd_goal_id() is None
    events = t.on_nt_goals([[1, 5.0, 1.0, 0.0]], 10.0)
    assert events[0][0] == 'new' and events[0][1].x == 5.0
    assert t.status == (1, NAVIGATING)
    assert kinds(t) == [('send', 1)]


def test_reset_without_goal():
    t = GoalTracker()
    assert t.reset() is None
    assert t.take_actions() == []


def test_invalid_values_are_ignored():
    t = GoalTracker()
    start(t, 1)
    events = t.on_nt_goals([[], [2, 1.0], [3, 1.0, 2.0], [float('nan'), 1.0, 1.0, 0.0], [4, 1.0, float('inf'), 0.0]], 1.0)
    assert [e[0] for e in events] == ['invalid'] * 5
    assert t.status == (1, NAVIGATING)
    assert t.take_actions() == []


def test_float_ids_are_rounded():
    t = GoalTracker()
    start(t, 8)
    assert t.on_nt_goals([[8.0000001]], 1.0) == [('cancel', 8)]


def test_extra_elements_after_four_are_ignored():
    t = GoalTracker()
    events = t.on_nt_goals([[9, 1.0, 2.0, 0.5, 99.0]], 0.0)
    g = events[0][1]
    assert (g.id, g.x, g.y, g.theta) == (9, 1.0, 2.0, 0.5)


def test_result_after_arrived_is_ignored():
    t = GoalTracker()
    goal = start(t, 1)
    t.on_result(goal, SUCCEEDED, 1.0)
    assert t.on_result(goal, ABORTED, 1.1)[0] == 'ignored'
    assert t.status == (1, ARRIVED)
