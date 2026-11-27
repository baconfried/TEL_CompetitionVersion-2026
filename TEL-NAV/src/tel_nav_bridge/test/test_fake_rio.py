"""fake_rio 總結用的檢查（速度指令的編號和時間、/pi/nav/status、heartbeat）和腳本。fake_rio 要 pyntcore，沒有時跳過。"""

import math

import pytest

pytest.importorskip('ntcore')

from tel_nav_bridge.fake_rio import (cmd_check, fake_nav2_travel_sec, goal_windows, heartbeat_check,  # noqa: E402
                                     odom_value, resent_before_up, script, script_goals, script_match_starts,
                                     status_check)

# 送出的目標：(時間, session, 編號, 目標點)；取消：(時間, session, 編號, 是不是換目標)
GOALS = [(10.0, 0, 1, (4.0, 2.0, 0.3)), (12.0, 0, 2, (5.0, 1.0, 0.0)), (13.0, 0, 3, (3.0, 1.5, 0.2))]
CANCELS = [(11.0, 0, 1, False), (13.0, 0, 2, True), (15.0, 0, 3, False)]


def cmd(recv, t, gid, session=0):
    return (recv, session, [1.0, 0.0, 0.3, t, float(gid)])


def test_goal_windows():
    w = goal_windows(GOALS, CANCELS, grace=0.15)
    assert w[(0, 1)] == [(10.0, 11.15)]
    assert w[(0, 2)] == [(12.0, 13.15)]
    assert w[(0, 3)] == [(13.0, 15.15)]


def test_cmd_check_good():
    log = [cmd(10.1, 10.09, 1), cmd(10.15, 10.14, 1), cmd(12.5, 12.49, 2), cmd(13.1, 13.09, 2), cmd(13.2, 13.19, 3)]
    n, not_forward, bad_id, (amin, amax), cleared = cmd_check(log, GOALS, CANCELS)
    assert (n, not_forward, bad_id, cleared) == (5, 0, 0, 0)
    assert amin == pytest.approx(0.01) and amax == pytest.approx(0.01)


def test_cmd_check_old_id_after_grace_and_time_not_forward():
    log = [cmd(10.1, 10.09, 1), cmd(11.3, 10.09, 1), cmd(13.2, 13.19, 2)]
    n, not_forward, bad_id, _, _ = cmd_check(log, GOALS, CANCELS)
    assert not_forward == 1  # 時間跟上一筆一樣
    assert bad_id == 2  # 目標 1 取消後 0.3 s、目標 2 換掉後 0.2 s 還在送


def test_cmd_check_sessions_are_separate():
    # roboRIO 重開機後編號從 1 重來：新的 session 的目標 1 跟舊的分開算，時間也分開算
    goals = [(10.0, 0, 1, (8.0, 2.0, 0.0)), (20.0, 1, 1, (4.0, 2.0, 0.3))]
    log = [cmd(10.5, 10.49, 1, 0), cmd(20.5, 20.49, 1, 1), cmd(18.0, 17.99, 1, 1)]
    _, not_forward, bad_id, _, _ = cmd_check(log, goals, [])
    assert not_forward == 1  # session 1 裡時間往回
    assert bad_id == 1  # session 1 的目標 1 在 20.0 才送


def test_cmd_check_cleared_command_after_restart():
    # 重開機後收到的第一筆是 nav_bridge 斷線時清掉的（編號 0、時間是斷線前的）：不算編號不對、也不算多舊
    goals = [(10.0, 0, 1, (8.0, 2.0, 0.0)), (20.0, 1, 1, (4.0, 2.0, 0.3))]
    log = [cmd(10.5, 10.49, 1, 0), cmd(19.0, 10.490001, 0, 1), cmd(20.5, 20.49, 1, 1)]
    n, not_forward, bad_id, (amin, amax), cleared = cmd_check(log, goals, [])
    assert (not_forward, bad_id, cleared) == (0, 0, 1)
    assert amax == pytest.approx(0.01)


def test_resent_before_up():
    restarts = [[11.0, 12.0]]
    assert resent_before_up(1, 10.9, restarts)  # 重開機前的擷取時間、重開機後才收到
    assert not resent_before_up(1, 12.1, restarts)
    assert not resent_before_up(0, 5.0, restarts)


def test_status_check():
    status = [(10.03, 0, 1, 1), (11.02, 0, 1, 0), (13.04, 0, 3, 1), (15.1, 0, 3, 0)]
    goals = GOALS[:1] + GOALS[2:]
    late_ack, no_idle, worst = status_check(status, goals, CANCELS)
    assert late_ack == [] and no_idle == []
    assert worst == pytest.approx(0.04)


def test_status_check_finds_missing_ack_and_idle():
    status = [(10.5, 0, 1, 1), (13.04, 0, 3, 1)]
    late_ack, no_idle, _ = status_check(status, GOALS, CANCELS)
    assert late_ack == [1, 2]  # 1 太慢、2 沒回（換目標的取消不檢查「待命」）
    assert no_idle == [1, 3]


def test_heartbeat_check_skips_restart_gap():
    times = [i * 0.1 for i in range(50)] + [7.0 + i * 0.1 for i in range(50)]
    rate, gap = heartbeat_check(times, [(5.5, 6.5)])
    assert rate == pytest.approx(10.0)
    assert gap == pytest.approx(0.1)
    rate, gap = heartbeat_check(times, [])
    assert gap == pytest.approx(2.1)


def test_script_goals_and_matches():
    goals = script_goals(2, True)
    assert goals[0] == (8.0, 2.0, 0.0)  # 重開機那一段
    assert len(goals) == 1 + 2 * 7  # 一場 6 次開車，其中一次換目標
    assert (3.0, 1.5, 0.2) in goals
    assert script_match_starts(2, True) == 3
    assert script_match_starts(1, False) == 1
    assert script(1, False, bridge_restart=True)[-2][0] == 'bridge_restart'
    assert script_goals(2, True) == [s[1] for s in script(2, True, True) if s[0] == 'drive'][:1] + goals[1:]


def test_fake_nav2_plan():
    assert fake_nav2_travel_sec(-1.0) is None
    assert fake_nav2_travel_sec(4.0) == 2.0


def test_odom_value():
    x, y, theta, vx, vy, w = odom_value(12.0)
    assert (x, y) == pytest.approx((6.0, -2.4))
    assert theta == pytest.approx(math.remainder(6.0, 2 * math.pi))
    assert (vx, vy, w) == (0.5, -0.25, 0.75)
