"""fake_rio 總結的「每場開始時 designated 回到 −1」（match_start_check）、aim 的檢查（aim_check）、--aim-pose 的位姿。
fake_rio 要 pyntcore，沒有時跳過。"""

import pytest

pytest.importorskip('ntcore')

from tel_vision_bridge.fake_rio import MATCH_SEC, aim_check, aim_pose, match_start_check  # noqa: E402

START = 15.02  # 這一場 DRIVE 開始的 server 時間


def test_cleared_then_decided_quickly():
    # 上一場是 2；開始後 30 ms 回到 −1，150 ms 就判斷出來（真的 led_detector 一開場就看到燈環）
    ok, text = match_start_check([(1.0, -1), (7.4, 2), (15.05, -1), (15.17, 2)], START)
    assert ok, text


def test_already_minus_one():
    # 上一場沒判斷出來：vision_bridge 跟上次一樣就不送，開始後第一筆就是這一場判斷出來的那格
    ok, text = match_start_check([(1.0, -1), (15.16, 2)], START)
    assert ok and '已經是 -1' in text


def test_old_value_kept():
    ok, text = match_start_check([(1.0, -1), (7.4, 2)], START)
    assert not ok and '沒再收到' in text


def test_minus_one_too_late():
    assert not match_start_check([(7.4, 2), (15.7, -1)], START)[0]


def test_other_value_first():
    assert not match_start_check([(7.4, 2), (15.1, 0), (15.2, -1)], START)[0]


def test_value_read_with_drive_is_before_start():
    # 跟 DRIVE 同一圈讀到的值是開始前送的：上一場的 2 還留著
    assert not match_start_check([(7.4, -1), (START, 2)], START)[0]


def test_nothing_received():
    ok, text = match_start_check([], START)
    assert not ok and '沒有' in text


# ---- aim 的檢查（aim_check）、--aim-pose 的位姿 ----

TIMELINE = [(0.0, 'DISABLED', -1), (2.0, 'DRIVE', -1), (5.0, 'IDLE', -1), (5.02, 'AIM', 6), (7.02, 'SHOOT', 6),
            (8.52, 'AIM', 11), (10.02, 'SHOOT', 11), (11.52, 'DONE', -1)]


def aim(tc, target, recv_delay=0.06):
    return (tc + recv_delay, float(target), 0.01, tc)


def test_aim_check_ok():
    aims = [aim(5.1, 6), aim(7.5, 6), aim(9.0, 11), aim(11.4, 11)]
    assert aim_check(aims, TIMELINE) == (0, 0)


def test_aim_check_old_target_right_after_change_is_ok():
    # 8.52 換目標：Pi 還沒收到之前用舊的目標量的那幾筆不算錯
    assert aim_check([aim(8.56, 6)], TIMELINE) == (0, 0)
    assert aim_check([aim(9.2, 6)], TIMELINE) == (1, 0)


def test_aim_check_outside_shooting_phases():
    assert aim_check([aim(3.0, 6), aim(12.0, 11)], TIMELINE) == (0, 2)


def test_aim_pose_follows_the_match():
    assert aim_pose(1.0) == [1.0, 2.0, 0.0]        # DISABLED：起始框
    assert aim_pose(3.5)[0] == pytest.approx((1.0 + 4.55) / 2)  # DRIVE 一半
    assert abs(aim_pose(6.0)[2]) < 0.01            # AIM 6：中欄，車頭約 0°
    th = aim_pose(9.0)[2]                          # AIM 11：右欄（−y），車頭往右約 17°
    assert th == pytest.approx(-0.2965, abs=0.01)
    assert aim_pose(9.0 + MATCH_SEC)[2] == pytest.approx(th, abs=0.02)  # 下一場一樣
