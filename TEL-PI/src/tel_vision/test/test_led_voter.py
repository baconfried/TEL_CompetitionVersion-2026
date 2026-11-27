import pytest

from tel_vision.led_voter import OFF_CENTER, DesignatedCellVoter, LedMatchState


def feed(voter, votes):
    for v in votes:
        voter.add(v)
    return voter.result


def test_four_of_six():
    assert feed(DesignatedCellVoter(), [1, 1, 1]) is None
    assert feed(DesignatedCellVoter(), [1, 1, 1, 1]) == 1
    assert feed(DesignatedCellVoter(), [1, 2, 1, 2, 1, 2]) is None
    assert feed(DesignatedCellVoter(), [1, None, 1, None, 1, 1]) == 1
    assert feed(DesignatedCellVoter(), [1, None, None, 1, None, 1]) is None


def test_abstentions_take_a_slot():
    # 偶爾出現的雜訊票被棄權隔開：6 幀裡湊不滿 4 票
    v = DesignatedCellVoter()
    for _ in range(20):
        feed(v, [2, None, None])
    assert v.result is None


def test_keeps_last_result_when_not_enough_votes():
    v = DesignatedCellVoter()
    feed(v, [0, 0, 0, 0])
    assert feed(v, [None, None, None, 2, 2, 2]) == 0  # 2 只有 3 票：沿用 0
    assert v.recent() == [None, None, None, 2, 2, 2]


def test_switches_after_four_new_votes():
    v = DesignatedCellVoter()
    feed(v, [0] * 6)
    assert feed(v, [2, 2, 2]) == 0
    assert feed(v, [2]) == 2


def test_off_center_frames_take_the_result_back():
    v = DesignatedCellVoter()
    feed(v, [2] * 4)
    assert feed(v, [OFF_CENTER] * 3) == 2  # 3 幀：還沿用
    assert feed(v, [OFF_CENTER]) is None  # 4 幀 ROI 對不準：收回，不要猜
    assert feed(v, [1] * 4) == 1
    # 太暗、不到 2 倍的幀（棄權）不會收回
    v2 = DesignatedCellVoter()
    feed(v2, [0] * 4)
    assert feed(v2, [None] * 6) == 0


def test_invalid_votes_are_abstentions_and_reset():
    v = DesignatedCellVoter()
    assert feed(v, [3, -1, 3, 'x', 3, 3]) is None
    assert v.recent() == [None] * 6
    feed(v, [1] * 4)
    v.reset()
    assert v.result is None and v.recent() == []


def test_window_must_fit_need():
    for window, need in [(6, 7), (6, 0), (6, 3)]:  # need 要超過一半：兩格不會同時夠票
        with pytest.raises(ValueError):
            DesignatedCellVoter(window, need)


def started(match_id=1, phase='DRIVE'):
    s = LedMatchState()
    s.on_match_id(match_id)
    s.on_phase(phase)
    return s


def test_new_match_resets_and_asks_for_minus_one():
    s = LedMatchState()
    assert s.on_match_id(0)  # 剛啟動：送 −1
    assert not s.on_match_id(0)
    s.on_phase('DRIVE')
    for _ in range(4):
        s.add(1)
    assert s.designated == 1
    assert s.on_match_id(1)
    assert s.designated == -1 and s.voter.recent() == []


def test_judges_only_in_match_phases():
    for phase in ('DRIVE', 'IDLE', 'AIM', 'SHOOT'):
        assert started(phase=phase).judging
    for phase in ('DISABLED', 'DONE', None, 'SOMETHING'):
        s = started(phase=phase)
        assert not s.judging
        assert s.add(1) == -1
        assert s.voter.recent() == []


def test_can_change_while_driving_then_freezes_at_aim():
    s = started()
    for _ in range(4):
        s.add(0)
    assert s.designated == 0 and not s.frozen
    for _ in range(4):
        s.add(2)  # 開車途中可以改（越近看得越準）
    assert s.designated == 2
    s.on_phase('IDLE')  # 指令交接的空檔
    s.on_phase('AIM')
    assert s.frozen and not s.judging
    for _ in range(6):
        s.add(1)
    assert s.designated == 2


def test_keeps_voting_at_aim_until_decided():
    s = started()
    s.add(1)
    s.add(None)
    s.on_phase('AIM')
    assert s.judging and s.designated == -1
    s.on_phase('SHOOT')  # roboRIO 等不到就先射九宮格；這邊照樣繼續判斷
    assert s.judging
    for _ in range(3):
        s.add(1)
    assert s.designated == 1 and s.frozen


def test_frozen_until_next_match():
    s = started()
    for _ in range(4):
        s.add(2)
    s.on_phase('AIM')
    s.on_phase('DONE')
    s.on_phase('DRIVE')  # 下一場的 DRIVE 比 /tel/match_id 先到：還沒重來前不處理
    assert s.frozen and not s.judging and s.designated == 2
    assert s.on_match_id(2)
    assert s.judging and s.designated == -1 and not s.reached_aim
