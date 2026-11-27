from tel_vision_bridge.match_state import MatchTracker


def feed(tracker, *phases, half='FIRST'):
    """依序送幾筆 /rio/phase，回傳每一筆是不是新的一場開始。"""
    return [tracker.update([half, p, '']) for p in phases]


def test_boot_value_then_first_drive_starts_match():
    m = MatchTracker()
    # roboRIO 開機時送的是 FIRST, DISABLED, ''
    assert feed(m, 'DISABLED', 'IDLE') == [False, False]
    assert m.match_id == 0 and not m.in_match
    assert feed(m, 'DRIVE') == [True]
    assert m.match_id == 1 and m.in_match
    assert m.phase == 'DRIVE' and m.half == 'FIRST'


def test_idle_gaps_and_later_drives_do_not_restart():
    m = MatchTracker()
    starts = feed(m, 'DISABLED', 'DRIVE', 'IDLE', 'AIM', 'SHOOT', 'IDLE', 'DRIVE', 'AIM', 'SHOOT')
    assert starts == [False, True] + [False] * 7
    assert m.match_id == 1 and m.in_match


def test_disabled_or_done_ends_match():
    m = MatchTracker()
    assert feed(m, 'DRIVE', 'AIM', 'SHOOT', 'DONE') == [True, False, False, False]
    assert not m.in_match
    assert feed(m, 'DISABLED', 'DRIVE') == [False, True]
    assert m.match_id == 2
    # 比賽中被 disable（Driver Station 斷線）再 enable：當成新的一場（LED 重新判斷）
    assert feed(m, 'DISABLED', 'DRIVE') == [False, True]
    assert m.match_id == 3


def test_boot_in_the_middle_of_aim_counts_as_start():
    m = MatchTracker()
    assert feed(m, 'AIM', 'SHOOT', 'DRIVE') == [True, False, False]
    assert m.match_id == 1


def test_half_change_starts_new_match():
    m = MatchTracker()
    assert feed(m, 'DRIVE', 'AIM', half='FIRST') == [True, False]
    assert feed(m, 'AIM', half='SECOND') == [True]
    assert m.half == 'SECOND' and m.match_id == 2


def test_target_and_malformed_values():
    m = MatchTracker()
    assert m.update(['FIRST', 'AIM', 'CENTER_TOP']) is True
    assert m.target == 'CENTER_TOP'
    assert m.update(['FIRST', 'SHOOT']) is False  # 沒有第三個元素
    assert m.target == ''
    assert m.update([]) is False
    assert m.update(None) is False
    assert m.phase == 'SHOOT'
    # 不認得的階段：記下來，但不影響比賽中與否
    assert m.update(['FIRST', 'TELEOP', '']) is False
    assert m.phase == 'TELEOP' and m.in_match
