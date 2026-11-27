"""sim.py：模擬測試（這裡跑 25 次，約 6 秒；300 次用 python -m tel_opponents.sim --runs 300）。"""

from tel_opponents import sim


def test_sim_25_runs():
    runs = sim.run_many(25, seed=0)
    lines = []
    checks, _ = sim.summarize(runs, out=lines.append)
    result = {name: ok for name, ok, _ in checks}
    # 25 次的比例太吵，只檢查穩的幾項（300 次的全部檢查見 sim.py）
    for name in ('位置誤差中位數', '位置誤差 95%', '開始動的判斷', '停下來的判斷', '確認後漏掉'):
        assert result[name], '\n'.join(lines)


def test_pi_test_scenario_is_well_formed():
    from tel_nav_bringup import opponent_sim
    opps = opponent_sim.pi_test_opponents()
    assert [o.id for o in opps] == [1, 2]
    # A 有開有停、原地轉不算在動；B 一直停著
    changes = opps[0].motion_changes()
    assert [m for _, m in changes] == [True, False, True, False, True, False]
    spin_t = opps[0].route.segments[5][0] + 0.5
    assert not opps[0].moving_at(spin_t)
    assert opponent_sim.pi_test_duration() > 30
