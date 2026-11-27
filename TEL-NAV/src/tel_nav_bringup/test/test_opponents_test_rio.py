"""opponents_test_rio 的判斷（第 5 部分）：用劇本的真實位置造出「完美」和「有問題」的 /pi/opponents。"""

from tel_nav_bringup import opponent_sim
from tel_nav_bringup.opponents_test_rio import analyze, summarize


def perfect(opps, latency=0.1, period=0.1, b_delay=0.8, flag_delay=0.5):
    """每 0.1 s 一筆：A 照真實位置（在不在動晚 flag_delay 秒）、B 開始動 b_delay 秒後才送。"""
    msgs = []
    b_move = next(t for t, m in opps[1].motion_changes() if m)
    dur = opponent_sim.pi_test_duration()
    tau = 0.05
    while tau < dur:
        out = []
        for o in opponent_sim.truth(opps, tau):
            if o[0] == 2 and tau < b_move + b_delay:
                continue
            mv = opps[o[0] - 1].moving_at(max(tau - flag_delay, 0.0))
            out.append((o[0], o[1], o[2], o[3], o[4], 1 if mv else 0))
        msgs.append((tau + latency, tau, out))
        tau += period
    return msgs


def test_perfect_passes():
    opps = opponent_sim.pi_test_opponents()
    r = analyze(perfect(opps), opps, t0=0.0)
    lines = []
    assert summarize(r, out=lines.append), '\n'.join(lines)
    assert r['false'] == 0 and r['missing'] == 0 and r['b_before'] == 0


def test_problems_detected():
    opps = opponent_sim.pi_test_opponents()
    # B 只是參考：停著也送、開動後 3 s 才送都不影響 PASS；太舊 → NG；上半場有送 → NG
    assert summarize(analyze(perfect(opps, b_delay=-100.0), opps), out=lambda s: None)
    r = analyze(perfect(opps, b_delay=3.0), opps)
    assert summarize(r, out=lambda s: None) and r['b_first_after'] >= 3.0
    assert not summarize(analyze(perfect(opps, latency=0.4), opps), out=lambda s: None)
    assert not summarize(analyze(perfect(opps), opps, first_half_msgs=3), out=lambda s: None)
    # 在不在動判斷太慢 → NG
    assert not summarize(analyze(perfect(opps, flag_delay=1.6), opps), out=lambda s: None)
    # 假目標
    msgs = [(rx, tau, out + [(9, 0.5, 3.5, 0.0, 0.0, 0)]) for rx, tau, out in perfect(opps)]
    r = analyze(msgs, opps)
    assert r['false'] == len(msgs) and not summarize(r, out=lambda s: None)
