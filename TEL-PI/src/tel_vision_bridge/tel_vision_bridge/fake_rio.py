"""假的 roboRIO（NT server），沒有 roboRIO 時測 vision_bridge。不依賴 rclpy，Pi 和電腦上都能跑。

  Pi：  ros2 run tel_vision_bridge fake_rio          vision_bridge 用 nt_server:=127.0.0.1 連過來
  電腦：python -m tel_vision_bridge.fake_rio（在 src/tel_vision_bridge 底下執行）；Pi 連筆電的
        10.69.98.5:5810，Windows 防火牆要允許

照 roboRIO 的格式送 /rio/phase（一場：DISABLED → DRIVE → AIM → SHOOT → … → DONE，一直重複）、/rio/aim/target、
/rio/pose（50 Hz，繞圈並原地轉），每秒印出收到的 /pi/vision/heartbeat、designated、aim。

--duration 秒數：時間到印總結；heartbeat 沒在跳、開機或每場開始沒回到 -1、aim 的時間或目標編號不對、
             不是在 AIM／SHOOT 拍的時，結束碼是 1。
--aim-pose：位姿照比賽的樣子動（測 yolo_aim 用，見 aim_pose）：起始框 → 開到射擊點 → 對著目標那一欄。
"""

import argparse
import math
import os
import statistics
import sys
import tempfile
import time

import ntcore

# 一場（秒數, 階段, 目前目標名稱, /rio/aim/target），跟 roboRIO 的 PhaseReporter 一樣的名稱
MATCH = [
    (2.0, 'DISABLED', '', -1),
    (3.0, 'DRIVE', '', -1),
    (0.02, 'IDLE', '', -1),  # 指令交接的空檔
    (2.0, 'AIM', 'CENTER_TOP', 6),
    (1.5, 'SHOOT', 'CENTER_TOP', 6),
    (1.5, 'AIM', 'RIGHT_TEL', 11),
    (1.5, 'SHOOT', 'RIGHT_TEL', 11),
    (1.5, 'DONE', '', -1),
]
MATCH_SEC = sum(step[0] for step in MATCH)
SHOOTING_PHASES = ('AIM', 'SHOOT')

# --aim-pose 用：起始框、上半場的射擊點（離九宮格板底邊 x = 7.5 m 約 2.95 m）、三欄的 y（左欄在 +y）
START_XY = (1.0, 2.0)
SHOOT_XY = (4.55, 2.0)
BOARD_X = 7.5
COLUMN_Y = (2.9, 2.0, 1.1)
# 拍照時間前後這麼久以內，roboRIO 要是 AIM／SHOOT、目標編號一樣（Pi 收到階段改變要幾十 ms，算完又要幾十 ms）
AIM_TOLERANCE_SEC = 0.15


def step_at(t):
    """開始後 t 秒是一場裡的哪一步：(第幾場, 階段, 目標名稱, 目標編號)。"""
    n, rem = divmod(t, MATCH_SEC)
    for dur, phase, name, target in MATCH:
        if rem < dur:
            return int(n), phase, name, target
        rem -= dur
    return int(n), *MATCH[-1][1:]


def fake_pose(t):
    """繞 (2.0, 2.5) 半徑 0.5 m 的圓、原地以 0.8 rad/s 轉。"""
    a = 0.6 * t
    theta = math.remainder(0.8 * t, 2 * math.pi)
    return [2.0 + 0.5 * math.cos(a), 2.5 + 0.5 * math.sin(a), theta]


def aim_pose(t):
    """--aim-pose：DISABLED 停在起始框、DRIVE 直直開到射擊點、AIM／SHOOT 停在射擊點、車頭對著目標那一欄的底邊
    （幾何目標角，跟 roboRIO 一樣沒算板子往後仰），左右擺 ±0.5°（0.3 Hz）讓偏角有變化；IDLE、DONE 停在射擊點。"""
    rem = t % MATCH_SEC
    for dur, phase, _, target in MATCH:
        if rem < dur:
            break
        rem -= dur
    if phase == 'DISABLED':
        return [START_XY[0], START_XY[1], 0.0]
    if phase == 'DRIVE':
        f = rem / dur
        return [START_XY[0] + f * (SHOOT_XY[0] - START_XY[0]), START_XY[1] + f * (SHOOT_XY[1] - START_XY[1]), 0.0]
    theta = 0.0
    if phase in SHOOTING_PHASES and target >= 0:
        theta = math.atan2(COLUMN_Y[target // 4] - SHOOT_XY[1], BOARD_X - SHOOT_XY[0])
        theta += math.radians(0.5) * math.sin(2 * math.pi * 0.3 * t)
    return [SHOOT_XY[0], SHOOT_XY[1], theta]


def main(argv=None):
    p = argparse.ArgumentParser(description='假的 roboRIO（NT server）')
    p.add_argument('--listen', default='', help='聽哪個位址（預設全部）')
    p.add_argument('--port', type=int, default=5810)
    p.add_argument('--duration', type=float, default=0.0, help='跑幾秒（0 = 一直跑，Ctrl+C 結束）')
    p.add_argument('--aim-pose', action='store_true', help='位姿照比賽的樣子動（測 yolo_aim）；預設繞圈轉')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace', line_buffering=True)

    inst = ntcore.NetworkTableInstance.getDefault()
    inst.startServer(os.path.join(tempfile.gettempdir(), 'fake_rio_networktables.json'),
                     args.listen, 1735, args.port)
    phase_pub = inst.getStringArrayTopic('/rio/phase').publish()
    aimt_pub = inst.getIntegerTopic('/rio/aim/target').publish()
    pose_pub = inst.getDoubleArrayTopic('/rio/pose').publish(
        ntcore.PubSubOptions(sendAll=True, periodic=0.02))
    queue = ntcore.PubSubOptions(sendAll=True, pollStorage=100)
    hb_sub = inst.getIntegerTopic('/pi/vision/heartbeat').subscribe(0, queue)
    led_sub = inst.getIntegerTopic('/pi/vision/designated').subscribe(-99, queue)
    aim_sub = inst.getDoubleArrayTopic('/pi/vision/aim').subscribe([], queue)

    phase_pub.set(['FIRST', 'DISABLED', ''])
    aimt_pub.set(-1)
    print(f'假的 roboRIO：NT server 在 port {args.port}，一場 {MATCH_SEC:.1f} 秒')

    start = time.monotonic()
    last = (None, None)
    hb_times, led_log, aims = [], [], []  # aims：(收到的 server 時間, 目標編號, 偏角, 拍照時間)
    timeline = []  # (server 時間, 階段, /rio/aim/target)：有變化時記一筆
    pose_of = aim_pose if args.aim_pose else fake_pose
    match_starts = []  # 每場 DRIVE 開始的時間（server 時間）
    names = set()
    next_report = start + 1.0
    hb_count_1s, aim_count_1s, last_aim = 0, 0, None
    try:
        while True:
            now_wall = time.monotonic()
            t = now_wall - start
            if args.duration and t >= args.duration:
                break
            t_srv = ntcore._now() / 1e6  # server 的時間就是 NT server 時間
            n, phase, name, target = step_at(t)
            if (n, phase, name) != last[0]:
                if phase == 'DRIVE' and (last[0] is None or last[0][1] != 'DRIVE'):
                    match_starts.append(t_srv)
                phase_pub.set(['FIRST', phase, name])
                print(f'[{t:6.2f}] /rio/phase = FIRST {phase} {name}'.rstrip())
            if target != last[1]:
                aimt_pub.set(target)
            if (n, phase, name) != last[0] or target != last[1]:
                timeline.append((t_srv, phase, target))
            last = ((n, phase, name), target)
            pose_pub.set(pose_of(t) + [t_srv])
            inst.flush()

            for v in hb_sub.readQueue():
                hb_times.append(t_srv)
                hb_count_1s += 1
            for v in led_sub.readQueue():
                led_log.append((t_srv, v.value))
                print(f'[{t:6.2f}] /pi/vision/designated = {v.value}')
            for v in aim_sub.readQueue():
                a = v.value
                if len(a) < 3:
                    continue
                aims.append((t_srv, a[0], a[1], a[2]))
                aim_count_1s += 1
                last_aim = a
            for c in inst.getConnections():
                names.add(c.remote_id)

            if now_wall >= next_report:
                aim_txt = ''
                if last_aim is not None:
                    aim_txt = (f'，aim {aim_count_1s} 筆（最後：目標 {last_aim[0]:.0f}、偏角 {last_aim[1]:+.4f} rad、'
                               f'{(t_srv - last_aim[2]) * 1000:.0f} ms 前）')
                print(f'[{t:6.2f}] heartbeat {hb_count_1s} 次/秒，designated {led_sub.get()}{aim_txt}，'
                      f'client：{", ".join(sorted(names)) or "沒有"}')
                hb_count_1s, aim_count_1s = 0, 0
                next_report += 1.0
            time.sleep(max(0.0, 0.02 - (time.monotonic() - now_wall)))
    except KeyboardInterrupt:
        pass

    if not args.duration:
        return 0
    return summarize(hb_times, led_log, aims, timeline, match_starts, names)


def match_start_check(led_log, ts):
    """每場開始時之前的值不能留著：開始時已經是 −1，或開始後收到的第一筆是 −1、而且 0.5 s 內收到。回傳 (對不對, 說明)。

    led_log 是 (收到的 server 時間, 值)；跟 DRIVE 同一圈讀到的值（時間 = ts）是開始前送的。之後馬上變成某一格沒關係：
    真的 led_detector 一開場就看到燈環時 0.15 s 內就判斷出來了。vision_bridge 跟上次送的一樣就不送，所以開始時已經是
    −1 的話不會再收到一次 −1。
    """
    before = [v for t, v in led_log if t <= ts]
    after = [(t, v) for t, v in led_log if t > ts]
    if before and before[-1] == -1:
        return True, '開始時已經是 -1'
    if not after:
        return False, f'開始時是 {before[-1] if before else "沒有"}，之後沒再收到'
    t1, v1 = after[0]
    return v1 == -1 and t1 - ts <= 0.5, f'開始後第一筆 {v1}，{(t1 - ts) * 1000:.0f} ms 後'


def aim_check(aims, timeline, tol=AIM_TOLERANCE_SEC):
    """每一筆 aim 拍照的時間前後 tol 秒內，roboRIO 有沒有在 AIM／SHOOT、目標編號一樣。

    aims：(收到的 server 時間, 目標編號, 偏角, 拍照時間)；timeline：(server 時間, 階段, 目標編號)，有變化時記一筆。
    回傳 (目標編號不對的筆數, 不是在 AIM／SHOOT 拍的筆數)。Pi 收到階段改變要幾十 ms：剛換目標時用舊目標量的那幾筆
    不算錯（roboRIO 只用目標編號跟現在一樣的）。
    """
    bad_target = bad_phase = 0
    for _, target, _, tc in aims:
        states = [s for i, s in enumerate(timeline)
                  if s[0] <= tc + tol and (i + 1 == len(timeline) or timeline[i + 1][0] > tc - tol)]
        shooting = [s for s in states if s[1] in SHOOTING_PHASES]
        if not shooting:
            bad_phase += 1
        elif not any(int(round(target)) == s[2] for s in shooting):
            bad_target += 1
    return bad_target, bad_phase


def summarize(hb_times, led_log, aims, timeline, match_starts, names):
    ok = True

    def check(cond, text):
        nonlocal ok
        ok &= bool(cond)
        print(('OK  ' if cond else 'NG  ') + text)

    print('---- 總結 ----')
    check(any(n.startswith('tel-vision') for n in names), f'client 名稱：{", ".join(sorted(names)) or "沒有"}')
    if len(hb_times) >= 2:
        rate = (len(hb_times) - 1) / (hb_times[-1] - hb_times[0])
        gap = max(b - a for a, b in zip(hb_times, hb_times[1:]))
        check(8.0 <= rate <= 12.0 and gap < 0.5, f'heartbeat {rate:.1f} 次/秒，最長間隔 {gap * 1000:.0f} ms')
    else:
        check(False, 'heartbeat 沒在跳')
    check(led_log and led_log[0][1] == -1, f'designated 第一筆是 -1（收到：{[v for _, v in led_log]}）')
    for i, ts in enumerate(match_starts):
        ok_start, got = match_start_check(led_log, ts)
        check(ok_start, f'第 {i + 1} 場開始時 designated 回到 -1（{got}）')
    if aims:
        ages = [t_recv - tc for t_recv, _, _, tc in aims]
        med = statistics.median(ages)
        bad_target, bad_phase = aim_check(aims, timeline)
        check(0.0 <= min(ages) and max(ages) < 0.3 and bad_target == 0 and bad_phase == 0,
              f'aim {len(aims)} 筆，資料多舊：最小 {min(ages) * 1000:.0f}、中位數 {med * 1000:.0f}、'
              f'最大 {max(ages) * 1000:.0f} ms；目標編號不對 {bad_target} 筆、不是在 AIM／SHOOT 拍的 {bad_phase} 筆')
        for target in sorted({int(round(a[1])) for a in aims}):
            yaws = [math.degrees(a[2]) for a in aims if int(round(a[1])) == target]
            print(f'    目標 {target}：{len(yaws)} 筆，偏角 {min(yaws):+.2f}° ~ {max(yaws):+.2f}°'
                  f'（中位數 {statistics.median(yaws):+.2f}°）')
    else:
        print('--  沒收到 aim（沒有開 fake_vision 的話正常）')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
