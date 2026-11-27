"""端到端測試（e2e_collect）、賽前檢查（prematch_check）共用的檢查：OK／NG 的紀錄、讀 Pi 的溫度和 CPU 頻率、判斷收到的
資料對不對。純 Python（不依賴 rclpy、ntcore），電腦上也能測（test/test_checks.py）。

讀 /sys 的函式都可以給別的根目錄（測試時用假的資料夾）。
"""

import glob
import math
import os
import re
import statistics
from collections import Counter
from dataclasses import dataclass

# 視覺程式的節點：行程的程式名稱（program_name）、ros2 node list 的名稱（realsense 的 namespace、名稱都是 camera）
NODE_PROGRAMS = ('vision_bridge', 'realsense2_camera_node', 'led_detector', 'yolo_aim')
NODE_NAMES = ('/vision_bridge', '/camera/camera', '/led_detector', '/yolo_aim', '/yolo_aim_pose')  # yolo_aim_pose：yolo_aim 收位姿的節點（同一個行程）
# 測試用的：比賽時不能開（fake_camera、fake_vision 會送假的影像、假的結果；fake_rio 是假的 roboRIO）
TEST_PROGRAMS = ('fake_rio', 'fake_camera', 'fake_vision', 'e2e_collect')
TEST_NODES = ('/fake_camera', '/fake_vision', '/e2e_collect')
SHOOTING_PHASES = ('AIM', 'SHOOT')
DEFAULT_TRIP_C = 75.0  # 讀不到 trip point 時用（RK3588 的 soc-thermal 75 °C 開始降頻，10/31 在 Pi 上讀的）
# NT 時鐘漂移的門檻（ms）★：vision_bridge 重新對時（每 30 s 量、最近 3 次中位數）之後剩下的誤差。42 ppm（筆電和這片
# 實測）時最多約 2.7 ms；5 ms 以上 = 跟不上（漂得更快、或有幾次沒量到），10 ms 以上 = 重新對時沒在做。影響：
# /pi/vision/aim 的拍照時間、/tel/rio_pose 的時間戳就差這麼多；AimHeadingTracker 只在角速度 < 0.5 rad/s 時用相機，
# 10 ms × 0.5 rad/s ≈ 0.3° 的車頭角誤差
CLOCK_DRIFT_WARN_MS = 5.0
CLOCK_DRIFT_BAD_MS = 10.0


class Report:
    """一項一行：OK、NG、注意（不算失敗，但要看一下）；前面空白的是說明。echo = 一邊加一邊印（賽前檢查）。"""

    def __init__(self, echo=False):
        self.lines = []
        self.ng = 0
        self.warnings = 0
        self.echo = echo

    def _add(self, line):
        self.lines.append(line)
        if self.echo:
            print(line, flush=True)

    def title(self, text):
        self._add(f'==== {text} ====')

    def section(self, text):
        self._add(f'---- {text} ----')

    def ok(self, text):
        self._add('OK   ' + text)

    def bad(self, text):
        self.ng += 1
        self._add('NG   ' + text)

    def warn(self, text):
        self.warnings += 1
        self._add('注意 ' + text)

    def info(self, text):
        self._add('     ' + text)

    def check(self, cond, text):
        (self.ok if cond else self.bad)(text)

    def tally(self):
        if self.ng:
            return f'{self.ng} 項 NG' + (f'、{self.warnings} 項注意' if self.warnings else '')
        return '全部 OK' + (f'（{self.warnings} 項注意）' if self.warnings else '')

    def text(self):
        return '\n'.join(self.lines)


# ---------------- 讀 Pi 的狀態 ----------------
def _read(path):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return None


def read_temps(root='/sys'):
    """每個溫度感測器 {名稱: °C}（thermal_zone*）。"""
    out = {}
    for zone in sorted(glob.glob(os.path.join(root, 'class', 'thermal', 'thermal_zone*'))):
        name, temp = _read(os.path.join(zone, 'type')), _read(os.path.join(zone, 'temp'))
        if name and temp and temp.lstrip('-').isdigit():
            out[name] = int(temp) / 1000.0
    return out


def passive_trip(root='/sys'):
    """最低的 passive trip point（°C）：超過就開始降頻。讀不到時 None。"""
    trips = []
    for path in glob.glob(os.path.join(root, 'class', 'thermal', 'thermal_zone*', 'trip_point_*_type')):
        temp = _read(path[:-len('type')] + 'temp')
        if _read(path) == 'passive' and temp and temp.isdigit():
            trips.append(int(temp) / 1000.0)
    return min(trips) if trips else None


def read_cpufreq(root='/sys'):
    """每組 CPU（policy）：{'policy', 'cpus'（'0 1 2 3'）, 'cur', 'max', 'hw_max'（MHz）, 'governor'}。"""
    out = []
    for p in sorted(glob.glob(os.path.join(root, 'devices', 'system', 'cpu', 'cpufreq', 'policy*'))):
        khz = {k: _read(os.path.join(p, f)) for k, f in
               (('cur', 'scaling_cur_freq'), ('max', 'scaling_max_freq'), ('hw_max', 'cpuinfo_max_freq'))}
        if not all(v and v.isdigit() for v in khz.values()):
            continue
        d = {k: int(v) // 1000 for k, v in khz.items()}
        d.update(policy=os.path.basename(p), cpus=_read(os.path.join(p, 'related_cpus')) or '',
                 governor=_read(os.path.join(p, 'scaling_governor')) or '')
        out.append(d)
    return out


def cpu_range(cpus):
    """'4 5' → '4-5'。"""
    ids = cpus.split()
    return ids[0] if len(ids) == 1 else f'{ids[0]}-{ids[-1]}' if ids else '?'


def throttled(policies):
    """被壓低頻率的說明（空的 = 沒有）：scaling_max 比硬體最高低（過熱時 thermal 會壓低它），或 performance 模式下
    目前的頻率比 scaling_max 低。"""
    out = []
    for p in policies:
        if p['max'] < p['hw_max']:
            out.append(f'CPU {cpu_range(p["cpus"])} 最高只能 {p["max"]} MHz（硬體 {p["hw_max"]}）')
        elif p['governor'] == 'performance' and p['cur'] < p['max']:
            out.append(f'CPU {cpu_range(p["cpus"])} 現在 {p["cur"]} MHz（最高 {p["max"]}）')
    return out


def usb_devices(root='/sys'):
    """USB 裝置：[{'vendor', 'product', 'name', 'speed'（Mb/s：480 = USB 2、5000 以上 = USB 3）}]。"""
    out = []
    for d in sorted(glob.glob(os.path.join(root, 'bus', 'usb', 'devices', '*'))):
        vendor = _read(os.path.join(d, 'idVendor'))
        if not vendor:
            continue
        try:
            speed = float(_read(os.path.join(d, 'speed')) or 0)
        except ValueError:
            speed = 0.0
        out.append({'vendor': vendor, 'product': _read(os.path.join(d, 'idProduct')) or '',
                    'name': _read(os.path.join(d, 'product')) or '', 'speed': speed})
    return out


def realsense_devices(devices):
    """USB 上的 RealSense（Intel 8086；D455 是 0b5c）。"""
    return [d for d in devices if d['vendor'] == '8086' and ('RealSense' in d['name'] or d['product'] == '0b5c')]


def program_name(cmdline):
    """行程的程式名稱：python3 <執行檔> → 執行檔的檔名（Python 的節點）；其他 → 第一個參數的檔名（C++ 的節點）。
    ros2 run、ros2 launch 的外層是 'ros2'。"""
    if not cmdline:
        return ''
    first = os.path.basename(cmdline[0])
    if first.startswith('python') and len(cmdline) > 1:
        return os.path.basename(cmdline[1])
    return first


def format_duration(sec):
    sec = int(sec)
    if sec >= 3600:
        return f'{sec // 3600} 小時 {sec % 3600 // 60} 分'
    return f'{sec // 60} 分 {sec % 60} 秒' if sec >= 60 else f'{sec} 秒'


# ---------------- 兩邊都用的檢查 ----------------
def temperature_check(r, temps, trip=None, margin=10.0):
    """最高的溫度：到降頻點（trip）NG，差 margin 度以內注意。"""
    if not temps:
        r.warn('讀不到溫度')
        return
    zone, t = max(temps.items(), key=lambda kv: kv[1])
    limit = trip or DEFAULT_TRIP_C
    text = f'溫度最高 {t:.1f} °C（{zone}；{limit:.0f} °C 開始降頻）'
    if t >= limit:
        r.bad(text + '：風扇有沒有在轉？')
    elif t >= limit - margin:
        r.warn(text)
    else:
        r.ok(text)


def cpufreq_text(policies):
    return ('CPU ' + '、'.join(f'{cpu_range(p["cpus"])} {p["cur"]}' for p in policies)
            + f' MHz（{"／".join(sorted({p["governor"] for p in policies}))}）')


def cpufreq_check(r, policies):
    if not policies:
        r.warn('讀不到 CPU 頻率')
        return
    slow = throttled(policies)
    r.check(not slow, cpufreq_text(policies) + ('：降頻了，' + '；'.join(slow) if slow else ''))


# ---------------- 端到端測試（e2e_collect） ----------------
@dataclass
class Match:
    id: int
    start: float
    end: float
    phases: tuple  # 這一場的 (t, 階段)

    def first(self, phase):
        return next((t for t, p in self.phases if p == phase), None)


def split_matches(match_changes, phase_changes, end, slack=0.1):
    """收到的 /tel/match_id（(t, id)）切成一場一場；id 0（開機後還沒開始）不算。phases：這一場的階段，含開始前 slack 秒內
    收到的（vision_bridge 先發 /tel/match_id 再發 /tel/phase，兩個 topic 收到的順序不一定）。"""
    starts = []
    for t, mid in match_changes:
        if mid > 0 and (not starts or starts[-1][1] != mid):
            starts.append((t, mid))
    out = []
    for i, (t, mid) in enumerate(starts):
        t_end = starts[i + 1][0] if i + 1 < len(starts) else end
        phases = tuple((tp, p) for tp, p in phase_changes if t - slack <= tp < t_end - slack)
        out.append(Match(mid, t, t_end, phases))
    return out


def _squeeze(values, limit=40):
    """連續一樣的值只留一個：[-1, -1, 2, 2, -1] → '-1 → 2 → -1'。"""
    out = []
    for v in values:
        if not out or out[-1] != v:
            out.append(v)
    text = ' → '.join(str(v) for v in out[:limit])
    return text + (f' …（一共 {len(out)} 個）' if len(out) > limit else '')


def led_section(r, designated, matches, cell, every_match, led_debug=(), skip_no_drive=False):
    """LED 的檢查。designated：收到的 /tel/vision/designated（(t, 值)）；cell：fake_camera 亮的格（-1 = 都不亮）；
    every_match：開到射擊點的路上一直看得到燈環（fake_rio --aim-pose），每一場到 AIM 時都要已經判斷出來；不是的話
    （繞圈轉，燈環約五分之一的時間在畫面裡）至少一場判斷出來。led_debug：(t, dict)，印統計。
    skip_no_drive：沒有 DRIVE 的場（roboRIO 的手動期間按射擊，一開始就是 AIM）不要求到 AIM 時判斷出來（rio 模式）。

    最重要的是不能送錯的格（判斷錯的話，射 TEL 的球全部白費）：亮的那格和 −1 以外的值一次都不行。
    """
    r.section('LED（/tel/vision/designated）')
    if not matches:
        r.bad('一場都沒開始（/tel/match_id 沒變）：vision_bridge 沒連上 fake_rio？')
        return
    allowed = (-1, cell) if cell in (0, 1, 2) else (-1,)
    wrong = [v for _, v in designated if v not in allowed]
    seq = _squeeze(v for _, v in designated) or '沒收到'
    if wrong:
        r.bad(f'送了錯的格 {len(wrong)} 次（亮的是 {cell}）：{seq}')
    else:
        r.ok(f'沒有送錯的格（亮的是 {cell}）：{seq}')

    if led_debug:
        st = Counter(d.get('status') for _, d in led_debug)
        lat = [d['latency'] for _, d in led_debug if isinstance(d.get('latency'), (int, float))]
        text = f'判斷了 {len(led_debug)} 幀：' + '、'.join(f'{k} {n}' for k, n in st.most_common())
        if lat:
            text += f'；拍照到判斷完 中位數 {statistics.median(lat) * 1000:.0f} ms、最慢 {max(lat) * 1000:.0f} ms'
        r.info(text)
    else:
        r.bad('led_detector 一幀都沒判斷（/tel/vision/led_debug 是空的）：沒收到影像、或沒收到 /tel/rio_pose？')

    if cell not in (0, 1, 2):
        return
    decided, late = [], []
    counted = [m for m in matches if not (skip_no_drive and m.first('DRIVE') is None)]
    for m in matches:
        vals = [(t, v) for t, v in designated if m.start <= t < m.end]
        reset = next((i for i, (_, v) in enumerate(vals) if v == -1), 0)  # 每場開始先送 −1，之後的才算這一場的
        t_dec = next((t for t, v in vals[reset:] if v == cell), None)
        t_aim = m.first('AIM')
        text = f'第 {m.id} 場：' + (f'開始後 {t_dec - m.start:.2f} s 判斷出 {cell}' if t_dec is not None else '沒判斷出來')
        if m not in counted:
            text += '（沒有 DRIVE：手動期間按射擊，不算）'
        elif t_aim is None:
            text += '（沒跑到 AIM）'
        else:
            before = [v for t, v in vals if t <= t_aim]
            at_aim = before[-1] if before else None
            text += f'，到 AIM 時是 {at_aim if at_aim is not None else "（還沒收到）"}'
            if at_aim != cell:
                late.append(m.id)
        r.info(text)
        if t_dec is not None and m in counted:
            decided.append(t_dec - m.start)
    reached = [m.id for m in counted if m.first('AIM') is not None]
    if not reached:
        r.warn('沒有一場跑到 AIM（時間太短？）')
    elif every_match:
        r.check(not late, f'跑到 AIM 的 {len(reached)} 場都已經判斷出 {cell}' if not late else
                f'第 {"、".join(map(str, late))} 場到 AIM 時還沒判斷出 {cell}（--aim-pose 一路都看得到燈環，應該要判斷出來）')
    else:
        r.check(decided, f'{len(decided)} 場判斷出 {cell}（繞圈轉，燈環不一定在畫面裡，沒判斷出來的場送 −1 是對的）'
                if decided else f'一場都沒判斷出 {cell}')


def yolo_section(r, aim_debug, aims, phase_changes, expect, yaw_error_deg=0.0):
    """YOLO 的檢查。aim_debug：yolo_aim 每一幀的 (t, dict)；aims：/tel/vision/aim 的 (t, 目標編號, 偏角 rad)；
    expect：這次有給模型（yolo 模式），要找得到目標格、要送偏角。yaw_error_deg：fake_camera 的相機比 config 多往左轉
    幾度，量到的偏角要比照位姿算的（pred_yaw）少這麼多。"""
    r.section('YOLO（/tel/vision/aim_debug、/tel/vision/aim）')
    if not expect:
        r.info(f'yolo_aim 跑了 {len(aim_debug)} 幀' if aim_debug else 'yolo_aim 沒有模型，沒跑（led 模式本來就這樣）')
        return
    if not aim_debug:
        r.bad('yolo_aim 一幀都沒跑：模型沒載入？（看 launch.log 的 yolo_aim）')
        return
    st = Counter(d.get('status') for _, d in aim_debug)
    found = [d for _, d in aim_debug if d.get('status') in ('found', 'neighbors')]
    ratio = len(found) / len(aim_debug)
    text = f'{len(aim_debug)} 幀：' + '、'.join(f'{k} {n}' for k, n in st.most_common()) + f'（找到目標格 {ratio:.0%}）'
    if ratio >= 0.9:
        r.ok(text)
    elif ratio >= 0.5:
        r.warn(text)
    else:
        r.bad(text)
    diff = [math.degrees(d['yaw'] - d['pred_yaw']) for d in found
            if isinstance(d.get('yaw'), (int, float)) and isinstance(d.get('pred_yaw'), (int, float))]
    if diff:
        med = statistics.median(diff)
        r.check(abs(med + yaw_error_deg) <= 0.5,
                f'偏角 − 照位姿算的：中位數 {med:+.2f}°（應該是 {0.0 - yaw_error_deg:+.2f}°），最小 {min(diff):+.2f}°、'
                f'最大 {max(diff):+.2f}°')
    matched = [d['matched'] for d in found if isinstance(d.get('matched'), int)]
    if matched:
        r.info(f'配到的洞：中位數 {statistics.median(matched):g}，最少 {min(matched)}')
    for target in sorted({d['target'] for d in found if isinstance(d.get('target'), int)}):
        ys = [math.degrees(d['yaw']) for d in found
              if d.get('target') == target and isinstance(d.get('yaw'), (int, float))]
        if ys:
            r.info(f'目標 {target}：{len(ys)} 幀，偏角 {min(ys):+.2f}° ~ {max(ys):+.2f}°')
    ms = [d['ms'] for _, d in aim_debug if isinstance(d.get('ms'), list) and len(d['ms']) == 4]
    if ms:
        cols = zip(('前處理', 'NPU', '後處理', '選框'), zip(*ms))
        r.info('每一幀（ms，中位數／最慢）：' + '、'.join(
            f'{n} {statistics.median(col):.1f}／{max(col):.1f}' for n, col in cols))
    lat = [d['latency'] for _, d in aim_debug if isinstance(d.get('latency'), (int, float))]
    if lat:
        r.info(f'拍照到送出：中位數 {statistics.median(lat) * 1000:.0f} ms、最慢 {max(lat) * 1000:.0f} ms')
    firsts = []
    for (t, p), (_, prev) in zip(phase_changes[1:], phase_changes):
        if p == 'AIM' and prev not in SHOOTING_PHASES:
            first = next((ta for ta, _ in aim_debug if ta >= t), None)
            if first is not None and first - t < 2.0:
                firsts.append(first - t)
    if firsts:
        r.info('進 AIM 到第一幀結果：' + '、'.join(f'{x * 1000:.0f}' for x in firsts) + ' ms')
    r.check(aims, f'/tel/vision/aim 送了 {len(aims)} 筆' if aims else '/tel/vision/aim 一筆都沒送')


def cpu_section(r, samples, trip=None, order=NODE_PROGRAMS):
    """samples：每秒一筆 (t, 階段, {程式: 一顆核心的 %}, 整片 %, {感測器: °C}, [policy], {程式: MB})；還沒有階段的
    （fake_rio 還沒開、節點剛開）不算。trip：開始降頻的溫度（passive_trip）。"""
    r.section('CPU（% = 一顆核心的百分比；整片 = 8 顆平均）、溫度')
    rows = [row for row in samples if row[1] is not None]
    if not rows:
        r.warn('沒有 CPU 的紀錄')
        return
    rank = {n: i for i, n in enumerate(order)}
    groups = {}
    for row in rows:
        groups.setdefault('AIM／SHOOT' if row[1] in SHOOTING_PHASES else '其他時間', []).append(row)
    for name, rs in sorted(groups.items()):
        progs = sorted({n for row in rs for n in row[2]}, key=lambda n: (rank.get(n, len(rank)), n))
        avg = {n: statistics.mean(row[2].get(n, 0.0) for row in rs) for n in progs}
        r.info(f'{name}（{len(rs)} 秒）：' + '、'.join(f'{n} {avg[n]:.0f}%' for n in progs)
               + f'；整片 {statistics.mean(row[3] for row in rs):.0f}%')
    hottest = {}
    for row in rows:
        for zone, t in row[4].items():
            hottest[zone] = max(hottest.get(zone, t), t)
    temperature_check(r, hottest, trip)
    slow = [text for row in rows for text in throttled(row[5])]
    lowest = {}
    for row in rows:
        for p in row[5]:
            lowest[p['policy']] = min(lowest.get(p['policy'], p), p, key=lambda q: q['cur'])
    text = cpufreq_text([lowest[k] for k in sorted(lowest)]).replace('CPU ', 'CPU 頻率最低 ', 1) if lowest else '讀不到 CPU 頻率'
    r.check(not slow, text + (f'：降頻過 {len(slow)} 次（{slow[0]}）' if slow else ''))
    rss = rows[-1][6]
    if rss:
        progs = sorted(rss, key=lambda n: (rank.get(n, len(rank)), n))
        r.info('記憶體：' + '、'.join(f'{n} {rss[n]:.0f} MB' for n in progs))


LAUNCH_LINE = re.compile(
    r'^\[[\w.]+-\d+\] \[(?P<level>[A-Z]+)\] \[(?P<stamp>[\d.]+)\] \[(?P<node>[\w./]+)\]: (?P<msg>.*)$')
LED_IMAGES = re.compile(r'\[led_detector\]: 過去 5 秒：影像 (\d+) 張')
# ros2 launch 開始關節點（收到 SIGINT）：之後是關機時印的（rio 的 --stop-at）
LAUNCH_SHUTDOWN = re.compile(r"\[launch\]: user interrupted|: sending signal 'SIG")


def _short_death(line):
    """'[ERROR] [yolo_aim-4]: process has died [pid 8939, exit code -2, cmd …]' → 拿掉 cmd 那一大段。"""
    return line.split(', cmd', 1)[0] + (']' if ', cmd' in line else '')


def launch_log_section(r, text, fps=30.0, until=None):
    """launch.log（關節點之前讀的）：節點掛掉、Traceback、ERROR 都是 NG；WARN 列出最多的幾種；led_detector 每 5 秒
    收到幾張影像（fake_camera fps 張／秒，掉太多 = 訂閱的 QoS 或 CPU 有問題）。until：只看時間戳（系統時間，s）在這之前
    的節點 log（fake_rio 結束後一定會有的「跟 roboRIO 斷線」「偏角沒送出」不算）；launch 自己的行沒有時間戳，都算。"""
    r.section('節點的 log（launch.log）')
    all_lines = text.splitlines()
    cut = next((i for i, line in enumerate(all_lines) if LAUNCH_SHUTDOWN.search(line)), None)
    if cut is not None:
        # 例如 yolo_aim 正在 NPU 推論時收到 SIGINT，rknnlite 會印 KeyboardInterrupt 的 Traceback（節點照樣正常結束）
        r.info('ros2 launch 收到 SIGINT 之後（關節點時）的 log 不看')
        all_lines = all_lines[:cut]
    lines = [line for line in all_lines
             if until is None or not (m := LAUNCH_LINE.match(line)) or float(m['stamp']) <= until]
    died = [line for line in lines if 'process has died' in line]
    tracebacks = sum('Traceback (most recent call last)' in line for line in lines)
    errors, warns = Counter(), Counter()
    for line in lines:
        m = LAUNCH_LINE.match(line)
        if m and m['level'] == 'ERROR':
            errors[f'{m["node"]}：{m["msg"]}'] += 1
        elif m and m['level'] == 'WARN':
            warns[f'{m["node"]}：{m["msg"]}'] += 1
    for line in died[:3]:
        r.bad('節點掛掉：' + _short_death(line))
    if len(died) > 3:
        r.info(f'…一共掛掉 {len(died)} 次')
    if tracebacks:
        r.bad(f'有 {tracebacks} 個 Traceback（看 launch.log）')
    for msg, n in errors.most_common(5):
        r.bad(f'ERROR ×{n}：{msg}')
    if not (died or tracebacks or errors):
        r.ok('沒有節點掛掉、沒有 ERROR')
    for msg, n in warns.most_common(5):
        r.info(f'WARN ×{n}：{msg}')
    counts = [int(n) for n in LED_IMAGES.findall('\n'.join(lines))][1:]  # 第一次不滿 5 秒（節點剛開）
    expected = 5 * fps
    if len(counts) < 2:
        r.info('led_detector 判斷的時間太短，沒有影像張數的統計')
        return
    med = statistics.median(counts)
    text = f'led_detector 每 5 秒收到 {med:g} 張影像（中位數，最少 {min(counts)}；fake_camera {fps:g} fps = {expected:g} 張）'
    if med >= 0.95 * expected:
        r.ok(text)
    elif med >= 0.8 * expected:
        r.warn(text + '：有掉')
    else:
        r.bad(text + '：掉很多（影像要用 reliable 訂閱；CPU 夠不夠？）')


def rio_section(r, nt_connected, pose_delays, phase_changes, matches):
    """roboRIO 是筆電上的模擬（e2e_test.sh rio；TEL-RIO 的 ./gradlew simulateMatch -PrealPi）時：連線、/tel/rio_pose、階段。
    nt_connected：/tel/nt_connected 的 (t, bool)（1 Hz）；pose_delays：/tel/rio_pose 的 (t, 收到時的 ROS 時間 − header.stamp，
    秒)；phase_changes：/tel/phase 的 (t, 階段)；matches：split_matches。roboRIO 那邊的判斷在筆電的 phase0.md。"""
    r.section('roboRIO（筆電上的模擬，經 SSH 反向通道）')
    up = [t for t, c in nt_connected if c]
    if not up:
        r.bad('vision_bridge 一直沒連上 roboRIO：筆電的 ssh -R 5810:127.0.0.1:5810 開著嗎？模擬開了嗎？')
        return
    drops = sum(1 for (_, a), (t, b) in zip(nt_connected, nt_connected[1:]) if a and not b and t < up[-1])
    r.check(drops == 0, f'vision_bridge 連上 roboRIO（{len(up)} 秒有連線）' +
            (f'：中途斷線 {drops} 次' if drops else '，中途沒斷線'))
    r.info('/tel/phase：' + (_squeeze((p for _, p in phase_changes), limit=30) or '沒收到'))
    if not matches:
        r.bad('一場都沒開始（/rio/phase 沒出現 DRIVE、AIM、SHOOT）')
        return
    r.info(f'{len(matches)} 場（每場開始 vision_bridge 先送 −1）：' + '、'.join(
        f'第 {m.id} 場 ' + '→'.join(dict.fromkeys(p for _, p in m.phases)) for m in matches))
    # 比賽開始之後收到的位姿（筆電的模擬結束、或 --stop-at 停掉 vision_bridge 之後就沒有了）
    after = [(t, d) for t, d in pose_delays if t >= matches[0].start]
    delays = [d for _, d in after]
    span = after[-1][0] - after[0][0] if len(after) >= 2 else 0.0
    rate = (len(after) - 1) / span if span > 0 else 0.0
    r.check(rate >= 45.0, f'/tel/rio_pose {rate:.1f} Hz（比賽開始之後；roboRIO 每個迴圈送一筆 = 50 Hz）')
    if delays:
        med = statistics.median(delays)
        r.check(min(delays) >= -0.01 and med <= 0.08,
                f'/tel/rio_pose 收到時是 roboRIO 時間戳之後 {med * 1000:.0f} ms（中位數；{min(delays) * 1000:.0f}–'
                f'{max(delays) * 1000:.0f} ms；負的 = 時間換算錯，位姿來自未來）')


def fake_rio_section(r, text):
    """fake_rio.log 的總結（'---- 總結 ----' 之後）：OK／NG 照抄（NG 算進這份的 NG）。"""
    r.section('fake_rio（假的 roboRIO）的總結')
    if '---- 總結 ----' not in text:
        r.bad('fake_rio 沒印總結（開不起來、或中途被停掉：看 fake_rio.log）')
        return
    for line in text.split('---- 總結 ----', 1)[1].splitlines():
        if line.startswith('OK  '):
            r.ok(line[4:])
        elif line.startswith('NG  '):
            r.bad(line[4:])
        elif line.strip():
            r.info(line.strip().removeprefix('--').strip())


# ---------------- 賽前檢查（prematch_check） ----------------
def service_check(r, name, props, journal_text, now):
    """props：systemctl show 的 ActiveState、UnitFileState、NRestarts、ActiveEnterTimestampMonotonic（µs）；
    journal_text：這次啟動以後的 log；now：time.monotonic()（跟 systemd 的 monotonic 是同一個時鐘）。"""
    state = props.get('ActiveState', '?')
    if state == 'active':
        since = props.get('ActiveEnterTimestampMonotonic', '')
        up = f'，已經跑了 {format_duration(now - int(since) / 1e6)}' if since.isdigit() and int(since) else ''
        r.ok(f'{name} 在跑{up}')
    else:
        r.bad(f'{name} 沒在跑（{state}）：sudo systemctl start {name}；起不來的話看 journalctl -u {name}')
    if props.get('UnitFileState') != 'enabled':
        r.warn(f'{name} 開機不會自動啟動（{props.get("UnitFileState", "?")}）：sudo systemctl enable {name}')
    restarts = props.get('NRestarts', '0')
    if restarts.isdigit() and int(restarts):
        r.warn(f'systemd 重開過整套程式 {restarts} 次（ros2 launch 掛掉過）：看 journalctl -u {name}')
    died = [line for line in journal_text.splitlines() if 'process has died' in line]
    if died:
        r.bad(f'這次啟動後節點掛掉過 {len(died)} 次（launch 會自己重開）：最後一次 {_short_death(died[-1])}')
    elif state == 'active':
        r.ok('這次啟動後沒有節點掛掉過')


def remove_ipc_check(r, busctl_output):
    """systemd-logind 的 RemoveIPC（busctl get-property … RemoveIPC 的輸出：'b false'／'b true'；讀不到 None）。true 的話 ros2
    最後一個 ssh 登出 10 秒後，logind 會刪掉 ros2 的共享記憶體，服務的 DDS 就斷了（11/12 查到的，systemd/90-tel-logind.conf）。"""
    value = (busctl_output or '').strip()
    if value == 'b false':
        r.ok('logind 的 RemoveIPC 關了（ssh 登出不會刪掉服務的共享記憶體）')
    elif value == 'b true':
        r.bad('logind 的 RemoveIPC 開著：筆電的 ssh 登出 10 秒後節點會互相收不到（影像、結果都斷）。「Pi：安裝環境」裝 '
              'systemd/90-tel-logind.conf，再 sudo reboot')
    else:
        r.warn(f'讀不到 logind 的 RemoveIPC（{value or "busctl 沒有輸出"}）')


def node_check(r, names, programs):
    """names：ros2 node list（自己以外，含重複）；programs：行程的程式名稱（program_name）的 Counter。
    視覺程式的節點各剛好一個；沒有測試用的；foxglove_bridge 開著 → 注意（比賽時不要開，傳影像很吃 CPU）。"""
    names = [n for n in names if not n.startswith('/_') and not n.startswith('/launch_ros_')]
    counts = Counter(names)
    dup = sorted(n for n, c in counts.items() if c > 1)
    missing = [n for n in NODE_NAMES if n not in counts]
    wrong_procs = {p: programs.get(p, 0) for p in NODE_PROGRAMS if programs.get(p, 0) != 1}
    tests = sorted({n.lstrip('/') for n in counts if n in TEST_NODES} | {p for p in TEST_PROGRAMS if programs.get(p)})
    if dup:
        r.bad(f'有重複的節點：{"、".join(dup)}（有沒關掉的？只重開服務關不掉服務以外開的，要自己 kill）')
    if missing:
        r.bad(f'沒有 {"、".join(missing)}：看 journalctl -u tel-vision.service')
    if wrong_procs:
        r.bad('程式的數量不對（每個要剛好一個）：' + '、'.join(f'{p} {n} 個' for p, n in wrong_procs.items()))
    if tests:
        r.bad(f'測試用的程式還開著：{"、".join(tests)}（fake_camera 會送假的影像、fake_vision 送假的結果，要關掉）')
    if not (dup or missing or wrong_procs or tests):
        r.ok('vision_bridge、camera/camera（RealSense）、led_detector、yolo_aim（＋yolo_aim_pose）各一個，沒有重複、沒有測試用的')
    if programs.get('foxglove_bridge') or '/foxglove_bridge' in counts:
        r.warn('foxglove_bridge 開著：比賽時關掉（傳影像很吃 CPU 和網路）')
    others = sorted(set(counts) - set(NODE_NAMES) - set(TEST_NODES) - {'/foxglove_bridge'})
    if others:
        r.info('其他節點：' + '、'.join(others))


def heartbeat_check(r, values, sec):
    """values：另一個 NT client 從 roboRIO 收到的 /pi/vision/heartbeat（(時間 s, 值)），收了 sec 秒。要約 10 Hz、一直
    往上加（兩個 vision_bridge 同時在送的話會跳來跳去）、間隔不到 0.5 s（roboRIO 0.5 s 沒變就當這片離線）。"""
    if not values:
        r.bad(f'{sec:g} 秒沒收到 /pi/vision/heartbeat：vision_bridge 沒連上 roboRIO、或沒開')
        return
    rate = len(values) / sec
    steps = [b - a for (_, a), (_, b) in zip(values, values[1:])]
    gap = max((tb - ta for (ta, _), (tb, _) in zip(values, values[1:])), default=sec)
    text = f'roboRIO 收到的 heartbeat {rate:.1f} 次/秒，最長間隔 {gap * 1000:.0f} ms'
    if any(s <= 0 for s in steps):
        r.bad(text + f'：數字沒有一直往上加（兩個 vision_bridge 在送？）{[v for _, v in values][:12]}')
    else:
        r.check(8.0 <= rate <= 12.0 and gap < 0.5, text)


def rate_check(r, label, count, sec, expected, need=0.8):
    """sec 秒收到 count 筆，要有 expected Hz 的 need 倍。"""
    rate = count / sec
    r.check(rate >= need * expected, f'{label} {rate:.0f} Hz（應該約 {expected:g} Hz）')


def clock_drift_check(r, fresh, bridge):
    """NT 時鐘漂移（重新對時之後剩下的誤差）。fresh：剛連上的 NT client 算的「NT server 時間 − ROS 時間」（s）；bridge：
    vision_bridge 發的 /tel/server_time_offset（同一個量，用它修正後的時差）。fresh − bridge：正的 = vision_bridge 算的
    NT server 時間慢了（送出的拍照時間太早）。超過門檻 = 重新對時跟不上或沒在做（看 resync_check 那行、log 的「NT 重新對時」）。"""
    if fresh is None:
        r.warn('新的 NT client 還沒跟 roboRIO 對好時，量不到 NT 時鐘漂移')
        return
    if bridge is None:
        r.bad('沒收到 vision_bridge 的 /tel/server_time_offset（還沒跟 roboRIO 對好時），量不到 NT 時鐘漂移')
        return
    drift_ms = (fresh - bridge) * 1000.0
    # + 0.0：差不到 0.05 ms 的負數印成 +0.0，不是 -0.0
    text = f'NT 時鐘漂移 {round(drift_ms, 1) + 0.0:+.1f} ms（vision_bridge 修正後的 NT server 時間跟剛對時的差多少）'
    fix = ('：重新對時跟不上或沒在做？看下一行和 log 的「NT 重新對時」；重開 vision_bridge 會馬上重新對時'
           '（sudo systemctl restart tel-vision.service）')
    if abs(drift_ms) > CLOCK_DRIFT_BAD_MS:
        r.bad(text + f'，超過 {CLOCK_DRIFT_BAD_MS:g} ms' + fix)
    elif abs(drift_ms) >= CLOCK_DRIFT_WARN_MS:
        r.warn(text + fix)
    else:
        r.ok(text)



def resync_check(r, status):
    """vision_bridge 的 /tel/server_time_resync（nt_time.py 的 ServerTimeResync.status；沒收到時 None）：印連上之後累積修正了
    多少（ms、ppm = 兩邊時鐘本身漂多快）；3 個週期沒量到 → 注意。"""
    if status is None:
        r.warn('沒收到 vision_bridge 的 /tel/server_time_resync：重新對時沒在做（還沒跟 roboRIO 對好時？vision_bridge 是舊版？）')
        return
    text = f'NT 重新對時：連上 roboRIO {format_duration(status["since_s"])}，累積修正 {status["correction_ms"]:+.1f} ms'
    if status.get('ppm') is not None:
        text += f'（約 {status["ppm"]:+.1f} ppm：兩邊時鐘本身漂的速度）'
    text += f'；量了 {status["samples"]} 次' + ''.join(
        f'、{label} {status[k]} 次' for k, label in (('rejected', '跳太多不採用'), ('failed', '沒量到')) if status.get(k))
    last, limit = status.get('last_sample_s'), 3 * status.get('period_s', 30.0)
    if (last if last is not None else status['since_s']) > limit:
        r.warn(text + f'：{format_duration(last if last is not None else status["since_s"])}沒量到'
               '（tel-vision-sync 連不上？看 log 的「NT 重新對時」）')
    else:
        r.info(text + (f'，上次 {last:.0f} s 前' if last is not None else '，還沒量完第一次'))

def param_mismatches(expected, actual):
    """expected：config 的參數 {名稱: 值}；actual：節點上的（沒有的是 None）。回傳 [(名稱, config 的, 節點上的)]。
    整數、小數只比數值（4600 和 4600.0 一樣），bool 要兩邊都是 bool。"""
    out = []
    for k, v in expected.items():
        a = actual.get(k)
        if isinstance(v, bool) or isinstance(a, bool):
            same = isinstance(v, bool) and isinstance(a, bool) and v == a
        elif isinstance(v, (int, float)) and isinstance(a, (int, float)):
            same = math.isclose(v, a, rel_tol=1e-6, abs_tol=1e-9)
        else:
            same = v == a
        if not same:
            out.append((k, v, a))
    return out


def model_check(r, path, exists, journal_text=''):
    """yolo_aim 的 model_path（節點上的參數，含 yolo_config 蓋過的）。空的 = 還沒有 TEL 模型（注意，不送偏角）；
    FRC、合成資料的測試模型（~/models/frc/、~/models/test/）NG；檔案不在、載入失敗 NG。"""
    if path is None:
        r.bad('讀不到 yolo_aim 的 model_path（yolo_aim 沒開？）')
    elif not path:
        r.warn('還沒有 TEL 模型（yolo_aim.yaml 的 model_path 是空的）：不送偏角，roboRIO 只用幾何目標角')
    elif '/models/frc/' in path or '/models/test/' in path:
        r.bad(f'{path} 是測試用的模型（FRC／合成資料），比賽不能用：改 yolo_aim.yaml 的 model_path')
    elif not exists:
        r.bad(f'模型 {path} 不在 Pi 上：VS Code「Pi：傳模型」')
    else:
        failed = [line for line in journal_text.splitlines() if '模型載入失敗' in line]
        loaded = [line for line in journal_text.splitlines() if '[yolo_aim]: 模型 ' in line]
        if failed:
            r.bad('YOLO ' + failed[-1].split(']: ', 1)[-1])
        elif loaded:
            r.ok(f'YOLO 模型 {path} 載入了')
        else:
            r.warn(f'YOLO 模型 {path}：log 裡沒看到載入的紀錄')


def disk_check(r, free_bytes):
    gb = free_bytes / 2**30
    text = f'SD 卡剩 {gb:.1f} GB'
    if gb < 1:
        r.bad(text + '：錄不了 rosbag（不到 1 GB 就不錄），把 ~/bags 搬到電腦')
    elif gb < 3:
        r.warn(text + '：含影像的 rosbag 錄不了多久')
    else:
        r.ok(text)
