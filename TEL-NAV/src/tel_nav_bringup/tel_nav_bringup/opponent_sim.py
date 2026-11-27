"""會動的對手（第 5 部分，純 Python＋numpy，電腦上也能測）：fake_scan 合成掃描、opponents_test_rio（假的 roboRIO）算
真實位置，tel_opponents 的 300 次模擬（sim.py）也用。

  SimOpponent：一台對手照 scan_sim.Route 開（hold 停著、move 直線開過去，可以邊開邊轉；xy 不變只改 θ = 原地轉），
    形狀見 SHAPES（★ 對手長什麼樣子不知道：整面的方形、長方形、只看得到四個輪子都測）。
  PI_TEST：Pi 上 opponents_test.sh 的劇本（兩台對手、5 顆球、我們的車的路線，約 40 s），fake_scan（參數 scenario）和
    opponents_test_rio 用同一份，劇本時間從 --start-file 寫的時間（ROS 時間）開始。
"""

import math

from .scan_sim import Route

BALL_SIZE = 0.07  # ★ 球的直徑（m）：掃描平面（離地 3 cm）看得到
MOVING_TRUTH_SPEED = 0.05  # 真實的速度超過這個就算「在動」（原地轉不算）

# 對手的形狀（車身座標的長方形 (x0, y0, x1, y1)；★ 實際的對手沒量過）
SHAPES = {
    'box': [(-0.25, -0.25, 0.25, 0.25)],                     # 0.5 × 0.5 m，掃描高度看得到整面（保險桿、底盤）
    'rect': [(-0.30, -0.225, 0.30, 0.225)],                  # 0.6 × 0.45 m
    'box40': [(-0.20, -0.20, 0.20, 0.20)],                   # 0.4 × 0.4 m（比 opponent_spec 假設的小）
    'wheels': [(sx * 0.19 - 0.05, sy * 0.19 - 0.03, sx * 0.19 + 0.05, sy * 0.19 + 0.03)  # 只看得到四個輪子
               for sx in (1, -1) for sy in (1, -1)],
}


def ball_box(x, y, size=BALL_SIZE):
    h = size / 2
    return (x - h, y - h, x + h, y + h)


def shape_segments(pose, shape):
    """形狀放在 pose (x, y, θ) → map 座標的線段 [(x0, y0, x1, y1)]。"""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    segs = []
    for x0, y0, x1, y1 in SHAPES[shape]:
        corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
        pts = [(pose[0] + c * x - s * y, pose[1] + s * x + c * y) for x, y in corners]
        segs += [(*pts[i], *pts[(i + 1) % 4]) for i in range(4)]
    return segs


class SimOpponent:
    def __init__(self, oid, start, steps, shape='box', vmax=1.5, amax=3.0, wmax=2.0):
        self.id = oid
        self.shape = shape
        self.route = Route(start=start, steps=steps, vmax=vmax, amax=amax, wmax=wmax)

    def pose_at(self, t):
        return self.route.pose_at(t)

    def velocity_at(self, t):
        vx, vy, _ = self.route.velocity_at(t)
        return vx, vy

    def moving_at(self, t):
        return math.hypot(*self.velocity_at(t)) > MOVING_TRUTH_SPEED

    def segments_at(self, t):
        return shape_segments(self.pose_at(t), self.shape)

    def motion_changes(self):
        """[(時間, True＝開始動／False＝停下來)]：判斷「在不在動」的延遲用（原地轉不算）。"""
        out, was = [], False
        for t0, t1, kind, p, q, _ in self.route.segments:
            moves = kind == 'move' and math.hypot(q[0] - p[0], q[1] - p[1]) > 1e-6
            if moves != was:
                out.append((t0, moves))
                was = moves
        if was:
            out.append((self.route.duration, False))
        return out


def dynamic_segments(opponents, offset=0.0):
    """scan_sim.Scanner.scan 的 dynamic：t → 全部對手在 t − offset 的線段（offset = 劇本開始的時間）。"""
    def at(t):
        segs = []
        for o in opponents:
            segs += o.segments_at(t - offset)
        return segs
    return at


def truth(opponents, t):
    """[(id, x, y, vx, vy, moving)]：劇本時間 t 的真實位置（跟 /tel/opponents 一樣的格式）。"""
    out = []
    for o in opponents:
        x, y, _ = o.pose_at(t)
        vx, vy = o.velocity_at(t)
        out.append((o.id, x, y, vx, vy, 1 if o.moving_at(t) else 0))
    return out


# ---------------- Pi 上的測試（opponents_test.sh）----------------
# 我們的車在場地前半（x ≤ 1.8），對手在後半，不會撞在一起。B 是只看得到輪子的對手，一開始跟 A 第二個停的地方中心
# 相距 0.96 m（合併後會超過 MAX_DIAMETER，不會被當成一台）。球都離兩邊的路線 0.7 m 以上。
PI_TEST_START = (0.30, 0.30, 0.0)  # = field_spec.START_POSES['right']
PI_TEST_ROBOT_STEPS = [
    ('hold', 2.0, 'DRIVE'),
    ('move', (1.4, 1.0, 0.5)),
    ('hold', 4.0, 'AIM'),
    ('move', (1.6, 3.0, -0.3)),
    ('hold', 4.0, 'SHOOT'),
    ('move', (0.9, 2.0, 1.5)),
    ('hold', 3.0, 'AIM'),
    ('move', (1.8, 1.2, 0.0)),
    ('hold', 3.0, 'SHOOT'),
    ('move', (1.0, 2.6, 0.8)),
    ('hold', 20.0, 'AIM'),
]
PI_TEST_ROBOT_SPEED = 1.5


def pi_test_opponents():
    a = SimOpponent(1, (3.8, 1.0, 0.0), [
        ('hold', 6.0, ''),
        ('move', (3.8, 2.8, 0.0)),        # 開 1.8 m（1.5 m/s）
        ('hold', 5.0, ''),
        ('move', (2.9, 2.0, 0.8)),        # 邊開邊轉
        ('hold', 4.0, ''),
        ('move', (2.9, 2.0, 0.8 + math.pi / 2)),  # 原地轉 90°（計畫書：可能被誤判成在動）
        ('hold', 4.0, ''),
        ('move', (4.2, 1.0, 0.8)),        # 開快一點（2 m/s）
        ('hold', 8.0, ''),
    ], shape='box', vmax=2.0)
    # B 只看得到輪子：停著的時候分不出是不是幾顆球（tel_opponents 的「不確定」），不送；20 s 時開 0.9 m，看到它在動才送，
    # 之後停著也照樣送
    b = SimOpponent(2, (4.4, 3.55, 0.3), [('hold', 20.0, ''), ('move', (3.5, 3.35, 0.3)), ('hold', 40.0, '')],
                    shape='wheels', vmax=1.2)
    return [a, b]


PI_TEST_BALLS = [ball_box(x, y) for x, y in ((2.3, 0.6), (2.2, 3.5), (3.1, 0.35), (4.65, 2.2), (2.3, 2.7))]


def pi_test_duration():
    """劇本多長（A 的路線；B 停在最後的位置）。"""
    return pi_test_opponents()[0].route.duration


def scenario(name):
    """fake_scan 的參數 scenario → (對手, 球的長方形)。'' = 沒有（照舊用 scan_sim.CLUTTER_BOXES）。"""
    if name == 'pi_test':
        return pi_test_opponents(), PI_TEST_BALLS
    raise ValueError(f'不認得的劇本：{name}')

