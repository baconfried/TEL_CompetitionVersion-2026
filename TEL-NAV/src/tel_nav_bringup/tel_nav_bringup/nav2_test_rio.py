"""nav2_test_rio：Nav2 測試用的假 roboRIO（NT server，不依賴 rclpy）。scripts/nav2_test.sh 跟整套 nav.launch.py、fake_scan
一起開（還沒接 LiDAR、roboRIO 時測真的 Nav2）。

跟 amcl_test_rio 不一樣的地方：車子照 Nav2 的速度指令開。RobotSim 收 /pi/nav/cmd_vel（車身座標，跟 roboRIO 一樣：值有變
才算新指令、0.2 s 沒新指令就停），換成場地座標、照加速度上限開；真實位姿經過 OdomModel（odom 座標系跟 map 不一樣、位移
多 2%）送 /rio/odom（100 Hz），真實位姿送 /rio/pose。fake_scan 從 nav_bridge 的 /odom 推回真實位姿合成 /scan，所以
AMCL、costmap 看到的就是車子真的開到的地方（場地上有 fake_scan 的一台對手和 6 顆球）。

照腳本（SCRIPT）送 /rio/nav/goal，照 roboRIO 的 DriveToShootingPointCommand 判斷每一次開車的結果（跟 fake_rio 一樣：
送目標 → NAV_WAIT 等第一個速度指令（最多 navFirstCommandTimeoutSec 0.5 s）→ NAV（0.2 s 沒有新指令算 STALE；看過「導航中」
之後的「到達」才算 ARRIVED；「失敗」算 FAILED）；每次結束都送取消（enterFinal、改走直線、end() 都會取消），車子停下來。
這裡沒有「離射擊點 0.3 m 內 roboRIO 接手」：等 Nav2 自己回報到達，量 Nav2 到點的準度。

檢查（全部 OK 才 PASS，結束碼 0）：每次開車的結果、到達時離目標多遠、第一個速度指令多快、規劃失敗多快回報、取消後指令
停了沒有；整趟：車框沒有壓到紅線（x = 5）、沒有撞到對手和牆、速度指令的編號和時間（fake_rio.cmd_check）、「導航中」回得
夠快（fake_rio.status_check）。

  python3 -m tel_nav_bringup.nav2_test_rio [--ready-file 檔案] [--csv 檔案]
    --ready-file：nav2_test.sh 看到 lifecycle_manager_navigation 開好 Nav2 時建立；這裡等它出現才開始送目標（Nav2 要等
                  TF：這裡送 /rio/odom、AMCL 收到掃描之後才開得起來）
    --kill-file、--recovered-file：nav2_test.sh --kill 節點（見 KILL_STEPS）。被 kill 之後這裡照樣送 /rio/odom（車子停著），
                  不然 TF 斷了、重開的節點會一直等 TF（11/10 第一次測時就是腳本先跑完、假 roboRIO 結束，誤以為是 DDS 的問題）
"""

import argparse
import math
import os
import statistics
import sys
import time

import ntcore

from tel_nav_bridge.fake_rio import RioNt, cmd_check, status_check

from . import field_spec, nav_spec
from .scan_sim import CLUTTER_BOXES, OdomModel, pose_error, wrap

LOOP_SEC = 0.02  # roboRIO 的迴圈
PI_SYNC_SEC = 3.0  # 看到 heartbeat 之後等多久才送起始位姿（nav_bridge 跟 NT server 對時）
READY_TIMEOUT_SEC = 120.0  # 最多等 Nav2 開好多久
DEFAULT_INITIAL_ERROR = (0.03, -0.02, math.radians(1.0))  # /rio/initial_pose 故意擺歪（實際擺車的誤差）
OPPONENT_BOX = CLUTTER_BOXES[0]  # fake_scan 的對手（0.5 m 方形）
SIM_ACCEL = 5.0  # ★ 模擬的車子最大加速度 m/s²（swerve 實際約 4–6；Nav2 自己限 3）
SIM_ALPHA = 12.0  # rad/s²
# PASS 的門檻
MAX_ARRIVE_ERR = 0.15  # 回報到達時真實位姿離目標多遠（xy_goal_tolerance 0.1 ＋ AMCL 誤差）
MAX_FAIL_REPORT_SEC = 2.0  # 規劃失敗多久內要回報「失敗」
MIN_OPPONENT_CLEARANCE = 0.05  # 車框離對手最近不能小於這個（m）
RED_LINE_X = nav_spec.RED_LINE_X

_P = nav_spec.shooting_points()
_G = {k: nav_spec.nav_goal(v) for k, v in _P.items()}

# 腳本：('phase', 階段, 秒數)、('start',)（送 /rio/initial_pose）、('wait_ready',)（等 Nav2 開好）、
# ('drive', 名稱, (x, y, θ), 預期的結果, 選項)。選項：regoal_after／regoal（同一個迴圈取消、送新目標）、cancel_after。
SCRIPT = [
    ('phase', 'DISABLED', 0.5),
    ('start',),
    ('wait_ready',),
    ('phase', 'DISABLED', 1.0),
    ('drive', '起始框 → 中間射擊點', _G['center'], 'ARRIVED', {}),
    ('phase', 'AIM', 1.0),
    ('phase', 'SHOOT', 1.0),
    # 開到一半換目標（roboRIO 同一個迴圈取消舊的、送新的；nav_bridge 直接送新目標，bt_navigator 搶先換掉）
    ('drive', '換目標 → 左欄射擊點', (1.2, 1.0, 0.0), 'ARRIVED', {'regoal_after': 1.0, 'regoal': _G['left']}),
    ('phase', 'AIM', 0.5),
    # 直線會穿過對手（fake_scan 的 CLUTTER_BOXES[0]，中心 (2.3, 2.2)）：要繞過去
    ('drive', '繞過對手', (1.4, 2.2, 0.0), 'ARRIVED', {}),
    ('drive', 'roboRIO 取消', (3.0, 0.9, 0.0), 'CANCELED', {'cancel_after': 0.8}),
    ('drive', '目標在紅線的 keepout 裡', (4.8, 2.0, 0.0), 'FAILED', {}),
    ('drive', '目標在對手身上', (2.3, 2.2, 0.0), 'FAILED', {}),
    ('drive', '左邊備用點', _G['left_backup'], 'ARRIVED', {}),
    ('phase', 'DONE', 1.0),
]
ANY = '*'  # 預期的結果：不管（被 SIGKILL 的那一次）
# --kill 模式（nav2_test.sh --kill 節點）：中間射擊點射完後，開往左邊備用點的半路建立 --kill-file（nav2_test.sh 看到就
# SIGKILL 那個 Nav2 節點，launch 2 s 後重開它），那一次開車的結果不管（roboRIO 會改走直線）；接著等 --recovered-file
# （nav2_test.sh 看到 lifecycle_watchdog 把它重新 activate 了）再照常跑後面的，全部要對
KILL_STEPS = [
    ('drive', 'Nav2 開到一半被 SIGKILL', _G['left_backup'], ANY, {'kill_after': 1.5}),
    ('wait_recover',),
    ('phase', 'DISABLED', 1.0),
]
RECOVER_TIMEOUT_SEC = 60.0
MAX_RECOVER_SEC = 30.0  # SIGKILL 後多久要重新 active（launch 重開 2 s＋watchdog 等 3 s＋configure、activate）


def build_script(kill=False):
    if not kill:
        return list(SCRIPT)
    i = SCRIPT.index(('phase', 'SHOOT', 1.0)) + 1
    return SCRIPT[:i] + KILL_STEPS + SCRIPT[i:]


# ---------------- 純 Python 的計算（電腦上測） ----------------
class RobotSim:
    """roboRIO＋swerve 的簡化模型：車身座標的速度指令先換成場地座標（用現在的車頭角），速度往指令靠，加速度不超過
    accel（m/s²）、alpha（rad/s²），速度不超過 vmax、wmax（roboRIO 的 navMaxLinearSpeed、navMaxAngularSpeed）。
    cmd = None：停車（照加速度上限減速）。"""

    def __init__(self, pose, accel=SIM_ACCEL, alpha=SIM_ALPHA, vmax=nav_spec.NAV_MAX_LINEAR_SPEED,
                 wmax=nav_spec.NAV_MAX_ANGULAR_SPEED):
        self.pose = tuple(pose)
        self.vel = (0.0, 0.0, 0.0)  # 場地座標
        self.accel, self.alpha, self.vmax, self.wmax = accel, alpha, vmax, wmax

    def target(self, cmd):
        if cmd is None:
            return 0.0, 0.0, 0.0
        vx, vy, w = cmd
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        fx, fy = c * vx - s * vy, s * vx + c * vy
        speed = math.hypot(fx, fy)
        if speed > self.vmax:
            fx, fy = fx * self.vmax / speed, fy * self.vmax / speed
        return fx, fy, max(-self.wmax, min(self.wmax, w))

    def step(self, dt, cmd):
        tx, ty, tw = self.target(cmd)
        vx, vy, w = self.vel
        dx, dy = tx - vx, ty - vy
        d = math.hypot(dx, dy)
        lim = self.accel * dt
        if d > lim:
            dx, dy = dx * lim / d, dy * lim / d
        dw = max(-self.alpha * dt, min(self.alpha * dt, tw - w))
        nv = (vx + dx, vy + dy, w + dw)
        x, y, th = self.pose
        # 中點法：位移用這一步前後速度的平均
        self.pose = (x + (vx + nv[0]) / 2 * dt, y + (vy + nv[1]) / 2 * dt, wrap(th + (w + nv[2]) / 2 * dt))
        self.vel = nv
        return self.pose

    def body_velocity(self):
        """車身座標的速度（/rio/odom 的格式）。"""
        vx, vy, w = self.vel
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        return c * vx + s * vy, -s * vx + c * vy, w


def footprint_corners(pose, half_l=nav_spec.HALF_FRAME_LENGTH, half_w=nav_spec.HALF_FRAME_WIDTH):
    """車框四個角（場地座標，逆時針）。"""
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    return [(x + c * a - s * b, y + s * a + c * b)
            for a, b in ((half_l, half_w), (-half_l, half_w), (-half_l, -half_w), (half_l, -half_w))]


def _seg_point_dist(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def _overlap(poly_a, poly_b):
    """兩個凸多邊形有沒有重疊（分離軸）。"""
    for poly in (poly_a, poly_b):
        n = len(poly)
        for i in range(n):
            (x0, y0), (x1, y1) = poly[i], poly[(i + 1) % n]
            nx, ny = y1 - y0, x0 - x1
            pa = [nx * px + ny * py for px, py in poly_a]
            pb = [nx * px + ny * py for px, py in poly_b]
            if max(pa) < min(pb) or max(pb) < min(pa):
                return False
    return True


def polygon_distance(poly_a, poly_b):
    """兩個凸多邊形的最近距離（重疊是 0）。"""
    if _overlap(poly_a, poly_b):
        return 0.0
    best = math.inf
    for p_poly, q_poly in ((poly_a, poly_b), (poly_b, poly_a)):
        n = len(q_poly)
        for p in p_poly:
            for i in range(n):
                best = min(best, _seg_point_dist(p, q_poly[i], q_poly[(i + 1) % n]))
    return best


def box_polygon(box):
    x0, y0, x1, y1 = box
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def opponent_clearance(pose, box=OPPONENT_BOX):
    """車框離對手（長方形）多遠。"""
    return polygon_distance(footprint_corners(pose), box_polygon(box))


def red_line_margin(pose):
    """車框最前面離紅線還有多遠（負的 = 壓到紅線）。"""
    return RED_LINE_X - max(p[0] for p in footprint_corners(pose))


def wall_margin(pose):
    """車框離左右兩面牆、操作區那側的隔板多遠（負的 = 撞牆）。"""
    pts = footprint_corners(pose)
    return min(min(p[1] for p in pts), field_spec.WORK_AREA_WIDTH - max(p[1] for p in pts), min(p[0] for p in pts))


class DriveRecord:
    def __init__(self, n, name, goal, expect):
        self.n, self.name, self.goal, self.expect = n, name, goal, expect
        self.ids = []
        self.final_goal = goal
        self.outcome = None
        self.start = None
        self.end = None
        self.first_cmd_sec = None
        self.fail_sec = None
        self.arrive_pose = None
        self.arrive_speed = None
        self.max_speed = 0.0
        self.cmd_after_cancel = None  # 取消之後 0.3–1.0 s 還有沒有收到這個目標的指令


# ---------------- 假的 roboRIO ----------------
class Nav2Test:

    def __init__(self, args, steps=None):
        self.args = args
        self.steps = build_script(bool(getattr(args, 'kill_file', ''))) if steps is None else list(steps)
        self.kill_at = None  # 建立 --kill-file 的時間
        self.recover_sec = None  # 從建立 --kill-file 到看到 --recovered-file 幾秒
        self.model = OdomModel()
        start = field_spec.START_POSES['right']
        self.sim = RobotSim(start)
        e = args.initial_error
        self.believed = (start[0] + e[0], start[1] + e[1], wrap(start[2] + e[2]))
        self.rio = RioNt(args.listen, args.port)
        self.pose_pub = self.rio.inst.getDoubleArrayTopic('/rio/pose').publish(
            ntcore.PubSubOptions(sendAll=True, periodic=0.02))
        self.now = ntcore._now() / 1e6
        self.t0 = self.now
        self.next_id = 1
        self.phase_sent = None
        self.last_hb, self.hb_change, self.hb_first = None, None, None
        self.status = []
        self.cmd = None  # (vx, vy, ω, 編號, 收到的時間)
        self._last_cmd_raw = []
        self.active_cmd = None  # 現在執行的指令（None = 停車）
        self.goal_log, self.cancel_log, self.status_log, self.cmd_log = [], [], [], []
        self.drives = []
        self.track = []  # (時間, x, y, θ, 速度)
        self.min_opp, self.min_red, self.min_wall = math.inf, math.inf, math.inf
        self.ready_at = None
        self.started = time.monotonic()

    def log(self, text):
        print(f'[{self.now - self.t0:7.2f}] {text}')

    def set_phase(self, phase):
        if phase != self.phase_sent:
            self.phase_sent = phase
            self.rio.phase_pub.set(['FIRST', phase, 'CENTER_TOP' if phase in ('AIM', 'SHOOT') else ''])
            self.log(f'/rio/phase = FIRST {phase}')

    def pi_online(self):
        return self.hb_change is not None and self.now - self.hb_change <= 0.5

    def send_goal(self, goal):
        gid = self.next_id
        self.next_id += 1
        self.rio.goal_pub.set([float(gid), *goal])
        self.goal_log.append((self.now, 0, gid, goal))
        return gid

    def cancel_goal(self, gid, regoal=False):
        self.rio.goal_pub.set([float(gid)])
        self.cancel_log.append((self.now, 0, gid, regoal))

    # ---------------- NT ----------------
    def read(self):
        r = self.rio
        for v in r.hb_q.readQueue():
            if v.value != self.last_hb:
                self.last_hb, self.hb_change = v.value, self.now
                if self.hb_first is None:
                    self.hb_first = self.now
                    self.log('看到 nav_bridge 的 heartbeat')
        for v in r.status_q.readQueue():
            if len(v.value) >= 2:
                self.status_log.append((self.now, 0, int(round(v.value[0])), int(round(v.value[1]))))
        self.cmd_log += [(self.now, 0, list(v.value)) for v in r.cmd_q.readQueue()]
        r.lidar_q.readQueue()
        r.opp_q.readQueue()
        self.status = list(r.status_sub.get())
        cmd = list(r.cmd_sub.get())
        if len(cmd) >= 5 and cmd != self._last_cmd_raw:
            self.cmd = (cmd[0], cmd[1], cmd[2], int(round(cmd[4])), self.now)
        self._last_cmd_raw = cmd

    def send_odom(self, samples):
        for t, pose, body in samples:
            odom = self.model.odom_from_true(pose)
            vel = (body[0] * self.model.scale, body[1] * self.model.scale, body[2])
            self.rio.odom_pub.set([*odom, *vel, t], int(t * 1e6))
        self.pose_pub.set([*self.sim.pose, self.now], int(self.now * 1e6))

    # ---------------- 腳本 ----------------
    def run_step(self, step):
        kind = step[0]
        if kind == 'phase':
            self.set_phase(step[1])
            end = self.now + step[2]
            while self.now < end:
                yield
        elif kind == 'start':
            while not (self.pi_online() and self.now - self.hb_first >= PI_SYNC_SEC):
                if time.monotonic() - self.started > self.args.wait_pi:
                    raise TimeoutError(f'{self.args.wait_pi:.0f} 秒還沒看到 nav_bridge（/pi/heartbeat）')
                yield
            self.rio.init_pub.set([*self.believed, self.now], int(self.now * 1e6))
            self.log(f'/rio/initial_pose = ({self.believed[0]:.3f}, {self.believed[1]:.3f}, '
                     f'{math.degrees(self.believed[2]):.1f}°)，真的起點 {self.sim.pose}')
        elif kind == 'wait_ready':
            path = self.args.ready_file
            wait_start = self.now
            while path and not os.path.exists(path):
                if self.now - wait_start > READY_TIMEOUT_SEC:
                    raise TimeoutError(f'{READY_TIMEOUT_SEC:.0f} 秒 Nav2 還沒開好（沒有 {path}）')
                yield
            self.ready_at = self.now
            self.log(f'Nav2 開好了（等了 {self.now - wait_start:.1f} s）')
        elif kind == 'wait_recover':
            path = self.args.recovered_file
            self.set_phase('DISABLED')
            while self.kill_at is not None and not os.path.exists(path):
                if self.now - self.kill_at > RECOVER_TIMEOUT_SEC:
                    self.log(f'SIGKILL 之後 {RECOVER_TIMEOUT_SEC:.0f} 秒還沒重新 active（沒有 {path}），照樣往下跑')
                    return
                yield
            if self.kill_at is not None:
                self.recover_sec = self.now - self.kill_at
                self.log(f'被 SIGKILL 的節點重新 active 了（{self.recover_sec:.1f} s 後）')
        elif kind == 'drive':
            yield from self.drive(*step[1:4], **step[4])

    def drive(self, name, goal, expect, regoal_after=None, regoal=None, cancel_after=None, kill_after=None,
              timeout=12.0):
        rec = DriveRecord(len(self.drives) + 1, name, goal, expect)
        self.drives.append(rec)
        self.set_phase('DRIVE')
        rec.start = start = self.now
        gid = self.send_goal(goal)
        rec.ids.append(gid)
        goal_sent, stage, stage_start, ack, prev_id = start, 'NAV_WAIT', start, False, 0
        self.log(f'開車 {rec.n}（{name}）：/rio/nav/goal = [{gid}, {goal[0]:.3f}, {goal[1]:.3f}, {goal[2]:.3f}]')

        def fresh(i):
            c = self.cmd
            return c is not None and c[3] == i and self.now - c[4] <= nav_spec.NAV_COMMAND_TIMEOUT and self.pi_online()

        def status_of(i):
            s = self.status
            return int(round(s[1])) if len(s) >= 2 and int(round(s[0])) == i else None

        def finish(outcome):
            self.cancel_goal(gid)
            self.active_cmd = None
            rec.outcome = outcome
            rec.end = self.now
            p = self.sim.pose
            self.log(f'開車 {rec.n}：{outcome}（目標 {gid}，{self.now - start:.2f} s；車子在 ({p[0]:.3f}, {p[1]:.3f}, '
                     f'{math.degrees(p[2]):.1f}°)，速度 {math.hypot(*self.sim.vel[:2]):.2f} m/s）')

        while True:
            yield
            now = self.now
            rec.max_speed = max(rec.max_speed, math.hypot(*self.sim.vel[:2]))
            if kill_after is not None and self.kill_at is None and now - start >= kill_after:
                open(self.args.kill_file, 'w').close()
                self.kill_at = now
                self.log(f'開車 {rec.n}：建立 {self.args.kill_file}（nav2_test.sh 會 SIGKILL Nav2 的節點）')
            if cancel_after is not None and now - start >= cancel_after:
                finish('CANCELED')
                break
            if regoal is not None and len(rec.ids) == 1 and now - start >= regoal_after:
                self.cancel_goal(gid, regoal=True)
                prev_id = gid
                gid = self.send_goal(regoal)
                rec.ids.append(gid)
                rec.final_goal = regoal
                goal_sent, ack = now, False
                if stage == 'NAV_WAIT':
                    stage_start = now
                self.log(f'開車 {rec.n}：換目標 → [{gid}, {regoal[0]:.3f}, {regoal[1]:.3f}, {regoal[2]:.3f}]'
                         f'（同一個迴圈取消 {prev_id}）')
            if now - start > timeout:
                finish('TIMEOUT')
                break
            st = status_of(gid)
            if st == 1:
                ack = True
            if stage == 'NAV_WAIT':
                if fresh(gid):
                    stage = 'NAV'
                    rec.first_cmd_sec = now - goal_sent
                    self.active_cmd = self.cmd[:3]
                elif not self.pi_online():
                    finish('OFFLINE')
                    break
                elif st == 3:
                    rec.fail_sec = now - goal_sent
                    finish('FAILED')
                    break
                elif now - stage_start > nav_spec.NAV_FIRST_COMMAND_TIMEOUT:
                    finish('NO_CMD')
                    break
            else:
                if ack and st == 2:
                    rec.arrive_pose = self.sim.pose
                    rec.arrive_speed = math.hypot(*self.sim.vel[:2])
                    finish('ARRIVED')
                    break
                if not self.pi_online():
                    finish('OFFLINE')
                    break
                if st == 3:
                    rec.fail_sec = now - goal_sent
                    finish('FAILED')
                    break
                if fresh(gid):
                    prev_id = 0
                    self.active_cmd = self.cmd[:3]
                elif prev_id and now - goal_sent <= nav_spec.NAV_FIRST_COMMAND_TIMEOUT and fresh(prev_id):
                    self.active_cmd = self.cmd[:3]  # 換目標後新目標的指令還沒來：舊的照用（roboRIO 也是）
                else:
                    finish('NO_CMD_AFTER_REGOAL' if prev_id else 'STALE')
                    break
        if rec.outcome == 'CANCELED':
            # 取消之後 0.3–1.0 s：nav_bridge 不能再轉送這個目標的指令（Nav2 也停了）
            t_cancel = self.now
            while self.now - t_cancel < 1.0:
                yield
            rec.cmd_after_cancel = sum(1 for r, _, v in self.cmd_log
                                       if len(v) >= 5 and int(round(v[4])) == gid and t_cancel + 0.3 <= r)
        else:
            stop = self.now + 0.3  # roboRIO 接手：停下來
            while self.now < stop:
                yield

    # ---------------- 主迴圈 ----------------
    def run(self):
        steps = list(self.steps)
        current = None
        next_report = time.monotonic() + 1.0
        last = self.now
        self.set_phase('DISABLED')
        while True:
            loop_start = time.monotonic()
            self.now = ntcore._now() / 1e6
            self.read()
            while current is None and steps:
                current = self.run_step(steps.pop(0))
            if current is None:
                break
            try:
                next(current)
            except StopIteration:
                current = None
            # 車子：每個迴圈分兩半步，各送一筆里程計（100 Hz，跟 roboRIO 一樣）
            dt = max(0.0, min(0.1, self.now - last))
            last = self.now
            samples = []
            for k in (1, 2):
                self.sim.step(dt / 2, self.active_cmd)
                samples.append((self.now - dt / 2 * (2 - k), self.sim.pose, self.sim.body_velocity()))
            self.send_odom(samples)
            self.rio.inst.flush()
            p = self.sim.pose
            self.min_opp = min(self.min_opp, opponent_clearance(p))
            self.min_red = min(self.min_red, red_line_margin(p))
            self.min_wall = min(self.min_wall, wall_margin(p))
            self.track.append((self.now - self.t0, *p, math.hypot(*self.sim.vel[:2]), *(self.active_cmd or (0, 0, 0))))
            if loop_start >= next_report:
                next_report += 1.0
                if self.phase_sent == 'DRIVE':
                    self.log(f'車子 ({p[0]:.2f}, {p[1]:.2f}, {math.degrees(p[2]):.0f}°)、{math.hypot(*self.sim.vel[:2]):.2f} m/s'
                             f'，status {self.status}')
            time.sleep(max(0.0, LOOP_SEC - (time.monotonic() - loop_start)))
        time.sleep(0.3)
        self.now = ntcore._now() / 1e6
        self.read()
        self.close()

    def close(self):
        self.pose_pub.close()
        self.rio.close()


def analyze(test):
    """回傳 [(ok, 說明)]。"""
    checks = []
    for d in test.drives:
        extra = []
        ok = d.expect == ANY or d.outcome == d.expect
        if d.first_cmd_sec is not None:
            extra.append(f'第一個速度指令 {d.first_cmd_sec * 1000:.0f} ms')
        if d.expect == 'ARRIVED' and d.outcome == 'ARRIVED':
            err, _ = pose_error(d.arrive_pose, d.final_goal)
            dth = abs(wrap(d.arrive_pose[2] - d.final_goal[2]))
            ok &= err <= MAX_ARRIVE_ERR
            extra.append(f'{d.end - d.start:.2f} s 到達，離目標 {err * 100:.1f} cm、{math.degrees(dth):.1f}°，'
                         f'那時 {d.arrive_speed:.2f} m/s，最快 {d.max_speed:.2f} m/s')
        if d.expect == 'FAILED' and d.outcome == 'FAILED':
            ok &= d.fail_sec is not None and d.fail_sec <= MAX_FAIL_REPORT_SEC
            extra.append(f'{(d.fail_sec or 0) * 1000:.0f} ms 回報失敗')
        if d.expect == 'CANCELED':
            ok &= d.cmd_after_cancel == 0
            extra.append(f'取消 0.3 s 後還收到這個目標的指令 {d.cmd_after_cancel} 筆')
        want = '不管：被 SIGKILL 的那一次，roboRIO 會改走直線' if d.expect == ANY else d.expect
        checks.append((ok, f'開車 {d.n}（{d.name}）{tuple(round(v, 3) for v in d.goal)}：{d.outcome}（預期 {want}）'
                           + ('，' + '，'.join(extra) if extra else '')))
    if getattr(test, 'kill_at', None) is not None:
        rs = test.recover_sec
        checks.append((rs is not None and rs <= MAX_RECOVER_SEC,
                       'SIGKILL 之後 ' + ('沒有重新 active' if rs is None else f'{rs:.1f} s 重新 active')
                       + f'（最多 {MAX_RECOVER_SEC:.0f} s；之後的開車要全部對）'))
    checks.append((test.min_red >= 0.0, f'車框離紅線最近 {test.min_red * 100:.1f} cm（負的 = 壓到）'))
    checks.append((test.min_opp >= MIN_OPPONENT_CLEARANCE,
                   f'車框離對手最近 {test.min_opp * 100:.1f} cm（至少 {MIN_OPPONENT_CLEARANCE * 100:.0f} cm）'))
    checks.append((test.min_wall >= 0.0, f'車框離牆最近 {test.min_wall * 100:.1f} cm（起始框本來就只有 5 cm）'))
    n, not_forward, bad_id, (amin, amax), cleared = cmd_check(test.cmd_log, test.goal_log, test.cancel_log)
    checks.append((n > 0 and not_forward == 0 and bad_id == 0 and amin is not None and -0.005 <= amin and amax <= 0.06,
                   f'速度指令 {n} 筆（經 nav_bridge）：時間沒往前 {not_forward}、編號不是那時的目標 {bad_id}、收到時多舊 '
                   f'{(amin or 0) * 1000:.0f}～{(amax or 0) * 1000:.0f} ms'))
    late_ack, no_idle, worst = status_check(test.status_log, test.goal_log, test.cancel_log)
    checks.append((not late_ack and not no_idle,
                   f'每個新目標回「導航中」最慢 {worst * 1000:.0f} ms' + (f'；太慢或沒回：{late_ack}' if late_ack else '')
                   + (f'；取消後沒回「待命」：{no_idle}' if no_idle else '')))
    return checks


def summarize(test):
    print('---- 總結（nav2_test_rio）')
    if test.ready_at is None:
        print('    NG Nav2 沒有開好，沒有開始')
        return 1
    checks = analyze(test)
    for ok, text in checks:
        print(f'    {"OK" if ok else "NG"} {text}')
    rates = []
    cmds = [r for r, _, v in test.cmd_log if len(v) >= 5 and int(round(v[4])) != 0]
    if len(cmds) > 1:
        gaps = [b - a for a, b in zip(cmds, cmds[1:]) if b - a < 0.5]
        if gaps:
            rates.append(f'速度指令間隔中位數 {statistics.median(gaps) * 1000:.0f} ms、最長 {max(gaps) * 1000:.0f} ms')
    print('    ' + '；'.join(rates + [f'整趟 {test.now - test.ready_at:.0f} s']))
    if getattr(test.args, 'csv', ''):
        with open(test.args.csv, 'w', encoding='utf-8') as f:
            f.write('t,x,y,theta,speed,cmd_vx,cmd_vy,cmd_w\n')
            for row in test.track:
                f.write(','.join(f'{v:.4f}' for v in row) + '\n')
        print(f'    車子的軌跡存在 {test.args.csv}')
    return 0 if all(ok for ok, _ in checks) else 1


def _floats(text, n):
    v = [float(a) for a in text.split(',')]
    if len(v) != n:
        raise argparse.ArgumentTypeError(f'要 {n} 個數字（逗號分開）：{text}')
    return tuple(v)


def main(argv=None):
    p = argparse.ArgumentParser(description='Nav2 測試用的假 roboRIO（車子照 Nav2 的速度指令開；跟 fake_scan 一起用）')
    p.add_argument('--listen', default='', help='聽哪個位址（預設全部）')
    p.add_argument('--port', type=int, default=5810)
    p.add_argument('--ready-file', default='', help='等這個檔案出現（Nav2 開好了）才開始送目標')
    p.add_argument('--initial-error', type=lambda s: _floats(s, 3), default=DEFAULT_INITIAL_ERROR,
                   help='起點擺歪多少：x,y,θ（m、m、rad）')
    p.add_argument('--wait-pi', type=float, default=60.0, help='最多等 nav_bridge 幾秒')
    p.add_argument('--csv', default='', help='車子的軌跡存成 CSV')
    p.add_argument('--kill-file', default='',
                   help='--kill 模式：開到一半建立這個檔案（nav2_test.sh 看到就 SIGKILL 一個 Nav2 節點）')
    p.add_argument('--recovered-file', default='', help='--kill 模式：等這個檔案出現（被 kill 的節點重新 active）')
    p.add_argument('--idle', type=float, default=None, metavar='秒',
                   help='不跑腳本：DISABLED 停在右邊起始框這麼多秒（一直送 /rio/odom、/rio/pose，像開賽前的 roboRIO），'
                        'Ctrl+C 或時間到結束、結束碼 0（賽前檢查的測試 prematch_test.sh 用）')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace', line_buffering=True)
    if args.idle is not None:
        test = Nav2Test(args, steps=[('phase', 'DISABLED', args.idle)])
        print(f'假的 roboRIO（待機）：NT server 在 port {args.port}，DISABLED 停在右邊起始框 {args.idle:g} 秒')
        try:
            test.run()
        except KeyboardInterrupt:
            test.close()
        print('待機結束')
        return 0
    test = Nav2Test(args)
    print(f'Nav2 測試的假 roboRIO：NT server 在 port {args.port}')
    try:
        test.run()
    except KeyboardInterrupt:
        test.close()
        print('中途停止')
        return 130
    except TimeoutError as e:
        print(f'停止：{e}')
        test.close()
    return summarize(test)


if __name__ == '__main__':
    sys.exit(main())
