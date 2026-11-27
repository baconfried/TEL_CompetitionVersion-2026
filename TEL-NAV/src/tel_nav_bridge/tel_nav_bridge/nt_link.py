"""定位避障 Pi 跟 roboRIO 之間的 NetworkTables（pyntcore），格式照 TEL-RIO/ORANGE_PI_NT.md。

不依賴 rclpy，電腦上也能測（test_nt_link.py 會開一個本機的 NT server）。視覺 Pi 的 topic（/pi/vision/*）不送也不收。
"""

import ntcore

from .nt_time import NtClock, ServerTimeResync

CLIENT_NAME = 'tel-nav'  # 視覺 Pi 是 tel-vision
RESYNC_CLIENT_NAME = 'tel-nav-sync'  # 重新對時用的短暫 client

# 定位避障 Pi → roboRIO
HEARTBEAT_TOPIC = '/pi/heartbeat'  # int，每次加一，10 Hz（名字沿用只有一片 Pi 的時候）
LIDAR_POSE_TOPIC = '/pi/lidar/pose'  # double[7]：x, y, θ, σx, σy, σθ, 擷取時間；10 Hz、sendAll
CMD_VEL_TOPIC = '/pi/nav/cmd_vel'  # double[5]：vx, vy, ω（車身座標）, 時間, 目標點編號；20 Hz
STATUS_TOPIC = '/pi/nav/status'  # double[2]：目標點編號, 狀態（0 待命、1 導航中、2 到達、3 失敗）；有變化時送
OPPONENTS_TOPIC = '/pi/opponents'  # double[1+6n]：擷取時間, 每台對手 id, x, y, vx, vy, moving；10 Hz
# roboRIO → 定位避障 Pi
ODOM_TOPIC = '/rio/odom'  # double[7]：x, y, θ（odom 座標系，開機後不重設）, vx, vy, ω（車身座標）, 時間；100 Hz、sendAll
GOAL_TOPIC = '/rio/nav/goal'  # double[4]：目標點編號, x, y, θ；double[1]（編號）= 取消；有變化時（sendAll）
INITIAL_POSE_TOPIC = '/rio/initial_pose'  # double[4]：x, y, θ, 時間；開賽重設位姿時送一次
PHASE_TOPIC = '/rio/phase'  # string[3]：半場, 階段, 目前目標名稱
# double[4]：x, y, θ（融合後，map 座標）, 時間；50 Hz、sendAll。本來是給視覺 Pi 的，這裡只在 AMCL 重開時拿來重設它
POSE_TOPIC = '/rio/pose'


class _TempClient:
    """重新對時用的短暫 NT client（不訂閱、不送任何 topic）。跟 TEL-PI 的 nt_link.py 一樣。"""

    def __init__(self, server, port, name):
        self.inst = ntcore.NetworkTableInstance.create()
        self.inst.startClient4(name)
        self.inst.setServer(server, port)

    def offset_us(self):
        return self.inst.getServerTimeOffset()

    def close(self):
        self.inst.stopClient()
        ntcore.NetworkTableInstance.destroy(self.inst)


class NavNtLink:
    """定位避障 Pi 這邊的 NT client：建好所有 topic、開機先送「待命」，再連到 roboRIO（ntcore 會自己重連）。

    inst：要用的 NetworkTableInstance（預設 getDefault()；測試時傳 NetworkTableInstance.create()）。
    port：0 = NT4 預設的 5810。
    resync_period_sec：每隔多久重新對時（nt_time.py 的 ServerTimeResync，要定時呼叫 poll_resync）。
    """

    def __init__(self, server, client_name=CLIENT_NAME, port=0, inst=None, resync_period_sec=30.0):
        self.inst = inst if inst is not None else ntcore.NetworkTableInstance.getDefault()
        self.resync = ServerTimeResync(lambda: _TempClient(server, port, RESYNC_CLIENT_NAME), resync_period_sec)
        self.clock = NtClock(lambda: self.resync.offset_us(self.inst.getServerTimeOffset()), ntcore._now)
        self.heartbeat = 0
        self.status = None
        self._last_cmd_time = None

        # periodic=0.005：flush() 有 5 ms 的限速，上一個 flush 不到 5 ms 又 flush 的話這次不送，值要等 publisher 的
        # periodic 才出去（預設 0.1 s，11/01 在筆電量到晚約 160 ms；改成 0.005 晚約 10 ms）。heartbeat、速度指令、位姿、
        # 狀態各自 flush，常常撞在一起。periodic 到了也只送有變的值，流量不會變多
        fast = ntcore.PubSubOptions(periodic=0.005)
        self._hb_pub = self.inst.getIntegerTopic(HEARTBEAT_TOPIC).publish(fast)
        self._lidar_pub = self.inst.getDoubleArrayTopic(LIDAR_POSE_TOPIC).publish(
            ntcore.PubSubOptions(sendAll=True, periodic=0.005))
        self._cmd_pub = self.inst.getDoubleArrayTopic(CMD_VEL_TOPIC).publish(fast)
        # keepDuplicates：ntcore 不送「跟上次送出去的一樣」的值，而且重連後還是拿斷線前送出去的比（11/01 在筆電試的）。
        # 狀態會重複（roboRIO 重開機前後都是 [1, 1]），不加的話重開後的「導航中」送不出去。send_status 自己會擋重複的
        self._status_pub = self.inst.getDoubleArrayTopic(STATUS_TOPIC).publish(
            ntcore.PubSubOptions(keepDuplicates=True, periodic=0.005))
        self._opp_pub = self.inst.getDoubleArrayTopic(OPPONENTS_TOPIC).publish(fast)

        # NT4 的 server 預設每 100 ms 才把變更送給 client：/rio/odom 調成 0.01，其他 0.02。全部 sendAll＋readQueue：
        # 每一筆里程計都要發成 /odom、TF；取消＋新目標在同一個迴圈送也要兩筆都收到；只出現一個迴圈的階段也收得到
        self._odom_sub = self.inst.getDoubleArrayTopic(ODOM_TOPIC).subscribe(
            [], ntcore.PubSubOptions(sendAll=True, pollStorage=20, periodic=0.01))
        fast_all = ntcore.PubSubOptions(sendAll=True, pollStorage=20, periodic=0.02)
        self._goal_sub = self.inst.getDoubleArrayTopic(GOAL_TOPIC).subscribe([], fast_all)
        self._init_sub = self.inst.getDoubleArrayTopic(INITIAL_POSE_TOPIC).subscribe([], fast_all)
        self._phase_sub = self.inst.getStringArrayTopic(PHASE_TOPIC).subscribe(['FIRST', 'DISABLED', ''], fast_all)
        # /rio/pose 只要最新的一筆（AMCL 重開時用）：不用 sendAll；periodic 0.02 = 最多晚 20 ms 收到
        self._pose_sub = self.inst.getDoubleArrayTopic(POSE_TOPIC).subscribe([], ntcore.PubSubOptions(periodic=0.02))

        self.send_status(0, 0)  # 開機：沒有目標、待命（上次送的不能留著）
        self.inst.startClient4(client_name)
        self.inst.setServer(server, port)

    def close(self):
        """停掉 client，並把每個 publisher、subscriber 關掉。NetworkTableInstance 刪掉再開新的時，新的會用到一樣的 handle
        編號：這些物件晚一點才被回收（self.clock 的 lambda 參照 self，要等 Python 的循環回收）的話，會把新 instance 上的
        關掉（電腦上的測試一個接一個開 NT server 時遇到）。"""
        self.resync.close()
        self.inst.stopClient()
        for h in (self._hb_pub, self._lidar_pub, self._cmd_pub, self._status_pub, self._opp_pub,
                  self._odom_sub, self._goal_sub, self._init_sub, self._phase_sub, self._pose_sub):
            h.close()

    def connected(self):
        return self.inst.isConnected()

    def poll_resync(self, now):
        """定時呼叫（約 10 Hz，now = time.monotonic()）：重新對時。量完一次時回傳 ServerTimeResync.poll 的結果。"""
        return self.resync.poll(now, self.inst.getServerTimeOffset())

    def resync_status(self, now):
        """重新對時的狀態（ServerTimeResync.status；還沒對好時 None）。"""
        return self.resync.status(now)

    # ---------------- 定位避障 Pi → roboRIO ----------------
    def send_heartbeat(self):
        """heartbeat 加一並送出（roboRIO 0.5 s 沒看到變化就當這片離線）。回傳送出的值。"""
        self.heartbeat += 1
        self._hb_pub.set(self.heartbeat)
        self.inst.flush()
        return self.heartbeat

    def send_lidar_pose(self, x, y, theta, sx, sy, stheta, age_sec):
        """送一筆 AMCL 位姿。age_sec = 現在的 ROS 時間 − 這一圈掃描的時間戳（秒）。還沒跟 roboRIO 對好時不送，回傳 False。"""
        t = self.clock.server_time_of_age(age_sec)
        if t is None:
            return False
        self._lidar_pub.set([float(x), float(y), float(theta), float(sx), float(sy), float(stheta), t])
        self.inst.flush()
        return True

    def send_cmd_vel(self, vx, vy, omega, goal_id):
        """送一筆 Nav2 的速度指令（車身座標），時間 = 現在的 NT server 時間，每一筆都不一樣（roboRIO 靠值有沒有變判斷
        新指令）。速度指令晚到沒辦法補償：送完馬上 flush。回傳送出的時間；還沒對好時不送，回傳 None。"""
        t = self.clock.server_now()
        if t is None:
            return None
        if self._last_cmd_time is not None and t <= self._last_cmd_time:
            t = self._last_cmd_time + 1e-6  # 重新對時往回調了一點，或兩筆在同一個 µs：時間還是要變
        self._last_cmd_time = t
        self._cmd_pub.set([float(vx), float(vy), float(omega), t, float(goal_id)])
        self.inst.flush()
        return t

    def clear_cmd_vel(self):
        """斷線時呼叫：速度指令改成 0、目標編號 0。重連時 ntcore 會把最後送的值再送一次；roboRIO 重開機後編號從 1 重來，
        舊的指令要是剛好跟新目標同一個編號，roboRIO 會拿來開 0.2 s。編號 0 不是任何目標，roboRIO 不會執行。"""
        if self._last_cmd_time is None:
            return
        self._last_cmd_time += 1e-6  # 時間還是要變（roboRIO 靠值有沒有變判斷新指令）
        self._cmd_pub.set([0.0, 0.0, 0.0, self._last_cmd_time, 0.0])
        self.inst.flush()

    def send_status(self, goal_id, status):
        """送 /pi/nav/status。跟上次送的一樣就不送，回傳 False。"""
        value = (int(goal_id), int(status))
        if value == self.status:
            return False
        self._status_pub.set([float(value[0]), float(value[1])])
        self.inst.flush()
        self.status = value
        return True

    def send_opponents(self, age_sec, opponents):
        """送 /pi/opponents。age_sec = 現在的 ROS 時間 − 掃描的時間戳；opponents = 每台對手 id, x, y, vx, vy, moving
        接在一起的數字。還沒對好時不送，回傳 False。"""
        t = self.clock.server_time_of_age(age_sec)
        if t is None:
            return False
        self._opp_pub.set([t] + [float(v) for v in opponents])
        self.inst.flush()
        return True

    # ---------------- roboRIO → 定位避障 Pi ----------------
    def read_odom(self):
        """上次呼叫之後收到的每一筆 /rio/odom，照順序：[(x, y, θ, vx, vy, ω, t_server), …]；長度不對的丟掉。"""
        return [tuple(v.value[:7]) for v in self._odom_sub.readQueue() if len(v.value) >= 7]

    def read_goals(self):
        """上次呼叫之後收到的每一筆 /rio/nav/goal（[編號, x, y, θ] 或 [編號]），照順序。"""
        return [list(v.value) for v in self._goal_sub.readQueue()]

    def read_initial_poses(self):
        """上次呼叫之後收到的每一筆 /rio/initial_pose：[(x, y, θ, t_server), …]；長度不對的丟掉。"""
        return [tuple(v.value[:4]) for v in self._init_sub.readQueue() if len(v.value) >= 4]

    def read_phases(self):
        """上次呼叫之後收到的每一筆 /rio/phase（[半場, 階段, 目標名稱]）。"""
        return [list(v.value) for v in self._phase_sub.readQueue()]

    def read_pose(self):
        """最新的一筆 /rio/pose：(x, y, θ, t_server)；還沒收到、長度不對回傳 None。重連時 ntcore 會重送最後一筆（舊的），
        用之前要看時間。"""
        v = self._pose_sub.get()
        return tuple(v[:4]) if len(v) >= 4 else None
