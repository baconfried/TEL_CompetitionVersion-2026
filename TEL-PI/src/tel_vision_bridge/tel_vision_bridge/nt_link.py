"""視覺 Pi 跟 roboRIO 之間的 NetworkTables（pyntcore），格式照 TEL-RIO/ORANGE_PI_NT.md。

不依賴 rclpy，電腦上也能測（test_nt_link.py 會開一個本機的 NT server）。
"""

import ntcore

from .nt_time import NtClock, ServerTimeResync

CLIENT_NAME = 'tel-vision'  # 定位避障 Pi 是 tel-nav
RESYNC_CLIENT_NAME = 'tel-vision-sync'  # 重新對時用的短暫 client

# 視覺 Pi → roboRIO
HEARTBEAT_TOPIC = '/pi/vision/heartbeat'  # int，每次加一，10 Hz
DESIGNATED_TOPIC = '/pi/vision/designated'  # int：0 左欄、1 中欄、2 右欄，−1 不確定；有變化時送
AIM_TOPIC = '/pi/vision/aim'  # double[3]：目標編號, 偏角（rad，往左為正）, 擷取時間；30 Hz、sendAll
# roboRIO → 視覺 Pi
PHASE_TOPIC = '/rio/phase'  # string[3]：半場, 階段, 目前目標名稱
AIM_TARGET_TOPIC = '/rio/aim/target'  # int：目前瞄準的目標編號（−1 = 沒有）
POSE_TOPIC = '/rio/pose'  # double[4]：x, y, θ（融合後）, 時間（NT server 時間）；50 Hz、sendAll

DESIGNATED_VALUES = (-1, 0, 1, 2)
NUM_TARGETS = 12  # 目標編號 = 欄 × 4 ＋ 排（排 3 = TEL），0–11


class _TempClient:
    """重新對時用的短暫 NT client（不訂閱、不送任何 topic）。"""

    def __init__(self, server, port, name):
        self.inst = ntcore.NetworkTableInstance.create()
        self.inst.startClient4(name)
        self.inst.setServer(server, port)

    def offset_us(self):
        return self.inst.getServerTimeOffset()

    def close(self):
        self.inst.stopClient()
        ntcore.NetworkTableInstance.destroy(self.inst)


class VisionNtLink:
    """視覺 Pi 這邊的 NT client：建好所有 topic、開機先送 −1，再連到 roboRIO（ntcore 會自己重連）。

    inst：要用的 NetworkTableInstance（預設 getDefault()；測試時傳 NetworkTableInstance.create()）。
    port：0 = NT4 預設的 5810。
    resync_period_sec：每隔多久重新對時（nt_time.py 的 ServerTimeResync，要定時呼叫 poll_resync）。
    """

    def __init__(self, server, client_name=CLIENT_NAME, port=0, inst=None, resync_period_sec=30.0):
        self.inst = inst if inst is not None else ntcore.NetworkTableInstance.getDefault()
        self.resync = ServerTimeResync(lambda: _TempClient(server, port, RESYNC_CLIENT_NAME), resync_period_sec)
        self.clock = NtClock(lambda: self.resync.offset_us(self.inst.getServerTimeOffset()), ntcore._now)
        self.heartbeat = 0
        self.designated = None

        # periodic=0.005：flush() 有 5 ms 的限速，上一個 flush 不到 5 ms 又 flush 的話這次不送，值要等 publisher 的
        # periodic 才出去（預設 0.1 s：11/01 在 Pi 上量到 heartbeat 送完 1–3 ms 後送的值晚 167–198 ms，改成 0.005 後
        # 7–19 ms）。heartbeat（10 Hz）、偏角（30 Hz）、指定格各自 flush，會撞在一起。periodic 到了也只送有變的值，
        # 流量不會變多
        self._hb_pub = self.inst.getIntegerTopic(HEARTBEAT_TOPIC).publish(ntcore.PubSubOptions(periodic=0.005))
        # keepDuplicates：ntcore 不送「跟上次送出去的一樣」的值，而且重連後還是拿斷線前送出去的比（重連時重送的那一筆不算，
        # 11/01 在筆電試的）。roboRIO 重開、這片沒重開時：斷線前送過 2、斷線時送 −1，重開後又判斷出 2 的話送不出去，
        # roboRIO 讀到 −1、不射 TEL。send_designated 自己會擋重複的
        self._led_pub = self.inst.getIntegerTopic(DESIGNATED_TOPIC).publish(
            ntcore.PubSubOptions(keepDuplicates=True, periodic=0.005))
        self._aim_pub = self.inst.getDoubleArrayTopic(AIM_TOPIC).publish(
            ntcore.PubSubOptions(sendAll=True, periodic=0.005))

        # NT4 的 server 預設每 100 ms 才把變更送給 client，periodic 調成 0.02。
        # /rio/phase、/rio/aim/target 也用 sendAll：只出現一個迴圈的階段（例如已經在射擊點時的 DRIVE）也收得到。
        fast_all = ntcore.PubSubOptions(sendAll=True, pollStorage=20, periodic=0.02)
        self._phase_sub = self.inst.getStringArrayTopic(PHASE_TOPIC).subscribe(
            ['FIRST', 'DISABLED', ''], fast_all)
        self._aimt_sub = self.inst.getIntegerTopic(AIM_TARGET_TOPIC).subscribe(-1, fast_all)
        self._pose_sub = self.inst.getDoubleArrayTopic(POSE_TOPIC).subscribe(
            [], ntcore.PubSubOptions(sendAll=True, pollStorage=50, periodic=0.02))

        self.send_designated(-1)  # 開機先送 −1：上一場或測試時的結果不能留著
        self.inst.startClient4(client_name)
        self.inst.setServer(server, port)

    def close(self):
        """停掉 client，並把每個 publisher、subscriber 關掉。NetworkTableInstance 刪掉再開新的時，新的會用到一樣的 handle
        編號：這些物件晚一點才被回收（self.clock 的 lambda 參照 self，要等 Python 的循環回收）的話，會把新 instance 上的
        關掉（電腦上的測試一個接一個開 NT server 時會偶發失敗）。"""
        self.resync.close()
        self.inst.stopClient()
        for h in (self._hb_pub, self._led_pub, self._aim_pub, self._phase_sub, self._aimt_sub, self._pose_sub):
            h.close()

    def connected(self):
        return self.inst.isConnected()

    def poll_resync(self, now):
        """定時呼叫（約 10 Hz，now = time.monotonic()）：重新對時。量完一次時回傳 ServerTimeResync.poll 的結果。"""
        return self.resync.poll(now, self.inst.getServerTimeOffset())

    def resync_status(self, now):
        """重新對時的狀態（ServerTimeResync.status；還沒對好時 None）。"""
        return self.resync.status(now)

    def send_heartbeat(self):
        """heartbeat 加一並送出（roboRIO 0.5 s 沒看到變化就當這片離線）。回傳送出的值。"""
        self.heartbeat += 1
        self._hb_pub.set(self.heartbeat)
        self.inst.flush()
        return self.heartbeat

    def send_designated(self, cell):
        """送指定格。不是 −1、0、1、2 的值一律當成 −1（判斷不出來就送 −1，不要猜）。

        跟上次送的一樣就不送，回傳 None；有送的話回傳送出的值。
        """
        try:
            cell = int(cell)
        except (TypeError, ValueError):
            cell = -1
        if cell not in DESIGNATED_VALUES:
            cell = -1
        if cell == self.designated:
            return None
        self._led_pub.set(cell)
        self.inst.flush()
        self.designated = cell
        return cell

    def send_aim(self, target, yaw_rad, age_sec):
        """送一筆相機偏角。age_sec = 現在的 ROS 時間 − 影像的時間戳（秒）。

        還沒跟 roboRIO 對好時、目標編號不在 0–11 時不送，回傳 False。
        """
        if not 0 <= target < NUM_TARGETS:
            return False
        t = self.clock.server_time_of_age(age_sec)
        if t is None:
            return False
        self._aim_pub.set([float(target), float(yaw_rad), t])
        self.inst.flush()
        return True

    def read_poses(self):
        """上次呼叫之後收到的每一筆 /rio/pose，照收到的順序：[(x, y, θ, t_server), …]；長度不對的丟掉。"""
        return [tuple(v.value[:4]) for v in self._pose_sub.readQueue() if len(v.value) >= 4]

    def read_phases(self):
        """上次呼叫之後收到的每一筆 /rio/phase（[半場, 階段, 目標名稱]）。"""
        return [list(v.value) for v in self._phase_sub.readQueue()]

    def read_aim_targets(self):
        """上次呼叫之後收到的每一筆 /rio/aim/target。"""
        return [int(v.value) for v in self._aimt_sub.readQueue()]
