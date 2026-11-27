"""NT server 時間換算（純 Python，不依賴 rclpy、ntcore，電腦上也能測）。

ROS 的時間戳是系統時鐘，ntcore 是另一個時鐘（ntcore._now()，µs），不能直接相加。先在 ROS 時鐘裡算
「資料多舊」，再換成 NT server 時間（roboRIO 的 FPGA 時間，秒）：

    NT server 現在 = (ntcore._now() + inst.getServerTimeOffset()) / 1e6
    送出的擷取時間 = NT server 現在 − age         age = 現在的 ROS 時間 − 訊息的 header.stamp
    收到的資料多舊 = NT server 現在 − 陣列裡的時間  ROS 時間戳 = 現在的 ROS 時間 − 這個值

getServerTimeOffset() 在還沒跟 roboRIO 同步時是 None：這時每個函式都回傳 None，呼叫的人就不要送。

pyntcore 只在連上時算一次時差、之後不重算，兩邊時鐘的漂移不會被修正（2026/10/31 實測筆電和視覺 Pi 差約 42 ppm，
8 分鐘就差 20 ms）。ServerTimeResync 定期另開一個短暫的 NT client 重新量時差，NtClock 用修正後的。

視覺 Pi（TEL-PI 的 tel_vision_bridge）和定位避障 Pi（TEL-NAV 的 tel_nav_bridge）各有一份 nt_time.py，
內容一樣：改一邊就同步改另一邊。
"""

import statistics


def server_now(local_us, offset_us):
    """NT server 現在的時間（秒）。local_us = ntcore._now()；offset_us = getServerTimeOffset()。"""
    if offset_us is None:
        return None
    return (local_us + offset_us) / 1e6


def server_time_of_age(local_us, offset_us, age_sec):
    """「age_sec 秒前」的 NT server 時間（秒），也就是要送給 roboRIO 的擷取時間。"""
    now = server_now(local_us, offset_us)
    return None if now is None else now - age_sec


def age_of_server_time(local_us, offset_us, t_server):
    """NT server 時間 t_server（roboRIO 送來的時間）的資料現在多舊（秒）。"""
    now = server_now(local_us, offset_us)
    return None if now is None else now - t_server


class NtClock:
    """一個 NetworkTableInstance 的時間換算：每次換算都在同一刻讀 ntcore._now() 和 offset。

    get_offset_us、now_us 是函式（inst.getServerTimeOffset、ntcore._now），測試時可以換成假的。
    """

    def __init__(self, get_offset_us, now_us):
        self._get_offset_us = get_offset_us
        self._now_us = now_us

    def synced(self):
        """跟 NT server 對好時了沒（還沒的話不要送帶時間的資料）。"""
        return self._get_offset_us() is not None

    def server_now(self):
        return server_now(self._now_us(), self._get_offset_us())

    def server_time_of_age(self, age_sec):
        return server_time_of_age(self._now_us(), self._get_offset_us(), age_sec)

    def age_of_server_time(self, t_server):
        return age_of_server_time(self._now_us(), self._get_offset_us(), t_server)

    def server_minus(self, other_now_sec):
        """NT server 時間 − 另一個時鐘（秒），例如 /tel/server_time_offset 的「NT server 時間 − ROS 時間」。

        other_now_sec 要在呼叫前一刻讀。
        """
        now = self.server_now()
        return None if now is None else now - other_now_sec


class ServerTimeResync:
    """定期重新跟 NT server 對時，主 client 不用斷線。

    每 period_sec 秒用 open_client() 開一個短暫的 NT client（要有 offset_us()、close()；用 ntcore 的在各自的 bridge
    裡，測試時換成假的），對好時後等 settle_sec 秒讀它的時差（µs）＝一次量測，然後關掉。
    防呆：要用的時差 = 最近 window 次量測的中位數（不到 window 次不修正）；跟中位數差超過 max_jump_us 的量測不採用
    （兩邊的時鐘不會一下跳這麼多，多半是那次 ping 特別慢），除非連續 window 次都一樣（互相差 max_jump_us／4 以內）。
    小步：現在用的時差每秒最多往目標移 max_slew_us（1 ms/s），NT server 時間不會往回跳。
    主 client 的時差變了（剛連上、重連；None = 斷線）就從頭來：用主 client 新算的，再開始量。
    """

    def __init__(self, open_client, period_sec=30.0, settle_sec=1.0, timeout_sec=5.0, window=3,
                 max_jump_us=20_000, max_slew_us=1_000):
        self._open_client = open_client
        self.period_sec = period_sec
        self.settle_sec = settle_sec
        self.timeout_sec = timeout_sec
        self.window = window
        self.max_jump_us = max_jump_us
        self.max_slew_us = max_slew_us
        self._client = None
        self._base = None
        self._reset(None, 0.0)

    def _reset(self, base, now):
        self._base = base  # 主 client 的時差（µs）
        self._since = now  # 主 client 這次對時的時間（第一次 poll 看到的）
        self._current = None if base is None else float(base)  # 現在用的時差
        self._target = None
        self._slewed_at = now
        self._samples, self._rejects = [], []
        self._next = now  # 連上後馬上量第一次
        self._last_sample_at = None
        self.samples = self.rejected = self.failed = 0

    def offset_us(self, base):
        """主 client 的時差 base（µs；None = 還沒對好時）換成要用的時差。"""
        if base is None:
            return None
        return self._current if base == self._base else base

    def poll(self, now, base):
        """定時呼叫（約 10 Hz）。now：time.monotonic()；base：主 client 現在的時差。
        量完一次時回傳 {'ok': 有沒有採用, 'step_us': 量到的 − 那時用的（µs）, 'reason': 沒採用的原因}，其他時候 None。"""
        if base != self._base:
            self._reset(base, now)
        if base is None:
            self.close()
            return None
        if self._target is not None:  # 小步往目標移
            step = self.max_slew_us * max(0.0, now - self._slewed_at)
            self._current += max(-step, min(step, self._target - self._current))
        self._slewed_at = now
        if self._client is None:
            if now >= self._next:
                self._client = self._open_client()
                self._opened_at, self._synced_at = now, None
            return None
        if self._synced_at is None and self._client.offset_us() is not None:
            self._synced_at = now
        if self._synced_at is not None and now - self._synced_at >= self.settle_sec:
            fresh = self._client.offset_us()
        elif now - self._opened_at >= self.timeout_sec:
            fresh = None  # 對不好時（連不上）：下次再試
        else:
            return None
        self.close()
        self._next = now + self.period_sec
        return self._add(fresh, now)

    def _add(self, fresh, now):
        if fresh is None:
            self.failed += 1
            return {'ok': False, 'step_us': None, 'reason': 'timeout'}
        step = fresh - self._current
        if len(self._samples) >= self.window and abs(fresh - statistics.median(self._samples)) > self.max_jump_us:
            self.rejected += 1
            self._rejects = (self._rejects + [fresh])[-self.window:]
            if len(self._rejects) < self.window or max(self._rejects) - min(self._rejects) > self.max_jump_us / 4:
                return {'ok': False, 'step_us': step, 'reason': 'jump'}
            self._samples, self._rejects = self._rejects, []  # 連續幾次都一樣：是真的變了
        else:
            self._rejects = []
            self._samples = (self._samples + [fresh])[-self.window:]
        self.samples += 1
        self._last_sample_at = now
        if len(self._samples) >= self.window:
            self._target = statistics.median(self._samples)
        return {'ok': True, 'step_us': step, 'reason': None}

    def status(self, now):
        """給 bridge 發布、賽前檢查看的（主 client 還沒對好時 None）：correction_ms（累積修正 = 現在用的 − 主 client 的）、
        since_s（主 client 對時後幾秒）、ppm（since_s ≥ 120 s 才算：兩邊時鐘本身漂的速度）、last_sample_s（上次量到幾秒前，
        還沒量到 None）、samples、rejected、failed、period_s。"""
        if self._base is None:
            return None
        since = now - self._since
        correction = self._current - self._base
        return {'correction_ms': round(correction / 1000.0, 3), 'since_s': round(since, 1),
                'ppm': round(correction / since, 2) if since >= 120.0 else None,
                'last_sample_s': None if self._last_sample_at is None else round(now - self._last_sample_at, 1),
                'samples': self.samples, 'rejected': self.rejected, 'failed': self.failed,
                'period_s': self.period_sec}

    def close(self):
        if self._client is not None:
            self._client.close()
            self._client = None
