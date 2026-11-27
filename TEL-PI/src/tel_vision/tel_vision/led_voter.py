"""LED 指定格的投票（DesignatedCellVoter）和每一場的狀態（純 Python，電腦上也能測）。

DesignatedCellVoter（計畫書「LED 指定格」）：最近 6 幀至少 4 幀是同一格才算數，不然沿用上次的結果。
「幀」只算看得到三個燈環、有位姿、沒在快轉的幀（led_rings 判斷過的）。每一幀是下面三種之一：
  0、1、2      投給這一格
  None         棄權：最亮的太暗（PWM 拍到暗的瞬間、燈沒亮）或不到第二亮的 2 倍。佔一個位子但不投給任何一格，
               偶爾出現的雜訊票湊不滿 4 票。LED 常用 PWM 驅動，曝光很短時有些幀會拍到暗的瞬間，所以不能只看一幀
  OFF_CENTER   紅光離燈環中心太遠：ROI 對不準（相機角度沒量準、位姿不準）。至少 4 幀是這個 → 改回 None（−1）。
               相機偏 6–7.5° 時，起始框那幾幀亮的燈剛好落在隔壁格的 ROI 中間、會投錯格（led_rings）；開近一點就
               變成這種，靠這條把錯的結果收回來，不要猜

LedMatchState 照 vision_bridge 的約定（vision_bridge.py 開頭、HANDOFF「這片 Pi 上的 ROS topic」）：
  - /tel/match_id 變了（每場開始）→ 投票重來，馬上送 −1
  - DRIVE、IDLE、AIM、SHOOT 時判斷（IDLE 是指令交接的空檔，不代表比賽結束）
  - 開車途中結果可以改（越近看得越準）。roboRIO 到射擊點（AIM）後等 LED 判斷（最多 designatedWaitSec），判斷出來就
    讀一次固定下來：所以到過 AIM、而且有結果了就固定，不再處理影像；到 AIM 還沒有結果就繼續投票
  - 判斷不出來就是 −1，不要猜
"""

from collections import Counter, deque

CELLS = (0, 1, 2)
OFF_CENTER = 'off_center'  # 跟 led_rings 的狀態名稱一樣
JUDGE_PHASES = ('DRIVE', 'IDLE', 'AIM', 'SHOOT')
SHOOTING_PHASES = ('AIM', 'SHOOT')


class DesignatedCellVoter:
    """最近 window 幀至少 need 幀是同一格才算數；至少 need 幀是 OFF_CENTER 就改回 None；
    不然沿用上次的結果（一開始是 None = 判斷不出來）。"""

    def __init__(self, window=6, need=4):
        if not window / 2 < need <= window:
            raise ValueError(f'need 要超過 window 的一半、不超過 window（window={window}, need={need}）')
        self.need = need
        self._recent = deque(maxlen=window)
        self.result = None

    def reset(self):
        self._recent.clear()
        self.result = None

    def add(self, vote):
        """加一幀：0、1、2、OFF_CENTER 或 None（棄權；其他值也當棄權）。回傳目前的結果（0、1、2 或 None）。"""
        if vote in CELLS:
            vote = int(vote)
        elif vote != OFF_CENTER:
            vote = None
        self._recent.append(vote)
        counts = Counter(v for v in self._recent if v is not None)
        if counts:
            top, n = counts.most_common(1)[0]
            if n >= self.need:
                self.result = None if top == OFF_CENTER else top
        return self.result

    def recent(self):
        """最近幾幀（舊到新）。"""
        return list(self._recent)


class LedMatchState:
    """一場裡 LED 判斷的狀態：要不要處理影像、什麼時候固定、每場重來。"""

    def __init__(self, window=6, need=4):
        self.voter = DesignatedCellVoter(window, need)
        self.match_id = None
        self.phase = None
        self.reached_aim = False  # 這一場到過射擊點（AIM 或 SHOOT）
        self.frozen = False       # 固定了：不再處理影像，結果不會再變

    @property
    def designated(self):
        """要送的值：0、1、2；判斷不出來是 −1。"""
        return -1 if self.voter.result is None else self.voter.result

    @property
    def judging(self):
        """現在要不要處理影像。"""
        return self.phase in JUDGE_PHASES and not self.frozen

    def on_match_id(self, match_id):
        """收到 /tel/match_id。回傳 True = 換了一場（或剛啟動）：投票已經重來，呼叫的人要馬上送 −1。"""
        if match_id == self.match_id:
            return False
        self.match_id = match_id
        self.voter.reset()
        self.reached_aim = False
        self.frozen = False
        return True

    def on_phase(self, phase):
        """收到 /tel/phase。"""
        self.phase = phase
        if phase in SHOOTING_PHASES:
            self.reached_aim = True
        self._update_frozen()

    def add(self, vote):
        """加一幀判斷過的結果（FrameResult.ballot）；不在判斷的時候不加。回傳要送的值（−1、0、1、2）。"""
        if self.judging:
            self.voter.add(vote)
            self._update_frozen()
        return self.designated

    def _update_frozen(self):
        if self.reached_aim and self.voter.result is not None:
            self.frozen = True
