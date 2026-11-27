"""比賽階段（/rio/phase）和「每場開始」的判斷（純 Python，電腦上也能測）。

判斷跟 TEL-PI 的 tel_vision_bridge/match_state.py 一樣（從那裡抄來，只改了這段說明）。

/rio/phase 是 string[3]：半場（FIRST／SECOND）、階段、目前目標名稱（ShotTarget，例如 CENTER_TOP；沒有時是空字串）。
roboRIO 的階段：

  DISABLED  Driver Station disable
  IDLE      enable 了但這個迴圈沒有指令回報；指令交接的空檔也會短暫出現，不代表比賽結束
  DRIVE     開往射擊點（Nav2 只在這時送指令：roboRIO 只在這時送目標點，離開前會取消）
  AIM       到點、轉車瞄準（AMCL 這時 10 Hz request_nomotion_update）
  SHOOT     鎖死放球（同上）
  DONE      射完

每場開始：開機後、DISABLED 或 DONE 之後、或換了半場之後，第一次出現 DRIVE（開機時已經在 AIM／SHOOT，例如比賽中
Pi 重開，也算）。nav_bridge 每場開始把 /tel/match_id 加一，對手追蹤（第 5 部分）拿來重設追蹤。
"""

PHASES = ('DISABLED', 'IDLE', 'DRIVE', 'AIM', 'SHOOT', 'DONE')
_START_PHASES = ('DRIVE', 'AIM', 'SHOOT')
_END_PHASES = ('DISABLED', 'DONE')


class MatchTracker:
    """看 /rio/phase 的每一筆，記下目前的半場、階段、目標，判斷每場開始。"""

    def __init__(self):
        self.half = None
        self.phase = None
        self.target = ''
        self.match_id = 0  # 每場開始加一；0 = 開機後還沒開始過
        self.in_match = False

    def update(self, value):
        """收到一筆 /rio/phase（string[3]）。回傳 True = 這一筆是新的一場開始。

        格式不對（少於兩個元素）的忽略。不認得的階段名稱照樣記下來，但不影響比賽中與否。
        """
        if value is None or len(value) < 2:
            return False
        half, phase = str(value[0]), str(value[1])
        target = str(value[2]) if len(value) > 2 else ''
        if self.half is not None and half != self.half:
            self.in_match = False  # 換半場就是新的一場
        self.half, self.phase, self.target = half, phase, target
        if phase in _END_PHASES:
            self.in_match = False
        elif phase in _START_PHASES and not self.in_match:
            self.in_match = True
            self.match_id += 1
            return True
        return False
