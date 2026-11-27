"""Nav2（第 4 部分）用到的車子、roboRIO 的常數：config/nav2.yaml、keepout_mask.py、nav2_test_rio.py 都照這裡。

前半段照抄 TEL-RIO 的 Java（後面註明出處；test_nav2_config.py 會比對，改一邊就同步改另一邊）。後半段是只有這片 Pi
用的，標 ★ 的是範例值，量好、決定好再改（全部列在 TEL-NAV/HANDOFF.md 的「待確認」）。

config/nav2.yaml 不會自己讀這個檔（yaml 不能 import）：footprint、inflation_radius 等是照這裡算好填進去的，
test_nav2_config.py 檢查兩邊一致。
"""

import math

from . import field_spec

# ---------------- 跟 TEL-RIO 一樣 ----------------
# DriveConstants.halfFrameLength／halfFrameWidth：車框（含保險桿）外緣的一半長／寬 ★（車體尺寸還沒定，TEL-RIO 也是 ★）
HALF_FRAME_LENGTH = 0.25
HALF_FRAME_WIDTH = 0.25
# OpponentGuard：對手中心周圍「半對角線 35 cm＋邊界 20 cm」，再加上我方車體外框的半對角線
OPPONENT_HALF_DIAGONAL = 0.35  # opponentHalfDiagonalMeters
OPPONENT_MARGIN = 0.20  # marginMeters ★（計畫書：15–25 cm）
# FieldConstants
RED_LINE_X = field_spec.WORK_AREA_DEPTH  # redLineX = workAreaDepth：越過會被判黃牌
SHOOTING_SETBACK = 0.45  # shootingSetback：射擊點的車中心在紅線後 45 cm
COLUMN_SPACING = 0.90  # columnSpacing：三欄中心相距 ★
BACKUP_SETBACK = 0.8  # backupSetbackMeters：備用射擊點再往後 ★
BACKUP_OUTWARD = 0.6  # backupOutwardMeters：備用射擊點再往外側 ★
# AutoConstants
NAV_GOAL_SETBACK = 0.2  # navGoalSetbackMeters：送給 Nav2 的目標點在射擊點後方 0.2 m
HANDOVER_DISTANCE = 0.3  # handoverDistanceMeters：離射擊點 0.3 m 內（或 Nav2 回報到達）roboRIO 接手
NAV_COMMAND_TIMEOUT = 0.2  # navCommandTimeoutSec：超過這麼久沒有新的 cmd_vel 就停車、改走直線
NAV_FIRST_COMMAND_TIMEOUT = 0.5  # navFirstCommandTimeoutSec：送出目標後等第一個速度指令最多這麼久 ★
NAV_MAX_LINEAR_SPEED = 3.0  # navMaxLinearSpeed：roboRIO 執行 Nav2 指令時的速度上限 ★
NAV_MAX_ANGULAR_SPEED = 3.0  # navMaxAngularSpeed

# ---------------- 算出來的 ----------------
# OpponentGuard.ourHalfDiagonalMeters = hypot(halfFrameLength, halfFrameWidth)
OUR_HALF_DIAGONAL = math.hypot(HALF_FRAME_LENGTH, HALF_FRAME_WIDTH)
# OpponentGuard.safeCenterDistance()：兩台車中心至少要保持的距離（0.904 m）
SAFE_CENTER_DISTANCE = OPPONENT_HALF_DIAGONAL + OPPONENT_MARGIN + OUR_HALF_DIAGONAL
# costmap 的膨脹半徑（車中心離障礙物的點多遠以外就沒有代價）＝ safeCenterDistance − 對手的半對角線 ＝ 邊界＋我方半對角線
# （0.554 m）。OpponentGuard 把對手當成半徑 0.35 m 的圓，costmap 看到的是對手表面的點（離對手中心 0.25–0.35 m），
# 所以從表面的點再往外 0.554 m，中心距離就是 0.80–0.90 m，跟 safeCenterDistance 一致。牆、球也用同一個半徑
INFLATION_RADIUS = SAFE_CENTER_DISTANCE - OPPONENT_HALF_DIAGONAL
# Nav2 的 footprint（車身座標，逆時針）：config/nav2.yaml 的兩個 costmap
FOOTPRINT = [(HALF_FRAME_LENGTH, HALF_FRAME_WIDTH), (-HALF_FRAME_LENGTH, HALF_FRAME_WIDTH),
             (-HALF_FRAME_LENGTH, -HALF_FRAME_WIDTH), (HALF_FRAME_LENGTH, -HALF_FRAME_WIDTH)]

# ---------------- 只有這片 Pi 用的 ----------------
# 紅線的 keepout（keepout_mask.py → maps/keepout.pgm）：車中心不能超過 KEEPOUT_X。Nav2 的 costmap filter 不會被膨脹，
# MPPI 也只在車中心靠近障礙物時才檢查整個 footprint，所以遮罩要先往回退「車子任何角度最凸出的距離（半對角線）＋邊界」，
# 車頭朝哪都不會壓到紅線。KEEPOUT_MARGIN ★：AMCL 誤差、MPPI 衝過頭的餘裕（射擊點 4.55 離 keepout 只有 4.6 cm，
# 加大邊界要先確認不會蓋到射擊點：test_keepout_mask.py 會檢查）
KEEPOUT_MARGIN = 0.05
KEEPOUT_X = RED_LINE_X - OUR_HALF_DIAGONAL - KEEPOUT_MARGIN


def shooting_points():
    """FieldConstants 的射擊點（x, y, θ）：上半場中間、下半場左右欄、左右備用點（給測試、nav2_test_rio 用）。"""
    x = RED_LINE_X - SHOOTING_SETBACK
    cy = field_spec.FIELD_CENTER_Y
    pts = {'center': (x, cy, 0.0)}
    for name, side in (('left', 1.0), ('right', -1.0)):
        pts[name] = (x, cy + side * COLUMN_SPACING, 0.0)
        pts[name + '_backup'] = (x - BACKUP_SETBACK, cy + side * (COLUMN_SPACING + BACKUP_OUTWARD), 0.0)
    return pts


def nav_goal(point):
    """roboRIO 送給 Nav2 的目標點：射擊點後方 NAV_GOAL_SETBACK（沿車頭的反方向；射擊點的車頭都朝 +x）。"""
    x, y, th = point
    return (x - NAV_GOAL_SETBACK * math.cos(th), y - NAV_GOAL_SETBACK * math.sin(th), th)
