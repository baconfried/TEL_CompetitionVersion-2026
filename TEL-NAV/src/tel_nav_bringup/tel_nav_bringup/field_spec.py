"""場地尺寸：地圖產生器（field_map.py）、合成掃描（scan_sim.py）都讀這裡。改了之後重新產生地圖：

    python -m tel_nav_bringup.field_map        （電腦在 TEL-NAV/src/tel_nav_bringup 底下；Pi 上 ros2 run tel_nav_bringup make_field_map）

座標系跟 roboRIO 一樣：原點在作業區「靠操作區、右手邊」的角落，+x 朝九宮格板，+y 朝左（操作手面向九宮格板時的
左邊），單位 m。

前半段跟 TEL-RIO 的 FieldConstants.java 一樣（test_field_map.py 會比對，改一邊就同步改另一邊）。後半段只有地圖
用得到：LiDAR 掃描平面那個高度看得到的輪廓（計畫書「定位」：牆腳、結構底座）。標 ★ 的是範例值，到駁二現場要實量，
量好改這裡、重新產生地圖；全部列在 TEL-NAV/HANDOFF.md 的「待確認」。

不要把紅線畫成牆：AMCL 會以為那裡有東西。Nav2 不能越過紅線要另外做（第 4 部分）。
"""

# ---------------- 跟 FieldConstants.java 一樣 ----------------
WORK_AREA_DEPTH = 5.0  # workAreaDepth：作業區深度（x），紅線在 x = 5
WORK_AREA_WIDTH = 4.0  # workAreaWidth：作業區寬度（y）
BOARD_DISTANCE = 2.50  # boardX = redLineX + 2.50：九宮格板底邊離紅線 ★
BOARD_TILT_DEG = 85.0  # boardTiltDeg：九宮格板往後仰，跟地面的夾角 ★
FIELD_CENTER_Y = WORK_AREA_WIDTH / 2.0  # fieldCenterY
# rightStartPose、leftStartPose：起始框裡的車中心（x, y, θ）★。AMCL 開機時的初始位姿用右邊那個（config/amcl.yaml），
# 開賽時 roboRIO 會送 /rio/initial_pose 蓋掉
START_POSES = {
    'right': (0.30, 0.30, 0.0),
    'left': (0.30, WORK_AREA_WIDTH - 0.30, 0.0),
}

# ---------------- 只有地圖用的 ----------------
RESOLUTION = 0.02  # m／格。AMCL 的精度跟這個有關；Nav2 的 global costmap 會跟著用這個解析度（第 4 部分）
MARGIN = 0.5  # 地圖四周多留的空間（m）

# 掃描平面離地多高 ★：要跟 config/lidar_mount.yaml 的 z 一樣（測試會比對）。只用來算九宮格板（往後仰）在這個
# 高度的位置，差 1 cm 高度只差 0.1 cm
SCAN_HEIGHT = 0.03

WALL_THICKNESS = 0.02  # 木板厚度 ★：只往牆外畫，不影響 AMCL（看的是牆的內面）

# 左右兩側 50 cm 高的木板牆，從 x 多少到多少 ★：先當作從操作區那一側到紅線。到現場看有沒有延伸到九宮格板、
# 中間有沒有缺口（缺口要另外切開，現在不支援就用 EXTRA_BOXES 畫有牆的那幾段）
SIDE_WALL_X = (0.0, WORK_AREA_DEPTH)

# 靠操作區那一側（x = 0）的隔板和門板 ★：True = 整面都有。門打開、或隔板之間有縫，LiDAR 會看到外面，在
# OPERATOR_WALL_GAPS 填缺口的 y 範圍，例如 [(1.6, 2.4)]
OPERATOR_WALL = True
OPERATOR_WALL_GAPS = []

# 九宮格板（計畫書「場地與目標」：寬 310 cm × 高 340 cm）。BOARD_DEPTH ★：板子（或它的底座）在掃描高度的厚度，
# 只往後畫。九宮格板是黑色，C1 只測得到 6 m 內
BOARD_WIDTH = 3.10
BOARD_DEPTH = 0.05

# Truss 柱在掃描高度的外框 (x0, y0, x1, y1) ★：位置、大小都還不知道，先假設九宮格板左右兩邊各一根 10 cm 方柱、
# 跟板子留 10 cm。到現場量，沒有就改成空的 []
_BOARD_FACE_X = WORK_AREA_DEPTH + BOARD_DISTANCE
TRUSS_POSTS = [
    (_BOARD_FACE_X, FIELD_CENTER_Y - BOARD_WIDTH / 2 - 0.20, _BOARD_FACE_X + 0.10, FIELD_CENTER_Y - BOARD_WIDTH / 2 - 0.10),
    (_BOARD_FACE_X, FIELD_CENTER_Y + BOARD_WIDTH / 2 + 0.10, _BOARD_FACE_X + 0.10, FIELD_CENTER_Y + BOARD_WIDTH / 2 + 0.20),
]

# 到現場看到的其他固定的東西（x0, y0, x1, y1），例如門板的底座、計分台的腳。對手、球不要畫（會動）
EXTRA_BOXES = []
