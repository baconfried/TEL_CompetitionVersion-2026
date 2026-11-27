"""對手偵測與追蹤（第 5 部分）的參數：detection.py、tracker.py、opponent_tracker 節點、sim.py 都照這裡。

標 ★ 的是範例值（沒有實測、TEL-RIO 也沒有），量好、決定好再改（全部列在 TEL-NAV/HANDOFF.md 的「待確認」）。
Pi 上是 colcon --symlink-install：改了這個檔、重新啟動 tel-nav.service 就生效，不用重新編譯。opponent_tracker 節點也可以
用同名的小寫 ROS 參數蓋掉一部分（見 opponent_tracker.py 開頭），練習時調參數比較方便。

計畫書（TEL-PI/plan.md「對手偵測與避障」）的流程：扣掉地圖上 10 cm 內的點 → 分群、0.6 m 內合併 → 去掉小群（球）→
中心沿視線往後推 → α-β 濾波（量測雜訊 0.07 m、加速度 3 m/s²）→ 1 s 直線擬合判斷在不在動（0.35／0.18 m/s 遲滯）。
"""

import math

from tel_nav_bringup import map_points, nav_spec

# ---------------- 扣點 ----------------
# 離地圖上的東西（牆、九宮格板、柱子）這麼近的點當成地圖（計畫書 10 cm；跟 scan_obstacles 用同一個值）
MAP_MARGIN = map_points.DEFAULT_MARGIN
# 車框外這麼近的點當成車子自己（線、保險桿、模組的雜訊；跟 scan_obstacles 一樣，★ 見 map_points.SELF_MARGIN）
SELF_MARGIN = map_points.SELF_MARGIN
# ★ 一群點如果全部都在地圖上的東西（牆、板子、柱子）這麼近以內（m），當成地圖（不是對手、也不是球）：車子邊開邊轉、
# AMCL 有幾 cm 的誤差時，牆的點會偏出 MAP_MARGIN 外，連成一長條被當成一面車身（11/11 Pi 上 opponents_test.sh 看到
# 一次，在場地角落、約 2.4 s）。真的對手就算貼著牆，朝向我們的那一面也會伸出牆 0.4 m 以上
WALL_BAND = 0.20
# 只看這個範圍裡的點 (x0, y0, x1, y1)（map 座標）：作業區 5 × 4 m，紅線（x = 5）外多留 ★ 0.10 m（對手的保險桿可能
# 稍微超過紅線）。牆外（從門、縫看出去的人）、九宮格板前面的球不算
ROI = (0.0, 0.0, nav_spec.RED_LINE_X + 0.10, 4.0)

# ---------------- 分群 ----------------
# 掃描順序上相鄰的兩點距離 ≤ 這個就是同一段（同一個表面）。C1 0.5° 一格，5 m 外兩點相距 4.4 cm
SEGMENT_LINK = 0.10
# ★ 中間只隔著死角（車子自己的模組擋住的格子）時，相鄰兩點 ≤ 這個也算同一段（m）：對手在模組後面時車身被
# 死角切成好幾小段，每段都不到 BIG_PART，會被當成「不確定」一直不送（11/11 模擬）
BRIDGE_LINK = 0.40
# 段跟段（最近的兩點）距離 ≤ 這個就合併成一台（計畫書 0.6 m：對手的輪子、保險桿會分成好幾段）
MERGE_DISTANCE = 0.60
# ★ 小段（< BIG_PART，例如球）要併進有大段的群（對手的車身），最近的兩點要 ≤ 這個（m）。不然對手旁邊 0.6 m 內的球
# 會被併進來，「最近的那一面」被拉到球那裡，中心差 30–50 cm（11/11 模擬看到的）。對手凸出車身的輪子、零件通常貼著車身
ATTACH_DISTANCE = 0.15
# ★ 合併後最遠的兩點不能超過這個（不然不合併）：對手 0.5 × 0.5 m 的對角線 0.71 m＋雜訊。避免球、對手一串連在一起，
# 兩台靠很近的對手也不會變成一台
MAX_DIAMETER = 0.90
# ★ 都是小段（沒有一段 ≥ BIG_PART）的群，合併後最遠的兩點 ≥ 這個、而且至少 MIN_POINTS 點才算「不確定」（可能是只看得到
# 輪子的對手）；比較小的是球（球 ★ 約 7 cm，見 HANDOFF「待確認」）
MIN_DIAMETER = 0.25
MIN_POINTS = 3
# ★ 合併前最長的一段 ≥ 這個（m）就確定是對手（保險桿、車身的一面；一邊在死角裡只露出一部分也算）。都是小段的
# （兩三顆球、或只看得到輪子的對手）
# 分不出來，當成「不確定」：要看到它在動（直線擬合 > MOVING_ON）才送出去，之後停下來也照樣送。球不會自己動，所以
# 兩顆球相距 0.25–0.6 m 不會變成假目標（11/11 模擬：不分的話 20 次裡 9 次有假目標）；代價是只看得到輪子的對手停著
# 的時候不送（Nav2 的 costmap 照樣會繞開它）。輪子在掃描高度的剖面約 9 × 4 cm、球約 7 cm，量好實際的對手再調
BIG_PART = 0.15

# ---------------- 估中心 ----------------
# ★ 對手的半寬（m）。LiDAR 只看得到朝向我們的那一面（或兩面），中心在「最近的那一面再往後」：
#   往後推 = 看到的橫向寬度的一半，限制在 [半寬, 半對角線]（正方形不管轉幾度都剛好；比計畫書的「點的重心往後推半個
#   車寬」準：合成掃描 0.5 m 方形中位數 3.7 → 1.7 cm、只看得到四個輪子 18 → 3 cm，見 detection.estimate_center）
OPPONENT_HALF_WIDTH = 0.25
OPPONENT_HALF_DIAGONAL = nav_spec.OPPONENT_HALF_DIAGONAL  # 0.35，跟 TEL-RIO OpponentGuard 一樣
# 「最近的那一面」用沿視線的深度的第幾百分位（不用最小值：雜訊會讓最小值偏近）
NEAR_PERCENTILE = 5.0
# 估出來的中心離 ROI 的牆（x = 0、y = 0、y = 4）至少這麼遠（m）：被牆擋住的那一邊推到牆外的話拉回來
CENTER_WALL_MARGIN = 0.20

# ---------------- 追蹤（α-β） ----------------
SIGMA_MEAS = 0.07   # 量測雜訊 σ（m），計畫書；實測靜止的對手中心座標的標準差後再改
SIGMA_ACCEL = 3.0   # 對手加速度 σ（m/s²），計畫書
# ★ 預測位置跟偵測差這麼多以內才算同一台（m）：3 m/s × 0.1 s＋量測雜訊，留很多餘裕。看不到的時候每秒再加
# GATE_GROWTH（對手在死角裡繼續開、加速，出來時離預測很遠也要認得是同一台，不然舊的變成假目標）
GATE = 0.8
GATE_GROWTH = 2.0
# ★ 已經確定是對手（看過 CONFIRM_HITS 圈大段）的，「不確定」的偵測要離預測這麼近才用（m）：對手大半在死角裡、只露出
# 一小塊時，那一小塊常跟旁邊的球合併，中心差 50–80 cm（11/11 模擬）
AMBIGUOUS_GATE = 0.3
# 在動的對手再加上 速度 × 這個（s）：只看得到輪子的對手開起來時，偵測常常是「不確定」的，α-β 的預測又落後，30 cm 會跟丟
# （11/11 Pi 上的 opponents_test.sh：B 開 1.2 m/s 時跟丟、3.8 s 後才重新送出）
AMBIGUOUS_GATE_SPEED = 0.3
# ★ 新的偵測連續看到幾圈才送出去（擋掉偶爾一圈的假目標；代價是新出現的對手晚 0.2 s）
CONFIRM_HITS = 3
# 還沒確認的，這麼久沒看到就丟掉（s）
TENTATIVE_LOST_SEC = 0.3
# ★ 確認過的對手看不到時，用預測位置繼續送多久（s）。三種（detection.view_through）：
#   - 那個方向看得穿（光束打到比它更遠的地方 = 它真的不在那裡了）：LOST_VISIBLE_SEC 就刪掉
#   - 被擋住（光束在它前面就打到東西）：LOST_OCCLUDED_SEC（對手通常還在那裡，寧可多留一下）
#   - 死角（那個方向的光束都被車子自己的模組、線擋住或量不到）：LOST_BLIND_SEC。LiDAR 在車子中間時，四個模組在
#     掃描裡各擋住約 15–20°（合成掃描的模組 8 × 8 cm 在 ±0.19 m），對手停在死角裡就一直看不到
LOST_VISIBLE_SEC = 0.3
LOST_OCCLUDED_SEC = 2.0
LOST_BLIND_SEC = 5.0
# 判斷「看得穿」：預測的對手中心左右 SEE_THROUGH_HALF_WIDTH 內的光束，八成量到比中心遠 SEE_THROUGH_MARGIN 以上（m）
SEE_THROUGH_MARGIN = 0.35
SEE_THROUGH_HALF_WIDTH = 0.10
# ★ 新的對手確認時，已經這麼久沒看到的舊的就刪掉（s）：對手躲進死角、從別的地方出來時，舊的位置不會留下來變成
# 鬼影（11/11 模擬：假目標有一半是這種）。代價：兩台對手、其中一台被擋住時剛好有新的出現，被擋住的會先被刪掉
REPLACE_MISSING_SEC = 0.5
# 最多送幾台（離我們近的優先）：下半場場地上 ★ 只有一台對手，多的大多是假目標
MAX_OPPONENTS = 4

# ---------------- 在不在動 ----------------
MOVING_WINDOW = 1.0      # 直線擬合用最近幾秒的量測（s），計畫書
MOVING_ON = 0.35         # 擬合的速度超過這個 → 在動（m/s），計畫書
MOVING_OFF = 0.18        # 在動時降到這個以下 → 停了（m/s），計畫書
# 視窗裡的量測至少要跨這麼久才判斷（s）；不夠時維持原本的判斷（新的對手先當作沒在動）。不能太短：0.6 s（7 點）時
# 擬合的速度雜訊每軸約 0.13 m/s，每次有約 3% 超過 0.35（11/11 模擬：停著被當成在動 3／40 次）；0.9 s 時約 0.07 m/s
MIN_FIT_SPAN = 0.9
MIN_FIT_POINTS = 5

# ---------------- 時間 ----------------
# C1 一圈的時間（s）：/scan_filtered 的 scan_time 不合理時用這個
NOMINAL_SCAN_PERIOD = 0.1


def alpha_beta_gains(dt, sigma_meas=SIGMA_MEAS, sigma_accel=SIGMA_ACCEL):
    """等速模型的穩態 Kalman（α-β）增益（Kalata 1984，加速度是每一步固定的白雜訊）。

    tracking index λ = σ_a · dt² / σ_m；r = (4 + λ − √(8λ + λ²)) / 4；α = 1 − r²；β = 2(2 − α) − 4√(1 − α)。
    dt 0.1 s、σ_m 0.07 m、σ_a 3 m/s² → λ 0.43、α 0.60、β 0.27。
    """
    lam = sigma_accel * dt * dt / sigma_meas
    r = (4.0 + lam - math.sqrt(8.0 * lam + lam * lam)) / 4.0
    alpha = 1.0 - r * r
    beta = 2.0 * (2.0 - alpha) - 4.0 * math.sqrt(1.0 - alpha)
    return alpha, beta
