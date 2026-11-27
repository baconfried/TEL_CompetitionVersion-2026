# TEL 2026 比賽機器人程式

隊伍 6998 TEL 的 2026 比賽機器人程式，分成三塊：

| 資料夾 | 跑在哪裡 | 內容 |
|---|---|---|
| [`TEL-RIO`](TEL-RIO/) | roboRIO | 主程式（WPILib 2026 Java＋AdvantageKit），底盤、射擊、自動路徑 |
| [`TEL-PI`](TEL-PI/) | 視覺 Orange Pi（`tel-vision`） | ROS 2＋YOLO（RKNN）找球、瞄準 |
| [`TEL-NAV`](TEL-NAV/) | 定位避障 Orange Pi（`tel-nav`） | ROS 2＋LiDAR＋Nav2，定位和閃避對手 |

每個資料夾裡的 `README.md` 是給隊員看的用法，`HANDOFF.md` 是給接手寫程式的人看的。

錄影（rosbag）、訓練資料集和 Python 環境太大，沒有放進 git，只留在電腦上。
