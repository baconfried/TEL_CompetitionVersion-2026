# src

視覺 Pi 的 ROS 2 套件放這裡（第 1 部分建立）：

| 套件 | 內容 |
|---|---|
| `tel_vision_bringup` | launch、config（`ros.env`）、systemd（`tel-vision.service`）、`scripts/`（安裝、啟動、錄 rosbag、端到端測試、賽前檢查）、`e2e_collect`、`prematch_check`（第 5 部分） |
| `tel_vision_bridge` | vision_bridge 節點（pyntcore ↔ ROS 2）、NT server 時間換算、`/rio/pose` 緩衝與內插 |
| `tel_vision` | led_detector（第 3 部分）、yolo_aim（第 4 部分） |

整個資料夾會複製到 Pi 的 `~/ros2_ws/src/`（VS Code 的「Pi：傳程式」）。`scripts/`、`systemd/` 直接從這裡執行，Pi 上還沒編譯也能用。
