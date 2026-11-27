# src

定位避障 Pi 的 ROS 2 套件放這裡（第 1 部分建立）：

| 套件 | 內容 |
|---|---|
| `tel_nav_bringup` | launch（`nav.launch.py`）、config（`ros.env`、`sllidar_c1.yaml`、`lidar_mount.yaml`、`laser_filters.yaml`、`amcl.yaml`）、地圖（`maps/`，`field_map.py` 從 `field_spec.py` 產生）、`scan_stamp` 節點（/scan 的時間戳改成一圈中間）、`lifecycle_watchdog` 節點（map_server、AMCL 當掉重開後重新啟動）、測試用的 `fake_scan`（合成 /scan）和 `amcl_test_rio`（AMCL 測試的假 roboRIO）、systemd（`tel-nav.service`）、udev（`/dev/rplidar`）、`scripts/`（安裝、啟動、錄 rosbag、端到端測試 `e2e_test.sh`、AMCL 測試 `amcl_test.sh`） |
| `tel_nav_bridge` | nav_bridge 節點（pyntcore ↔ ROS 2，第 2 部分；topic 見 `nav_bridge.py` 開頭）、NT server 時間換算（`nt_time.py`，跟視覺 Pi 的一模一樣，改一邊就同步改另一邊）、AMCL 重開後用 roboRIO 的 `/rio/pose` 重設（`amcl_watch.py`）、測試用的 `fake_rio`（假的 roboRIO）和 `fake_nav2`（假的 Nav2、AMCL、對手追蹤） |
| `tel_opponents` | opponent_tracker（第 5 部分） |

整個資料夾會複製到 Pi 的 `~/ros2_ws/src/`（VS Code 的「Pi：傳程式」）。`scripts/`、`systemd/`、`udev/` 直接從這裡執行，Pi 上還沒編譯也能用。sllidar_ros2（RPLIDAR C1 的驅動）由 `install.sh` 下載固定的版本到 Pi 的 `~/ros2_ws/src/`，不放這裡。

改了場地尺寸（`tel_nav_bringup/tel_nav_bringup/field_spec.py`）要重新產生地圖：在 `tel_nav_bringup/` 底下 `python -m tel_nav_bringup.field_map`（pytest 會檢查 `maps/` 跟 `field_spec.py` 一致）。
