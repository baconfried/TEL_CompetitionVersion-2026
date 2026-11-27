# models

YOLO 模型（第 4 部分）：訓練出來的權重（`.pt`）和轉好的 `.rknn`。檔名 `tel-vN.pt`、`tel-vN.rknn`（N 每一版加一）。

`.rknn` 用 VS Code「Pi：傳模型」傳到 Pi 的 `~/models/`，再把 `src/tel_vision_bringup/config/yolo_aim.yaml` 的 `model_path` 改成 `/home/ros2/models/tel-vN.rknn`（「Pi：傳程式」、重新啟動服務）。怎麼拍照、標註、訓練、轉檔見 `../training/README.md`。

## Pi 上的 NPU 執行環境（2026/10/30 裝好）

模型要用**同一版**的 rknn-toolkit2 轉。換版本時三個一起換（install.sh 的 `RKNN_VERSION`、`LIBRKNNRT_SHA256`，`training/requirements-rknn.txt`），舊的模型重轉。

| 項目 | 版本 | 來源 |
|---|---|---|
| NPU 驅動 | v0.9.7 | 核心 `6.1.0-1025-rockchip` 裡的（`sudo cat /sys/kernel/debug/rknpu/version`） |
| librknnrt | 2.3.2（`429f97ae6b@2025-04-09`） | [airockchip/rknn-toolkit2 v2.3.2](https://github.com/airockchip/rknn-toolkit2/tree/v2.3.2) 的 `rknpu2/runtime/Linux/librknn_api/aarch64/librknnrt.so` → Pi 的 `/usr/lib/librknnrt.so`；SHA-256 `d31fc19c85b85f6091b2bd0f6af9d962d5264a4e410bfb536402ec92bac738e8` |
| rknn-toolkit-lite2 | 2.3.2（cp312，aarch64） | PyPI（跟 GitHub 上的同一個檔案，wheel 的 SHA-256 `e1e4ec691fed900c0e6fde5e7d8eeba17f806aa45092b63b361ee775e2c1b50e`），裝在 `/usr/local`（`--no-deps`） |
| 轉檔：rknn-toolkit2 | 2.3.2 | PyPI（x86_64 和 aarch64 都有 cp312）；`training/requirements-rknn.txt` |

- FRC 的三個模型（PhotonVision 用的）也是 rknn-toolkit2 2.3.2 轉的，這版的 librknnrt 都跑得動。rknn-toolkit2 已經出到 2.5.0，比賽前不換。
- 輸出格式都是 rknn_model_zoo 的（每個尺度：框 64 通道的 DFL、類別分數、分數總和，共 9 個輸出），`yolo_detect.py` 的 `decode_zoo` 解。

## 測試用的模型（不是 TEL 的，不能拿去比賽）

在 Pi 的 `~/models/frc/`（10/30 從 `/opt/photonvision/photonvision_config/models/` 複製；備份在 `../../_backup/pi-frc-2026-10-30/` 的 tar 檔裡）。NPU 1 顆核心、輸入 640×640：

| 檔案 | 模型 | 類別 | NPU 一張 | 用途 |
|---|---|---|---|---|
| `fuelV1-yolo11n.rknn` | yolo11n | 1：Fuel（FRC 2026 的黃色球） | 22–26 ms | 測 yolo_aim 的整條流程：`config/yolo_aim_frc_fuel.yaml`＋fake_camera 的黃色球（HANDOFF「測試方式」） |
| `yolov8nCOCO.rknn` | yolov8n | 80：COCO | 21–23 ms | 只量過速度（合成的板子它只認成「remote」） |
| `best_rk3588_int8.rknn` | 大模型（61 MB） | 1：fuel | 233 ms | 太慢，不用 |

`~/models/test/synth-test.rknn`（10/30）：用合成的九宮格板（`synthetic.py` 的 `render_board`）產生 300 張、兩個「場次」，把 `training/` 的整條流程跑過一次做出來的（hole、tel 兩個類別，yolo11n）。只能測流程（例如兩個類別的 yolo_aim：`yolo_config:=/home/ros2/models/test/yolo_aim_synth.yaml`、fake_camera 不畫黃色的球），**真的照片上沒用**。

| 步驟 | 結果 |
|---|---|
| `split_by_session.py` | synthA 240 張 → 訓練、synthB 60 張 → 驗證 |
| `train.py`（40 輪，RTX 3050，3 分鐘） | 驗證集 mAP50 0.995、mAP50-95 0.954；hole、tel 的 recall 都是 1.000 |
| `export_onnx.py --check` | 9 個輸出；跟 ultralytics 原本的結果比，框一樣多、中心最多差 0.84 像素 |
| `convert_rknn.py`（Pi 上的暫時 venv，rknn-toolkit2 2.3.2 aarch64，int8、100 張量化） | 4.2 MB；模擬器上框數跟 ONNX 一樣 |
| `eval_rknn.py`（Pi 的 NPU） | hole precision 0.996／recall 1.000、tel 1.000／1.000；框中心誤差中位數 0.6、95% 1.2 像素；一張 22.8 ms |
| yolo_aim 端到端（fake_rio `--aim-pose`，40 s） | 532 幀 found，12 個洞都配到；偏角跟照位姿算的差中位數 −0.03°；fake_rio 的總結全部 OK |

## TEL 模型

每一版記一列：資料集（Roboflow 的版本、驗證集是哪幾個場次）、訓練設定、驗證分數（電腦上 `train.py` 印的，和 Pi 的 NPU 上 `eval_rknn.py` 印的）、轉檔的 rknn-toolkit2 版本。

| 版本 | 日期 | 資料集 | 訓練 | 驗證（電腦，.pt） | 驗證（Pi NPU，int8） | 轉檔 | 備註 |
|---|---|---|---|---|---|---|---|
| tel-v1 | 2026-11-18 | Roboflow `object-detection-ruwkz` v3（200 張：playfield-afternoon1 50〔白平衡 4600〕、playfield-evening2 100、playfield-bright3 50；曝光 50、白平衡 5800、鏡頭仰 26°）；驗證集 = playfield-bright3 整個場次；v3 裡 afternoon1_00058 多一個 tel 框，本機刪掉後訓練 | yolo11n、640、150 輪、batch 16（RTX 3050）；先用 50 張訓練 tel-v0 幫另外 150 張預標、人工審核 | mAP50 0.995、mAP50-95 0.871；hole P 0.993 R 0.999、tel P 0.999 R 1.000；框中心誤差中位數 hole 0.57／tel 0.51 px | hole P 0.995 R 1.000、tel P 0.993 R 1.000；中心誤差中位數 0.6、95% 1.7–1.8 px；NPU 一張 22.6 ms | rknn-toolkit2 2.3.2（Colab，Python 3.12 的 uv venv、onnx 1.16.1、numpy ≤ 1.26.4、setuptools < 70），int8、100 張量化；sha256 `ce7c5eb3…` | 只在練習場（playfield）拍過，駁二現場還沒驗；ONNX 跟 ultralytics 比中心最多差 0.43 px |
