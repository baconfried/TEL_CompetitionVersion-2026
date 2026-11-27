# training

訓練 YOLO、轉 RKNN 的腳本（第 4 部分）。在電腦上跑，不在 Pi 上跑（eval_rknn.py 除外）。資料集（照片、標註）放 Roboflow，不放進這個資料夾。

## 整個流程

```
練習時錄 rosbag（含影像）── extract_frames.py ──→ 影像（場次_編號.jpg）
  → Roboflow 標註（hole、tel 兩個類別）→ 匯出 YOLO 格式
  → split_by_session.py（依場次切訓練／驗證）→ dataset/data.yaml
  → train.py（yolo11n、640）→ best.pt，印驗證分數
  → export_onnx.py（rknn_model_zoo 格式）→ best.onnx
  → convert_rknn.py（Linux，rknn-toolkit2 2.3.2，int8）→ tel-vN.rknn
  → Pi：eval_rknn.py 量 NPU 上的準度 → models/README.md 記一筆
  → Pi：yolo_aim.yaml 的 model_path 指到新模型，重新啟動服務
```

| 腳本 | 在哪裡跑 | 做什麼 |
|---|---|---|
| `extract_frames.py` | 電腦 | 從 `record_bag.sh --images` 錄的 bag 抽影像，每 0.5 秒一張，檔名是「場次_編號.jpg」 |
| `split_by_session.py` | 電腦 | Roboflow 匯出的資料集依場次重新切成訓練集、驗證集，產生 `data.yaml` |
| `train.py` | 電腦（NVIDIA 顯示卡） | 訓練 yolo11n，印驗證集的 mAP、每個類別的 precision／recall |
| `export_onnx.py` | 電腦 | `best.pt` → rknn_model_zoo 格式的 ONNX；`--check` 比較匯出前後的框 |
| `convert_rknn.py` | Linux（Colab、WSL2、Docker，或 Orange Pi 上的 venv） | ONNX → int8 的 `.rknn` |
| `eval_rknn.py` | Pi | NPU 上量 precision、recall、框中心的誤差、一張多久 |

## 環境

**訓練（電腦）**：這台筆電建在 `training/.venv`（2026/10/30 建好，RTX 3050 4 GB）。換電腦的話（PowerShell）：

```powershell
cd training
python -m venv .venv
.venv\Scripts\python -m pip install torch==2.7.1 torchvision==0.22.1 --index-url https://download.pytorch.org/whl/cu126
.venv\Scripts\python -m pip install -r requirements-train.txt
```

沒有 NVIDIA 顯示卡就把網址換成 `https://download.pytorch.org/whl/cpu`（訓練會很慢，改用 Google Colab 的 GPU）。之後的指令都用 `.venv\Scripts\python`（或先 `.venv\Scripts\activate`）。

**轉 RKNN（Linux）**：rknn-toolkit2 沒有 Windows 版。在 Google Colab 開一個筆記本：

```bash
pip install rknn-toolkit2==2.3.2     # 跟 Pi 上的 librknnrt 同一版（models/README.md）
# 上傳 best.onnx、export_onnx.py 旁邊的 convert_rknn.py、src/tel_vision/tel_vision/yolo_detect.py（放進 tel_vision/ 資料夾）、
# 量化用的訓練集影像
python convert_rknn.py best.onnx --calib dataset/images/train --out tel-v1.rknn
```

Orange Pi 上也可以轉（rknn-toolkit2 有 aarch64 版）：裝在 venv 裡、經筆電上網（HANDOFF「怎麼上網」），約 1 GB，轉完把 venv 刪掉，**不要裝進系統的 Python**（它會換掉 numpy 等套件）。10/30 測試時就是這樣轉的：

```bash
# 筆電（TEL-PI 資料夾）：照專案的資料夾結構放（convert_rknn.py 從 ../src/tel_vision 找 yolo_detect.py）
ssh ros2@10.69.98.12 mkdir -p convert/training convert/src/tel_vision
scp training/convert_rknn.py ros2@10.69.98.12:convert/training/
scp -r src/tel_vision/tel_vision ros2@10.69.98.12:convert/src/tel_vision/
scp runs/detect/tel-v1/weights/best.onnx ros2@10.69.98.12:convert/
scp -r training/dataset/images/train ros2@10.69.98.12:convert/calib
# Pi（先從筆電開 ssh -R 1080 ros2@10.69.98.12）：--system-site-packages 讓 pip 用系統的 python3-socks 走代理
python3 -m venv --system-site-packages ~/rknn-venv
~/rknn-venv/bin/pip install --proxy socks5h://127.0.0.1:1080 rknn-toolkit2==2.3.2
cd ~/convert && ~/rknn-venv/bin/python training/convert_rknn.py best.onnx --calib calib --out ~/models/tel-v1.rknn
rm -rf ~/rknn-venv ~/convert ~/.cache/pip      # 轉完刪掉（SD 卡只有 16 GB）
```

轉好的 `.rknn` 也複製一份回筆電的 `models/`（`scp ros2@10.69.98.12:models/tel-v1.rknn models/`）。

## 拍照

- 用機器人上的 D455（同樣的位置、角度、曝光：`realsense.yaml`），在練習時 `Pi：錄 rosbag（含影像）`，再用 `extract_frames.py` 抽。不要用手機拍：鏡頭、曝光、角度都不一樣。
- 曝光要跟比賽時一樣（LED 和 YOLO 共用同一個曝光，見 HANDOFF「待確認」）。改了曝光，模型可能要重新訓練。
- 要有的畫面：射擊點附近（上半場中間、下半場兩側：0°、17°、31°）各種距離 2.5–4 m、車頭偏左偏右各幾度；起始框、開車途中也錄一些（7 m 以內）；TEL 亮左、中、右、不亮；球卡在洞裡、洞前有球飛過；對手的車擋住一部分；駁二類似的燈光（暖色、背光、有反光）。
- 每次錄影（每個 bag）就是一個場次。同一場次的照片很像，所以訓練集、驗證集要依場次切（`split_by_session.py`）。至少錄 5 個以上的場次（不同天、不同時段、不同燈光），留 1–2 個完整的場次當驗證集。駁二現場錄的那份一定要留當驗證集。
- 張數：先標 300–500 張就能訓練看看，再補模型錯的那種畫面。

## 標註（Roboflow）

建一個 Object Detection 專案，類別**照這個順序**（類別編號 = yolo_aim.yaml 的 `hole_classes`、`tel_classes`）：

| 編號 | 名稱 | 標什麼 |
|---|---|---|
| 0 | `hole` | 九宮格的 9 個洞（40 cm） |
| 1 | `tel` | 上面的 3 個 TEL 洞（20 cm），亮燈、沒亮都標 `tel` |

- **框洞口本身**：框緊貼洞的邊緣（斜看是橢圓，就框橢圓的外接矩形），不要包含 TEL 的紅色燈環、板子的白線。偏角用的是框的中心，框得鬆緊不一致，中心就會飄。
- 洞被擋住一部分（球、對手、畫面邊緣）：看得到一半以上就標，框「洞實際的位置」（照看得到的邊緣推整個洞），不是只框看得到的那一塊。看不到一半就不標。
- 洞裡有球（卡住的、正好飛過的）照樣標成洞。
- 每一張都要把畫面裡**所有**的洞標完（漏標的洞會教模型「那不是洞」）。一個洞都沒有的照片（例如背對板子）也留著，不用標，Roboflow 匯出時會留下來當背景。
- 不要在 Roboflow 加「前處理」的縮放（Resize／Stretch 會把 16:9 拉成正方形）和資料增強：縮放在 train.py 裡做（letterbox，跟 Pi 上一樣），增強也在 train.py。
- 匯出：格式選 YOLOv8（或 YOLO11），下載 zip 解開。Roboflow 的 train／valid／test 切法不用管，`split_by_session.py` 會重新依場次切。
- 每次匯出記下 Roboflow 的版本號（v1、v2…），寫進 `models/README.md`。

## 訓練、匯出、轉檔

```powershell
cd training
.venv\Scripts\python split_by_session.py roboflow_export --out dataset             # 自動選最後幾個場次（約 20%）當驗證集
.venv\Scripts\python split_by_session.py roboflow_export --out dataset --val bo2-day1-pm   # 或指定
.venv\Scripts\python train.py --data dataset/data.yaml --name tel-v1                # → runs/detect/tel-v1/weights/best.pt
.venv\Scripts\python export_onnx.py runs/detect/tel-v1/weights/best.pt --check dataset/images/val
```

再到 Linux 上 `convert_rknn.py`（見「環境」），把 `.rknn` 放進 `models/`（檔名 `tel-vN.rknn`），用 VS Code「Pi：傳模型」傳到 Pi 的 `~/models/`，再量 NPU 上的準度（在 `TEL-PI` 資料夾執行）：

```powershell
scp -r training/dataset/images/val ros2@10.69.98.12:eval-images
scp -r training/dataset/labels/val ros2@10.69.98.12:eval-labels
scp training/eval_rknn.py ros2@10.69.98.12:
ssh ros2@10.69.98.12 "source ~/ros2_ws/install/setup.bash && python3 eval_rknn.py ~/models/tel-v1.rknn eval-images --labels eval-labels"
```

最後改 `src/tel_vision_bringup/config/yolo_aim.yaml` 的 `model_path`（例如 `/home/ros2/models/tel-v1.rknn`），傳程式、重新啟動服務。用 rosbag 重播確認 `/tel/vision/aim_debug` 的 `found` 多、`yaw − pred_yaw` 合理（`yolo_aim.py` 開頭）。

## 要看的分數

- `train.py` 印的驗證集 mAP50、每個類別的 recall：洞沒偵測到 → 那一幀不送（或用別的洞推）；`tel` 的 recall 最重要。
- `eval_rknn.py` 印的框中心誤差（像素）：D455 1280×720 時 1 像素約 0.09°，TEL 洞左右只容許 ±0.8–1.3°；中位數要在 2–3 像素以內。int8 量化後比 `train.py` 的分數差很多的話，量化用的照片換一批、或 `--num` 加多。
- 模型版本、資料集版本、分數都記在 `models/README.md`。

## 2026/10/30 測過的

還沒有 TEL 的照片，用合成的九宮格板（`src/tel_vision/tel_vision/synthetic.py` 的 `render_board`）產生 300 張（兩個「場次」）把整條流程跑過一次，每一步的結果在 `models/README.md`。合成的模型只能測流程，**不能拿去比賽**（真的照片完全不一樣）。

- `extract_frames.py`：用 Pi 上 `record_bag.sh --images` 真的錄的 bag（fake_camera＋image_transport 轉 JPEG）測過，136 張抽 9 張（每 0.5 秒）。
- `split_by_session.py` → `train.py` → `export_onnx.py --check` → `convert_rknn.py`（在 Pi 的暫時 venv 轉，轉完刪掉了）→ `eval_rknn.py`（Pi 的 NPU）→ yolo_aim 端到端，都通。
- ultralytics 8.4 的 `project` 參數是相對路徑時會再接在 `runs/detect/` 後面，所以 train.py 用預設的 `runs/detect/名稱/`。
- Windows 上把輸出導到檔案（或接給別的程式）時，Python 印中文可能變成「?」：腳本不會因此當掉；要看中文就用 `python -X utf8 …`。
