"""訓練 YOLO（在電腦上跑，有 NVIDIA 顯示卡最好；這台筆電的 RTX 3050 4 GB 用 batch 16 可以）。

  python train.py --data dataset/data.yaml --name tel-v1
  → runs/detect/tel-v1/weights/best.pt，再用 export_onnx.py 匯出、convert_rknn.py 轉成 .rknn

固定用 yolo11n、輸入 640：Pi 的 NPU 一張約 22 ms（10/30 用 FRC 的 yolo11n 實測）。大一號的模型準一點但慢很多
（FRC 那個 61 MB 的大模型要 233 ms，30 fps 跟不上），export_onnx.py 也只支援 YOLOv8／YOLO11 這種有 DFL 的輸出
（YOLO26 不行）。資料集用 split_by_session.py 依場次切好的 data.yaml。

最後印驗證集（別的場次）的分數：mAP50、mAP50-95、每個類別的 precision／recall。記到 models/README.md。
"""

import argparse
import sys
from pathlib import Path


def main(argv=None):
    p = argparse.ArgumentParser(description='訓練 TEL 的 YOLO')
    p.add_argument('--data', type=Path, required=True, help='split_by_session.py 產生的 data.yaml')
    p.add_argument('--name', required=True, help='這一版的名稱，例如 tel-v1（存在 runs/detect/名稱/）')
    p.add_argument('--model', default='yolo11n.pt', help='從哪個權重開始（預設 COCO 預訓練的 yolo11n，第一次會自動下載）')
    p.add_argument('--epochs', type=int, default=150)
    p.add_argument('--batch', type=int, default=16)
    p.add_argument('--imgsz', type=int, default=640, help='要跟 yolo_aim.yaml 的 input_size 一樣')
    p.add_argument('--device', default='0', help='0 = 第一張顯示卡；cpu = 用 CPU（很慢）')
    p.add_argument('--workers', type=int, default=4)
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace')  # Windows 把輸出導到檔案時印不出中文也不要當掉

    from ultralytics import YOLO

    model = YOLO(args.model)
    model.train(
        data=str(args.data), name=args.name, exist_ok=False,  # 存在 runs/detect/名稱/（ultralytics 的預設）
        epochs=args.epochs, batch=args.batch, imgsz=args.imgsz, device=args.device, workers=args.workers,
        patience=50, seed=0, deterministic=True,
        # 資料增強：板子左右對稱、類別不看左右，可以左右翻；上下不翻（TEL 一定在最上面）。顏色只小幅改，
        # 洞的樣子跟燈光有關，亮度、飽和度多變一點（駁二的燈光不知道）；轉一點點角度（車子在地上不會歪很多）
        fliplr=0.5, flipud=0.0, degrees=3.0, hsv_h=0.01, hsv_s=0.5, hsv_v=0.5,
        mosaic=1.0, close_mosaic=10,
    )
    metrics = model.val(data=str(args.data), imgsz=args.imgsz, batch=args.batch, device=args.device, split='val')
    names = metrics.names
    print('\n==== 驗證集（依場次切的那些場次） ====')
    print(f'mAP50 {metrics.box.map50:.3f}　mAP50-95 {metrics.box.map:.3f}')
    for i, c in enumerate(metrics.box.ap_class_index):
        print(f'  {names[int(c)]:5s} precision {metrics.box.p[i]:.3f}  recall {metrics.box.r[i]:.3f}  '
              f'mAP50 {metrics.box.ap50[i]:.3f}  mAP50-95 {metrics.box.ap[i]:.3f}')
    print(f'權重：{Path(model.trainer.save_dir) / "weights" / "best.pt"}')


if __name__ == '__main__':
    main()
