"""在 Pi 的 NPU 上量 .rknn 的準度（int8 量化之後的才是真的），結果記到 models/README.md。

  # 電腦：把驗證集（split_by_session.py 切的 val）和模型傳到 Pi
  scp -r dataset/images/val dataset/labels/val ros2@10.69.98.12:eval/       # 會變成 ~/eval/val/（影像和標註混在一起也可以）
  scp tel-v1.rknn training/eval_rknn.py ros2@10.69.98.12:
  # Pi：
  source ~/ros2_ws/install/setup.bash && python3 eval_rknn.py tel-v1.rknn ~/eval/val

每張影像跟 Pi 上跑的一樣（yolo_detect.py 的 letterbox、後處理，yolo_aim.yaml 的門檻）。框跟標註的 IoU ≥ 0.5 而且類別
一樣才算對。印每個類別的 precision、recall，還有框中心的誤差（像素，原本影像的）：偏角靠的是框的中心，
D455 1280×720 時 1 像素約 0.09°（TEL 洞左右只容許 ±0.8–1.3°）。也印 NPU 一張要多久。
"""

import argparse
import statistics
import sys
import time
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np

from tel_vision.rknn_model import RknnModel
from tel_vision.yolo_detect import DetectParams, letterbox, output_format, postprocess

IMAGE_EXT = ('.jpg', '.jpeg', '.png')
NAMES = ('hole', 'tel')


def read_labels(path, w, h):
    """YOLO 格式（類別 cx cy 寬 高，0–1）→ [(類別, x1, y1, x2, y2)]（像素）。"""
    out = []
    if path.exists():
        for line in path.read_text().split('\n'):
            if line.strip():
                c, cx, cy, bw, bh = line.split()[:5]
                cx, cy, bw, bh = float(cx) * w, float(cy) * h, float(bw) * w, float(bh) * h
                out.append((int(c), cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2))
    return out


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def label_path(image):
    """同一個資料夾的 .txt，或 images/ 對應的 labels/。"""
    same = image.with_suffix('.txt')
    if same.exists():
        return same
    parts = list(image.parts)
    for i in range(len(parts) - 2, -1, -1):
        if parts[i] == 'images':
            parts[i] = 'labels'
            return Path(*parts).with_suffix('.txt')
    return same


def main(argv=None):
    p = argparse.ArgumentParser(description='在 NPU 上量 .rknn 的準度')
    p.add_argument('model', type=Path)
    p.add_argument('images', type=Path, help='驗證集的影像（YOLO 格式的標註在同一個資料夾或 labels/）')
    p.add_argument('--labels', type=Path, help='標註的資料夾（沒給就自己找）')
    p.add_argument('--imgsz', type=int, default=640)
    p.add_argument('--conf', type=float, default=DetectParams().conf_threshold, help='跟 yolo_aim.yaml 一樣')
    p.add_argument('--npu-core', type=int, default=0)
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace')  # Windows 把輸出導到檔案時印不出中文也不要當掉

    files = sorted(f for f in args.images.rglob('*') if f.suffix.lower() in IMAGE_EXT)
    if not files:
        sys.exit(f'{args.images} 裡沒有影像')
    model = RknnModel(str(args.model), args.npu_core)
    params = DetectParams(conf_threshold=args.conf)
    tp, fp, fn = defaultdict(int), defaultdict(int), defaultdict(int)
    center_err, npu_ms, fmt = defaultdict(list), [], None
    for f in files:
        bgr = cv2.imread(str(f))
        rgb = np.ascontiguousarray(bgr[..., ::-1])
        h, w = rgb.shape[:2]
        inp, lb = letterbox(rgb, args.imgsz)
        t = time.perf_counter()
        outs = model.infer(inp)
        npu_ms.append((time.perf_counter() - t) * 1000)
        fmt = fmt or output_format([o.shape for o in outs])
        dets = postprocess(outs, fmt, lb, args.imgsz, (w, h), params)
        gts = read_labels((args.labels / (f.stem + '.txt')) if args.labels else label_path(f), w, h)
        used = set()
        for d in dets:  # 分數高的先配
            best, bi = 0.5, None
            for i, g in enumerate(gts):
                if i not in used and g[0] == d.cls:
                    o = iou((d.x1, d.y1, d.x2, d.y2), g[1:])
                    if o >= best:
                        best, bi = o, i
            if bi is None:
                fp[d.cls] += 1
            else:
                used.add(bi)
                tp[d.cls] += 1
                g = gts[bi]
                center_err[d.cls].append(float(np.hypot(d.u - (g[1] + g[3]) / 2, d.v - (g[2] + g[4]) / 2)))
        for i, g in enumerate(gts):
            if i not in used:
                fn[g[0]] += 1
    model.close()
    print(f'{args.model}：{len(files)} 張，分數 ≥ {args.conf}；NPU 中位數 {statistics.median(npu_ms):.1f} ms')
    for c in sorted(set(tp) | set(fp) | set(fn)):
        name = NAMES[c] if c < len(NAMES) else str(c)
        prec = tp[c] / max(tp[c] + fp[c], 1)
        rec = tp[c] / max(tp[c] + fn[c], 1)
        err = center_err[c]
        err_txt = (f'中心誤差 中位數 {statistics.median(err):.1f}、95% {np.percentile(err, 95):.1f} 像素'
                   if err else '沒有配到的框')
        print(f'  {name:5s} precision {prec:.3f}（{tp[c]}/{tp[c] + fp[c]}）  recall {rec:.3f}（{tp[c]}/{tp[c] + fn[c]}）  {err_txt}')


if __name__ == '__main__':
    main()
