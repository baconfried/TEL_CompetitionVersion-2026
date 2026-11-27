"""把訓練好的 .pt 匯出成 rknn_model_zoo 格式的 ONNX（在電腦上跑），再用 convert_rknn.py 轉成 .rknn。

  python export_onnx.py runs/detect/tel-v1/weights/best.pt --check dataset/images/val
  → runs/detect/tel-v1/weights/best.onnx

為什麼不用 ultralytics 自己的 export：它把框和分數接成一個輸出（1×(4+nc)×8400），量化成 int8 時框的座標（0–640）和
分數（0–1）共用一組量化參數，分數會不準。這裡把偵測頭換成 rknn_model_zoo（Rockchip 的範例、PhotonVision）的
寫法：每個尺度 3 個輸出——框（DFL 的 64 個通道，不解碼）、類別分數（sigmoid 之後）、分數總和（clamp 到 0–1），
解框在 Pi 上用 numpy 做（src/tel_vision/tel_vision/yolo_detect.py 的 decode_zoo）。只支援 YOLOv8／YOLO11（有 DFL）。

--check：拿幾張影像比較 ultralytics 原本的結果和匯出的 ONNX（onnxruntime＋Pi 上同一份 yolo_detect.py 的前後處理），
框的中心要差不到 2 像素。
"""

import argparse
import inspect
import sys
import types
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'tel_vision'))
from tel_vision.yolo_detect import DetectParams, letterbox, output_format, postprocess  # noqa: E402

IMAGE_EXT = ('.jpg', '.jpeg', '.png')


def zoo_forward(self, x):
    """rknn_model_zoo 的偵測頭：每個尺度 [框（DFL）, sigmoid(類別), clamp(類別總和, 0, 1)]。"""
    import torch
    y = []
    for i in range(self.nl):
        y.append(self.cv2[i](x[i]))
        cls = torch.sigmoid(self.cv3[i](x[i]))
        y.append(cls)
        y.append(torch.clamp(cls.sum(1, keepdim=True), 0, 1))
    return y


def export(pt, out, imgsz, opset):
    import torch
    from ultralytics import YOLO

    model = YOLO(str(pt)).model.float().eval()
    model = model.fuse()
    head = model.model[-1]
    if type(head).__name__ != 'Detect' or getattr(head, 'reg_max', 0) <= 1 or getattr(head, 'end2end', False):
        sys.exit(f'偵測頭是 {type(head).__name__}（reg_max {getattr(head, "reg_max", "?")}）：只支援 YOLOv8／YOLO11 的 Detect')
    head.forward = types.MethodType(zoo_forward, head)
    names = [f'{kind}{i}' for i in range(head.nl) for kind in ('box', 'cls', 'sum')]
    dummy = torch.zeros(1, 3, imgsz, imgsz)
    # torch 2.5 以後有新的 dynamo 匯出器（2.9 起是預設）：用舊的 TorchScript 匯出器，rknn-toolkit2 比較熟
    kwargs = {'dynamo': False} if 'dynamo' in inspect.signature(torch.onnx.export).parameters else {}
    torch.onnx.export(model, dummy, str(out), opset_version=opset, input_names=['images'], output_names=names,
                      do_constant_folding=True, **kwargs)
    nc = head.nc
    print(f'匯出 {out}（{head.nl} 個尺度 × 3 個輸出，類別 {nc} 個：{model.names}）')
    return model.names


def check(pt, onnx_path, images, imgsz, conf=0.25):
    import onnxruntime as ort
    from ultralytics import YOLO

    sess = ort.InferenceSession(str(onnx_path), providers=['CPUExecutionProvider'])
    shapes = [o.shape for o in sess.get_outputs()]
    fmt = output_format(shapes)
    yolo = YOLO(str(pt))
    worst = 0.0
    for f in images:
        bgr = cv2.imread(str(f))
        rgb = np.ascontiguousarray(bgr[..., ::-1])
        inp, lb = letterbox(rgb, imgsz)
        outs = sess.run(None, {'images': (inp.astype(np.float32) / 255.0).transpose(2, 0, 1)[None]})
        ours = postprocess(outs, fmt, lb, imgsz, (rgb.shape[1], rgb.shape[0]), DetectParams(conf_threshold=conf))
        ref = yolo.predict(bgr, imgsz=imgsz, conf=conf, verbose=False)[0].boxes
        ref_uv = ref.xywh[:, :2].cpu().numpy() if len(ref) else np.zeros((0, 2))
        diffs = []
        for (u, v), c in zip(ref_uv, ref.cls.cpu().numpy().astype(int) if len(ref) else []):
            same = [d for d in ours if d.cls == c]
            diffs.append(min((np.hypot(d.u - u, d.v - v) for d in same), default=np.inf))
        d = max(diffs, default=0.0)
        worst = max(worst, d)
        print(f'  {f.name}：ultralytics {len(ref)} 個框、ONNX {len(ours)} 個；中心最多差 {d:.2f} 像素')
    print(f'{"OK" if worst < 2.0 else "NG"}  框的中心最多差 {worst:.2f} 像素（要 < 2）')
    return worst < 2.0


def main(argv=None):
    p = argparse.ArgumentParser(description='匯出 rknn_model_zoo 格式的 ONNX')
    p.add_argument('pt', type=Path, help='訓練好的權重（best.pt）')
    p.add_argument('--out', type=Path, help='預設：同一個資料夾的 .onnx')
    p.add_argument('--imgsz', type=int, default=640)
    p.add_argument('--opset', type=int, default=12, help='rknn_model_zoo 用 12')
    p.add_argument('--check', type=Path, help='拿這個資料夾的前幾張影像比較匯出前後的結果')
    p.add_argument('--n', type=int, default=5, help='--check 用幾張')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace')  # Windows 把輸出導到檔案時印不出中文也不要當掉
    out = args.out or args.pt.with_suffix('.onnx')
    export(args.pt, out, args.imgsz, args.opset)
    if args.check:
        images = sorted(f for f in args.check.iterdir() if f.suffix.lower() in IMAGE_EXT)[:args.n]
        if not check(args.pt, out, images, args.imgsz):
            sys.exit(1)


if __name__ == '__main__':
    main()
