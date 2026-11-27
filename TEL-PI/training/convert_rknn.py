"""ONNX → RKNN（int8 量化），給 Pi 的 NPU 跑。要在 Linux 上跑：rknn-toolkit2 沒有 Windows 版。

  python3 convert_rknn.py best.onnx --calib dataset/images/train --out tel-v1.rknn

在哪裡跑（rknn-toolkit2 版本要跟 Pi 上的 librknnrt 一樣：2.3.2，見 models/README.md）：
  - Google Colab（x86_64 Linux）、WSL2、Docker：pip install -r requirements-rknn.txt
  - Orange Pi 上也可以（rknn-toolkit2 有 aarch64 版）：裝在 venv 裡（約 1 GB，轉完刪掉，不要裝進系統的 Python）

量化要一些「代表性」的影像（--calib，預設取 100 張）：用訓練集的照片就好（各種燈光、距離都要有）。先用 Pi 上同一份
letterbox（src/tel_vision/tel_vision/yolo_detect.py）縮成 640×640，量化時看到的輸入才跟 Pi 上一樣。
最後用模擬器跑幾張（--check）看偵測得到東西；準不準要在 Pi 上用 eval_rknn.py 量（NPU 上的 int8 才是真的）。
"""

import argparse
import random
import sys
import tempfile
from importlib import metadata
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'tel_vision'))
from tel_vision.yolo_detect import DetectParams, letterbox, output_format, postprocess  # noqa: E402

IMAGE_EXT = ('.jpg', '.jpeg', '.png')


def images_in(folder):
    return sorted(f for f in Path(folder).iterdir() if f.suffix.lower() in IMAGE_EXT)


def load_rgb(f):
    bgr = cv2.imread(str(f))
    if bgr is None:
        raise ValueError(f'讀不到影像：{f}')
    return np.ascontiguousarray(bgr[..., ::-1])


def main(argv=None):
    p = argparse.ArgumentParser(description='ONNX → RKNN（rk3588，int8）')
    p.add_argument('onnx', type=Path)
    p.add_argument('--calib', type=Path, help='量化用的影像資料夾（訓練集）；--fp16 時不用')
    p.add_argument('--num', type=int, default=100, help='量化用幾張（隨機挑）')
    p.add_argument('--out', type=Path, help='預設：同名的 .rknn')
    p.add_argument('--imgsz', type=int, default=640)
    p.add_argument('--platform', default='rk3588')
    p.add_argument('--fp16', action='store_true', help='不量化（比較慢，拿來比較 int8 掉了多少）')
    p.add_argument('--check', type=Path, help='轉完用模擬器跑這個資料夾的前幾張影像')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace')  # Windows 把輸出導到檔案時印不出中文也不要當掉
    if not args.fp16 and not args.calib:
        sys.exit('int8 量化要給 --calib（量化用的影像資料夾）')

    from rknn.api import RKNN

    out = args.out or args.onnx.with_suffix('.rknn')
    print(f'rknn-toolkit2 {metadata.version("rknn-toolkit2")}，{args.platform}，{"fp16" if args.fp16 else "int8"}')
    rknn = RKNN(verbose=False)
    # 輸入是 RGB uint8（NHWC），÷255 放進模型裡（跟 ultralytics 訓練時一樣）
    rknn.config(mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]], target_platform=args.platform)
    if rknn.load_onnx(model=str(args.onnx)) != 0:
        sys.exit('load_onnx 失敗')
    with tempfile.TemporaryDirectory() as tmp:
        dataset = None
        if not args.fp16:
            files = images_in(args.calib)
            random.Random(0).shuffle(files)
            lines = []
            for i, f in enumerate(files[:args.num]):
                inp, _ = letterbox(load_rgb(f), args.imgsz)
                path = Path(tmp) / f'calib_{i:04d}.png'
                cv2.imwrite(str(path), inp[..., ::-1])  # 存檔是 BGR；rknn 讀進來是 RGB
                lines.append(str(path))
            dataset = Path(tmp) / 'dataset.txt'
            dataset.write_text('\n'.join(lines) + '\n')
            print(f'量化用 {len(lines)} 張（{args.calib}）')
        if rknn.build(do_quantization=not args.fp16, dataset=str(dataset) if dataset else None) != 0:
            sys.exit('build 失敗')
    if rknn.export_rknn(str(out)) != 0:
        sys.exit('export_rknn 失敗')
    print(f'→ {out}（{out.stat().st_size / 1e6:.1f} MB）')

    if args.check:
        if rknn.init_runtime() != 0:  # 沒給 target = 電腦上的模擬器
            print('模擬器開不起來，跳過檢查（直接在 Pi 上用 eval_rknn.py 量）')
            return
        for f in images_in(args.check)[:5]:
            rgb = load_rgb(f)
            inp, lb = letterbox(rgb, args.imgsz)
            outs = rknn.inference(inputs=[inp[None]], data_format=['nhwc'])
            dets = postprocess(outs, output_format([o.shape for o in outs]), lb, args.imgsz,
                               (rgb.shape[1], rgb.shape[0]), DetectParams(conf_threshold=0.25))
            print(f'  {f.name}：{len(dets)} 個框 ' + ' '.join(f'[{d.cls} {d.score:.2f} ({d.u:.0f},{d.v:.0f})]'
                                                            for d in dets[:6]))
    rknn.release()


if __name__ == '__main__':
    main()
