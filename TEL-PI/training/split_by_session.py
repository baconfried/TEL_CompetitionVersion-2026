"""把標好的資料集依「場次」重新切成訓練集、驗證集（在電腦上跑）。

計畫書「YOLO 瞄準修正」：訓練集和驗證集要依拍攝場次切，不要隨機抽幀。同一場次的相鄰幾張幾乎一樣，隨機切的話
驗證集等於看過的照片，驗證分數會虛高。Roboflow 匯出時會自己隨機切（train／valid／test），這支把它們合在一起，
照檔名的場次重新切。

  python split_by_session.py roboflow_export --out dataset                  # 自動：最後幾個場次（約 20%）當驗證集
  python split_by_session.py roboflow_export --out dataset --val bo2-day2-pm # 指定哪些場次當驗證集

輸入：Roboflow 匯出的 YOLO 格式（YOLOv8／YOLO11，資料夾裡有 train/valid/test 的 images、labels），或任何
images/、labels/ 成對的資料夾。檔名要是 extract_frames.py 的「場次_編號.jpg」（Roboflow 會改成
「場次_編號_jpg.rf.亂碼.jpg」，一樣認得）。輸出：out/images/{train,val}、out/labels/{train,val}、out/data.yaml
（train.py 用）。沒有標註檔的影像當成「沒有洞」的背景照片（也有用：教模型不要亂框）。
"""

import argparse
import re
import shutil
import sys
from collections import defaultdict
from pathlib import Path

IMAGE_EXT = ('.jpg', '.jpeg', '.png')
NAMES = ('hole', 'tel')  # 類別 0：九宮格洞（40 cm）、1：TEL 洞（20 cm）；yolo_aim.yaml 的 hole_classes、tel_classes
_NAME = re.compile(r'^(?P<session>.+)_(?P<frame>\d+)(?:_(?:jpg|jpeg|png))?(?:\.rf\.[0-9A-Za-z]+)?\.(?:jpg|jpeg|png)$',
                   re.IGNORECASE)


def session_of(filename):
    """檔名 → 場次名稱；不是「場次_編號」的檔名回傳 None。"""
    m = _NAME.match(filename)
    return m.group('session') if m else None


def label_of(image):
    """images/xxx.jpg → labels/xxx.txt（YOLO 格式的慣例）。"""
    parts = list(image.parts)
    for i in range(len(parts) - 2, -1, -1):
        if parts[i] == 'images':
            parts[i] = 'labels'
            return Path(*parts).with_suffix('.txt')
    return image.with_suffix('.txt')


def choose_val(counts, val_frac):
    """自動選驗證集的場次：照名稱排序，從最後一個往前加，到影像數 ≥ val_frac 為止；訓練集至少留一個場次。"""
    sessions = sorted(counts)
    if len(sessions) < 2:
        raise ValueError('只有一個場次，沒辦法依場次切：至少要兩次錄影（不同時間、燈光）')
    total = sum(counts.values())
    val, n = [], 0
    for s in reversed(sessions[1:]):
        val.append(s)
        n += counts[s]
        if n >= val_frac * total:
            break
    return sorted(val)


def main(argv=None):
    p = argparse.ArgumentParser(description='依場次切訓練集、驗證集')
    p.add_argument('src', type=Path, help='Roboflow 匯出的資料夾（YOLO 格式）')
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--val', nargs='*', help='當驗證集的場次（沒給就自動選最後幾個，約 --val-frac）')
    p.add_argument('--val-frac', type=float, default=0.2)
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace')  # Windows 把輸出導到檔案時印不出中文也不要當掉

    images = sorted(f for f in args.src.rglob('*') if f.suffix.lower() in IMAGE_EXT and 'images' in f.parts)
    if not images:
        sys.exit(f'{args.src} 底下沒有 images/ 資料夾裡的影像')
    by_session, bad = defaultdict(list), []
    for f in images:
        s = session_of(f.name)
        (by_session[s].append(f) if s else bad.append(f.name))
    if bad:
        sys.exit(f'{len(bad)} 張的檔名不是「場次_編號」（例如 {bad[0]}）：用 extract_frames.py 抽的影像才有場次')
    counts = {s: len(v) for s, v in by_session.items()}
    val = sorted(args.val) if args.val else choose_val(counts, args.val_frac)
    unknown = set(val) - set(counts)
    if unknown:
        sys.exit(f'沒有這些場次：{sorted(unknown)}（有的是 {sorted(counts)}）')
    if set(val) == set(counts):
        sys.exit('全部場次都當驗證集了，訓練集至少要留一個')

    if args.out.exists():
        shutil.rmtree(args.out)
    n_boxes = defaultdict(lambda: defaultdict(int))
    for s, files in by_session.items():
        split = 'val' if s in val else 'train'
        for sub in ('images', 'labels'):
            (args.out / sub / split).mkdir(parents=True, exist_ok=True)
        for f in files:
            shutil.copy2(f, args.out / 'images' / split / f.name)
            lab = label_of(f)
            if lab.exists():
                shutil.copy2(lab, args.out / 'labels' / split / (f.stem + '.txt'))
                for line in lab.read_text().split('\n'):
                    if line.strip():
                        n_boxes[split][int(line.split()[0])] += 1
    yaml = (f'# split_by_session.py 產生的（{args.src}）；驗證集的場次：{", ".join(val)}\n'
            f'path: {args.out.resolve().as_posix()}\ntrain: images/train\nval: images/val\nnames:\n'
            + ''.join(f'  {i}: {n}\n' for i, n in enumerate(NAMES)))
    (args.out / 'data.yaml').write_text(yaml, encoding='utf-8')

    print(f'{"場次":24s} {"張數":>6s}  切到')
    for s in sorted(counts):
        print(f'{s:24s} {counts[s]:6d}  {"val" if s in val else "train"}')
    for split in ('train', 'val'):
        boxes = '、'.join(f'{NAMES[c] if c < len(NAMES) else c} {n}' for c, n in sorted(n_boxes[split].items()))
        print(f'{split}：{sum(counts[s] for s in counts if (s in val) == (split == "val"))} 張，框：{boxes or "沒有"}')
    print(f'→ {args.out / "data.yaml"}')


if __name__ == '__main__':
    main()
