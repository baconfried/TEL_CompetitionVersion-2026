"""從 rosbag 抽出要標註的影像（在電腦上跑，不用裝 ROS）。

record_bag.sh --images 錄的 bag（Pi 的 ~/bags/tel-vision_日期-時間/，搬到電腦）裡有壓縮過的彩色影像
（/camera/camera/color/image_raw/compressed，JPEG）。每隔 --every 秒抽一張，存成「場次_編號.jpg」：場次名稱是切
訓練／驗證集的依據（split_by_session.py），同一次錄影（同一個 bag）就是同一個場次。

  python extract_frames.py ~/bags/tel-vision_20261101-101500 --out frames --session bo2-day1-am --every 0.5

--session 沒給就用 bag 資料夾的名稱。場次名稱只能用英文、數字、-（不要用 _，也不要用空白）。
要 pip install mcap mcap-ros2-support（requirements-train.txt 有）。
"""

import argparse
import csv
import re
import sys
from pathlib import Path

TOPIC = '/camera/camera/color/image_raw/compressed'


def frame_name(session, index):
    """影像的檔名：場次_五位數編號.jpg（split_by_session.py 用最後一個 _ 前面當場次）。"""
    return f'{session}_{index:05d}.jpg'


def check_session(session):
    if not re.fullmatch(r'[A-Za-z0-9-]+', session):
        raise ValueError(f'場次名稱「{session}」只能用英文、數字、-（不要用 _ 或空白）')
    return session


def main(argv=None):
    p = argparse.ArgumentParser(description='從 rosbag（mcap）抽出影像')
    p.add_argument('bag', type=Path, help='bag 的資料夾（裡面有 .mcap）或 .mcap 檔')
    p.add_argument('--out', type=Path, required=True, help='存到哪個資料夾')
    p.add_argument('--session', help='場次名稱（預設：bag 資料夾的名稱，_ 換成 -）')
    p.add_argument('--every', type=float, default=0.5, help='每隔幾秒抽一張（太密的話相鄰幾張幾乎一樣）')
    p.add_argument('--topic', default=TOPIC)
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace')  # Windows 把輸出導到檔案時印不出中文也不要當掉

    from mcap.reader import make_reader
    from mcap_ros2.decoder import DecoderFactory

    files = sorted(args.bag.glob('*.mcap')) if args.bag.is_dir() else [args.bag]
    if not files:
        sys.exit(f'{args.bag} 裡沒有 .mcap')
    bag_dir = args.bag if args.bag.is_dir() else args.bag.parent
    session = check_session(args.session or bag_dir.name.replace('_', '-'))
    args.out.mkdir(parents=True, exist_ok=True)
    rows, last, index, seen = [], None, 0, 0
    for f in files:
        with open(f, 'rb') as fh:
            reader = make_reader(fh, decoder_factories=[DecoderFactory()])
            for _, _, message, msg in reader.iter_decoded_messages(topics=[args.topic]):
                seen += 1
                t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                if last is not None and t - last < args.every:
                    continue
                if 'jpeg' not in msg.format and 'jpg' not in msg.format:
                    sys.exit(f'影像格式是 {msg.format}，這支只處理 JPEG')
                last = t
                index += 1
                name = frame_name(session, index)
                (args.out / name).write_bytes(bytes(msg.data))
                rows.append((name, f'{t:.3f}'))
    with open(args.out / f'{session}_frames.csv', 'w', newline='', encoding='utf-8') as fh:
        csv.writer(fh).writerows([('file', 'stamp')] + rows)
    print(f'{session}：{seen} 張影像，抽了 {index} 張到 {args.out}（每 {args.every} 秒一張）')


if __name__ == '__main__':
    main()
