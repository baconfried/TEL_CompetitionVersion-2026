"""training/ 裡不用 torch、ultralytics 的部分：檔名的場次、依場次切、標註檔的位置。"""

from pathlib import Path

import pytest

from extract_frames import check_session, frame_name
from split_by_session import choose_val, label_of, main as split_main, session_of


def test_session_of_extract_frames_names():
    assert session_of(frame_name('bo2-day1-am', 12)) == 'bo2-day1-am'
    assert session_of('tel-vision-20261101-101500_00003.jpg') == 'tel-vision-20261101-101500'


def test_session_of_roboflow_renamed():
    # Roboflow 匯出會改名成「原本的名字_jpg.rf.亂碼.jpg」
    assert session_of('bo2-day1-am_00012_jpg.rf.3f9a0c1b2d.jpg') == 'bo2-day1-am'
    assert session_of('lab-1030_00001_png.rf.ab12.PNG') == 'lab-1030'


def test_session_of_rejects_other_names():
    assert session_of('IMG_1234x.jpg') is None
    assert session_of('photo.jpg') is None


def test_check_session():
    assert check_session('bo2-day1') == 'bo2-day1'
    for bad in ('bo2_day1', 'bo2 day1', ''):
        with pytest.raises(ValueError):
            check_session(bad)


def test_choose_val_takes_last_sessions():
    counts = {'a': 100, 'b': 100, 'c': 30, 'd': 20}
    assert choose_val(counts, 0.2) == ['c', 'd']  # 50 / 250 = 20%
    assert choose_val({'a': 10, 'b': 90}, 0.2) == ['b']  # 至少一個場次，就算超過 20%
    with pytest.raises(ValueError):
        choose_val({'only': 50}, 0.2)


def test_label_of():
    assert label_of(Path('exp/train/images/a_00001.jpg')) == Path('exp/train/labels/a_00001.txt')
    assert label_of(Path('flat/a_00001.jpg')) == Path('flat/a_00001.txt')


def test_split_keeps_sessions_together(tmp_path):
    # Roboflow 隨機切的 train／valid／test：s1 被切到兩邊
    src = tmp_path / 'export'
    frame = 0
    for split, session, n in (('train', 's1', 3), ('valid', 's1', 2), ('train', 's2', 2), ('test', 's3', 1)):
        (src / split / 'images').mkdir(parents=True, exist_ok=True)
        (src / split / 'labels').mkdir(parents=True, exist_ok=True)
        for _ in range(n):
            frame += 1
            stem = f'{session}_{frame:05d}_jpg.rf.x{frame}'
            (src / split / 'images' / f'{stem}.jpg').write_bytes(b'')
            (src / split / 'labels' / f'{stem}.txt').write_text('1 0.5 0.5 0.1 0.1\n')
    out = tmp_path / 'dataset'
    split_main([str(src), '--out', str(out), '--val', 's2'])
    train = sorted(p.name.split('_')[0] for p in (out / 'images' / 'train').iterdir())
    val = sorted(p.name.split('_')[0] for p in (out / 'images' / 'val').iterdir())
    assert set(train) == {'s1', 's3'} and set(val) == {'s2'}
    assert len(train) == 6 and len(val) == 2
    assert len(list((out / 'labels' / 'val').iterdir())) == 2
    yaml = (out / 'data.yaml').read_text(encoding='utf-8')
    assert 'val: images/val' in yaml and '0: hole' in yaml and '1: tel' in yaml
