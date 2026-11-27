"""紅線的 keepout 遮罩產生器（純 Python）：field_spec.py＋nav_spec.py → Nav2 KeepoutFilter 用的 maps/keepout.pgm＋.yaml。

    python -m tel_nav_bringup.keepout_mask            重新產生（電腦：在 TEL-NAV/src/tel_nav_bringup 底下執行）
    python -m tel_nav_bringup.keepout_mask --check    只比對 maps/ 一不一致（不一致結束碼 1）
    Pi：ros2 run tel_nav_bringup make_keepout_mask --out 資料夾

做法跟 field_map.py 一樣（同一個 Grid、同樣的原點、解析度、大小，跟 field.pgm 一格對一格），maps/ 裡的檔案不要手改；
test_keepout_mask.py 會檢查它跟 field_spec.py、nav_spec.py 一致（改了忘了重新產生，pytest 會失敗）。

遮罩：0（keepout，costmap 變成不能走）＝ 車中心 x ≥ nav_spec.KEEPOUT_X 的格子（紅線往回退半對角線＋邊界，到地圖邊緣，
整個 y）；254（空的，不影響 costmap）＝ 其他。紅線沒有畫在 field.pgm（AMCL 會以為那裡有東西），只畫在這裡。
格子的範圍照 Nav2 costmap 的慣例（第 i 格是 origin + i × res 到 origin + (i+1) × res）：包含 KEEPOUT_X 的那一格就算
keepout，車中心到了 KEEPOUT_X 一定在 keepout 裡。
"""

import argparse
import math
import sys
from pathlib import Path

from . import field_map, field_spec, nav_spec
from .field_map import FREE, OCCUPIED

MASK_NAME = 'keepout'


def first_keepout_column(grid, keepout_x):
    """x ≥ keepout_x 的點落在哪一欄以後（Nav2 的 worldToMap：floor((x − origin) / res)）。"""
    return max(0, math.floor(round((keepout_x - grid.x0) / grid.res, 6)))


def build_mask(spec=field_spec, nav=nav_spec):
    base = field_map.build_grid(spec)  # 只拿原點、大小
    grid = field_map.Grid(base.x0, base.y0, base.nx, base.ny, base.res, fill=FREE)
    i0 = first_keepout_column(grid, nav.KEEPOUT_X)
    if i0 < grid.nx:
        row = bytes([OCCUPIED]) * (grid.nx - i0)
        for j in range(grid.ny):
            grid.cells[j * grid.nx + i0:(j + 1) * grid.nx] = row
    return grid


def is_keepout(grid, x, y):
    """世界座標 (x, y) 在 Nav2 的 costmap 裡是不是 keepout（用 costmap 的格子慣例）；超出地圖回傳 None。"""
    i = math.floor((x - grid.x0) / grid.res)
    j = math.floor((y - grid.y0) / grid.res)
    if not (0 <= i < grid.nx and 0 <= j < grid.ny):
        return None
    return grid.cells[j * grid.nx + i] == OCCUPIED


def mask_files(spec=field_spec, nav=nav_spec, name=MASK_NAME):
    grid = build_mask(spec, nav)
    body = grid.yaml_text(f'{name}.pgm').split('\n', 1)[1]  # 第一行是 field_map 的註解，換掉
    yaml = ('# 自動產生（tel_nav_bringup/keepout_mask.py，從 field_spec.py、nav_spec.py）：紅線的 keepout 遮罩（Nav2 的\n'
            '# KeepoutFilter），不要手改：改 nav_spec.py（或 field_spec.py）再重新產生\n' + body)
    return {f'{name}.pgm': grid.pgm_bytes(), f'{name}.yaml': yaml.encode('utf-8')}


def check_mask(out_dir, spec=field_spec, nav=nav_spec, name=MASK_NAME):
    bad = []
    for fname, data in mask_files(spec, nav, name).items():
        path = Path(out_dir) / fname
        if not path.is_file() or path.read_bytes() != data:
            bad.append(fname)
    return bad


def write_mask(out_dir, spec=field_spec, nav=nav_spec, name=MASK_NAME):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    paths = []
    for fname, data in mask_files(spec, nav, name).items():
        (out / fname).write_bytes(data)
        paths.append(out / fname)
    return paths


def main(argv=None):
    p = argparse.ArgumentParser(description='從 field_spec.py、nav_spec.py 產生紅線的 keepout 遮罩（pgm＋yaml）')
    p.add_argument('--out', default=str(field_map.DEFAULT_OUT), help=f'存到哪個資料夾（預設 {field_map.DEFAULT_OUT}）')
    p.add_argument('--check', action='store_true', help='只比對，不寫檔；不一致結束碼 1')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace')
    grid = build_mask()
    i0 = first_keepout_column(grid, nav_spec.KEEPOUT_X)
    print(f'keepout 遮罩 {grid.nx} × {grid.ny} 格（{grid.res} m/格）：車中心 x ≥ {nav_spec.KEEPOUT_X:.3f} m 不能去'
          f'（紅線 {nav_spec.RED_LINE_X} − 半對角線 {nav_spec.OUR_HALF_DIAGONAL:.3f} − 邊界 {nav_spec.KEEPOUT_MARGIN}），'
          f'從第 {i0} 欄（x ≥ {grid.x0 + i0 * grid.res:.2f}）開始')
    if args.check:
        bad = check_mask(args.out)
        if bad:
            print(f'{args.out} 的 {"、".join(bad)} 跟 field_spec.py、nav_spec.py 不一致（或沒有）：不加 --check 重新產生')
            return 1
        print(f'{args.out} 一致')
        return 0
    for path in write_mask(args.out):
        print(f'寫好 {path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
