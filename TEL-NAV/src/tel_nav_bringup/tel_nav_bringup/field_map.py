"""場地地圖產生器（純 Python，不用 ROS、numpy）：field_spec.py → map_server 用的 maps/field.pgm＋field.yaml。

    python -m tel_nav_bringup.field_map            重新產生 maps/（電腦：在 TEL-NAV/src/tel_nav_bringup 底下執行）
    python -m tel_nav_bringup.field_map --check    只比對 maps/ 跟 field_spec.py 一不一致（不一致結束碼 1）
    Pi：ros2 run tel_nav_bringup make_field_map --out 資料夾

maps/ 裡的檔案是產生出來的，不要手改；test_field_map.py 會檢查它跟 field_spec.py 一致（改了 field_spec.py 忘了重新
產生，pytest 會失敗）。

格子：0 = 有東西（牆、板子、柱子），254 = 空的（作業區、紅線到九宮格板之間），205 = 不知道（其他）。
第 i 格的位置 = origin + i × resolution，跟 AMCL 的算法一樣（AMCL 把它當格子的中心）；所以牆的內面剛好落在一排格子
上，AMCL 看到的牆不會偏。ROS 的慣例是格子的角落，Nav2 的 costmap 看到的障礙物會往 +x、+y 偏半格（1 cm），不影響。
"""

import argparse
import math
import sys
from pathlib import Path

from . import field_spec

OCCUPIED, FREE, UNKNOWN = 0, 254, 205
# map_server（trinary）：佔用率 = (255 − 像素) / 255；205 是 0.196，free_thresh 要比它小才會被當成「不知道」
OCCUPIED_THRESH = 0.65
FREE_THRESH = 0.10
MAP_NAME = 'field'
DEFAULT_OUT = Path(__file__).resolve().parent.parent / 'maps'
_EPS = 1e-6


def board_face_x(spec=field_spec):
    """九宮格板在掃描高度的 x：板子往後仰，比底邊後退「高度 ÷ tan(傾斜角)」。"""
    return (spec.WORK_AREA_DEPTH + spec.BOARD_DISTANCE
            + spec.SCAN_HEIGHT / math.tan(math.radians(spec.BOARD_TILT_DEG)))


def obstacle_boxes(spec=field_spec):
    """LiDAR 掃描高度看得到的東西：[(名稱, (x0, y0, x1, y1))]，都是跟座標軸平行的長方形。"""
    t, w = spec.WALL_THICKNESS, spec.WORK_AREA_WIDTH
    xs0, xs1 = spec.SIDE_WALL_X
    boxes = [
        ('右邊的牆', (xs0, -t, xs1, 0.0)),
        ('左邊的牆', (xs0, w, xs1, w + t)),
    ]
    if spec.OPERATOR_WALL:
        y = -t
        for g0, g1 in sorted(spec.OPERATOR_WALL_GAPS) + [(w + t, w + t)]:
            if g0 > y:
                boxes.append(('操作區那側的隔板', (-t, y, 0.0, g0)))
            y = max(y, g1)
    fx = board_face_x(spec)
    half = spec.BOARD_WIDTH / 2.0
    boxes.append(('九宮格板', (fx, spec.FIELD_CENTER_Y - half, fx + spec.BOARD_DEPTH, spec.FIELD_CENTER_Y + half)))
    boxes += [('Truss 柱', tuple(b)) for b in spec.TRUSS_POSTS]
    boxes += [('其他', tuple(b)) for b in spec.EXTRA_BOXES]
    for name, (x0, y0, x1, y1) in boxes:
        if not (x0 <= x1 and y0 <= y1):
            raise ValueError(f'{name} 的範圍不對（要 x0 ≤ x1、y0 ≤ y1）：{(x0, y0, x1, y1)}')
    return boxes


def free_boxes(spec=field_spec):
    """空的地方：作業區，和紅線到九宮格板之間（LiDAR 看得穿；車子不能過紅線是 Nav2 的事）。"""
    return [(0.0, 0.0, spec.WORK_AREA_DEPTH, spec.WORK_AREA_WIDTH),
            (spec.WORK_AREA_DEPTH, 0.0, board_face_x(spec), spec.WORK_AREA_WIDTH)]


def obstacle_segments(spec=field_spec):
    """每個長方形的四個邊 [(x0, y0, x1, y1)]（合成掃描 scan_sim.py 用）。"""
    segs = []
    for _, (x0, y0, x1, y1) in obstacle_boxes(spec):
        segs += [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]
    return segs


class Grid:
    """佔用格子地圖。cells[j * nx + i]：第 i 欄（x）、第 j 列（y，0 在最下面），位置 (x0 + i·res, y0 + j·res)。"""

    def __init__(self, x0, y0, nx, ny, res, fill=UNKNOWN):
        self.x0, self.y0, self.nx, self.ny, self.res = x0, y0, nx, ny, res
        self.cells = bytearray([fill]) * (nx * ny)

    def index(self, x, y):
        """世界座標 → 格子 (i, j)，跟 AMCL 一樣四捨五入到最近的格子；超出地圖回傳 None。"""
        i = math.floor((x - self.x0) / self.res + 0.5)
        j = math.floor((y - self.y0) / self.res + 0.5)
        return (i, j) if 0 <= i < self.nx and 0 <= j < self.ny else None

    def position(self, i, j):
        return self.x0 + i * self.res, self.y0 + j * self.res

    def value_at(self, x, y):
        ij = self.index(x, y)
        return None if ij is None else self.cells[ij[1] * self.nx + ij[0]]

    def _range(self, a0, a1, origin, n):
        """位置在 (a0 − res/2, a1 + res/2) 裡的格子（開區間：長方形的邊剛好在兩格中間時不會多一格）。"""
        lo = math.floor(round((a0 - origin) / self.res - 0.5, 6)) + 1
        hi = math.ceil(round((a1 - origin) / self.res + 0.5, 6)) - 1
        return range(max(lo, 0), min(hi, n - 1) + 1)

    def fill_box(self, box, value):
        x0, y0, x1, y1 = box
        cols = self._range(x0, x1, self.x0, self.nx)
        if not cols:
            return
        row = bytes([value]) * len(cols)
        for j in self._range(y0, y1, self.y0, self.ny):
            start = j * self.nx + cols.start
            self.cells[start:start + len(cols)] = row

    def count(self, value):
        return self.cells.count(value)

    def pgm_bytes(self):
        """P5（binary）PGM；影像的第一列是地圖最上面（y 最大）。"""
        rows = [bytes(self.cells[j * self.nx:(j + 1) * self.nx]) for j in range(self.ny - 1, -1, -1)]
        return f'P5\n{self.nx} {self.ny}\n255\n'.encode('ascii') + b''.join(rows)

    def yaml_text(self, image):
        return (
            '# 自動產生（tel_nav_bringup/field_map.py，從 field_spec.py），不要手改：改 field_spec.py 再重新產生\n'
            f'image: {image}\n'
            'mode: trinary\n'
            f'resolution: {_fmt(self.res)}\n'
            f'origin: [{_fmt(self.x0)}, {_fmt(self.y0)}, 0.0]\n'
            'negate: 0\n'
            f'occupied_thresh: {_fmt(OCCUPIED_THRESH)}\n'
            f'free_thresh: {_fmt(FREE_THRESH)}\n')

    def preview(self, step=0.25):
        """文字預覽（每個字 step m）：# 有東西、. 空的、空白 不知道。最上面一列是 y 最大（左邊的牆）。"""
        k = max(1, round(step / self.res))
        lines = []
        for j in range(self.ny - 1, -1, -k):
            line = []
            for i in range(0, self.nx, k):
                block = [self.cells[jj * self.nx + ii] for jj in range(max(j - k + 1, 0), j + 1)
                         for ii in range(i, min(i + k, self.nx))]
                line.append('#' if OCCUPIED in block else '.' if FREE in block else ' ')
            lines.append(''.join(line).rstrip())
        return '\n'.join(lines)


def _fmt(v):
    v = round(v, 6)
    return repr(0.0 if v == 0 else v)


def build_grid(spec=field_spec):
    boxes = obstacle_boxes(spec)
    res, m = spec.RESOLUTION, spec.MARGIN
    x0, y0 = -m, -m
    x1 = max([b[2] for _, b in boxes] + [spec.WORK_AREA_DEPTH]) + m
    y1 = max([b[3] for _, b in boxes] + [spec.WORK_AREA_WIDTH]) + m
    nx = math.floor(round((x1 - x0) / res, 6)) + 1
    ny = math.floor(round((y1 - y0) / res, 6)) + 1
    grid = Grid(x0, y0, nx, ny, res)
    for box in free_boxes(spec):
        grid.fill_box(box, FREE)
    for _, box in boxes:
        grid.fill_box(box, OCCUPIED)
    return grid


def map_files(spec=field_spec, name=MAP_NAME):
    """{檔名: 內容（bytes）}"""
    grid = build_grid(spec)
    return {f'{name}.pgm': grid.pgm_bytes(), f'{name}.yaml': grid.yaml_text(f'{name}.pgm').encode('utf-8')}


def check_map(out_dir, spec=field_spec, name=MAP_NAME):
    """out_dir 裡的地圖跟 field_spec 產生的一不一致：回傳不一致（或沒有）的檔名。"""
    bad = []
    for fname, data in map_files(spec, name).items():
        path = Path(out_dir) / fname
        if not path.is_file() or path.read_bytes() != data:
            bad.append(fname)
    return bad


def write_map(out_dir, spec=field_spec, name=MAP_NAME):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    paths = []
    for fname, data in map_files(spec, name).items():
        (out / fname).write_bytes(data)
        paths.append(out / fname)
    return paths


def main(argv=None):
    p = argparse.ArgumentParser(description='從 field_spec.py 產生 map_server 用的地圖（pgm＋yaml）')
    p.add_argument('--out', default=str(DEFAULT_OUT), help=f'存到哪個資料夾（預設 {DEFAULT_OUT}）')
    p.add_argument('--check', action='store_true', help='只比對，不寫檔；不一致結束碼 1')
    args = p.parse_args(argv)
    sys.stdout.reconfigure(errors='replace')
    grid = build_grid()
    print(f'地圖 {grid.nx} × {grid.ny} 格（{grid.res} m/格），原點 ({grid.x0}, {grid.y0})；'
          f'有東西 {grid.count(OCCUPIED)}、空的 {grid.count(FREE)}、不知道 {grid.count(UNKNOWN)} 格')
    for name, (x0, y0, x1, y1) in obstacle_boxes():
        print(f'  {name}：x {x0:.3f}～{x1:.3f}，y {y0:.3f}～{y1:.3f}')
    if args.check:
        bad = check_map(args.out)
        if bad:
            print(f'{args.out} 的 {"、".join(bad)} 跟 field_spec.py 不一致（或沒有）：不加 --check 重新產生')
            return 1
        print(f'{args.out} 跟 field_spec.py 一致')
        return 0
    print(grid.preview())
    for path in write_map(args.out):
        print(f'寫好 {path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
