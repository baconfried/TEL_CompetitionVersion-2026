"""地圖產生器（field_map.py）：格子的位置、牆在哪、跟 maps/、config/、TEL-RIO 的 FieldConstants 一致。"""

import math
import re
import types
from pathlib import Path

import pytest

from tel_nav_bringup import field_map, field_spec
from tel_nav_bringup.field_map import FREE, OCCUPIED, UNKNOWN

PKG = Path(__file__).resolve().parents[1]
FIELD_CONSTANTS = Path(__file__).resolve().parents[4] / 'TEL-RIO/src/main/java/frc/robot/FieldConstants.java'


@pytest.fixture(scope='module')
def grid():
    return field_map.build_grid()


def spec_with(**overrides):
    values = {k: getattr(field_spec, k) for k in dir(field_spec) if k.isupper()}
    values.update(overrides)
    return types.SimpleNamespace(**values)


def test_maps_folder_matches_field_spec():
    bad = field_map.check_map(PKG / 'maps')
    assert not bad, f'maps/ 的 {bad} 跟 field_spec.py 不一致：在 src/tel_nav_bringup 底下跑 python -m tel_nav_bringup.field_map'


def test_wall_faces_land_on_cells(grid):
    # 牆的內面剛好是一排格子（AMCL 的位置算法），往裡面一格就是空的
    for y in (0.5, 2.0, 3.5):
        assert grid.value_at(0.0, y) == OCCUPIED
        assert grid.value_at(0.02, y) == FREE
    for x in (0.0, 2.5, 5.0):
        assert grid.value_at(x, 0.0) == OCCUPIED
        assert grid.value_at(x, 4.0) == OCCUPIED
    for x in (0.1, 2.5, 4.98):
        assert grid.value_at(x, 0.02) == FREE
        assert grid.value_at(x, 3.98) == FREE
    i, j = grid.index(0.0, 0.0)
    assert grid.position(i, j) == pytest.approx((0.0, 0.0), abs=1e-9)


def test_board_and_red_line(grid):
    fx = field_map.board_face_x()
    assert fx == pytest.approx(7.5 + field_spec.SCAN_HEIGHT / math.tan(math.radians(85.0)))
    assert grid.value_at(fx, 2.0) == OCCUPIED
    assert grid.value_at(fx - 0.03, 2.0) == FREE
    # 紅線（x = 5）不能畫成牆：紅線到九宮格板之間是空的
    for x in (4.9, 5.0, 5.1, 6.5):
        assert grid.value_at(x, 2.0) == FREE
    # 牆外、九宮格板後面不知道
    assert grid.value_at(2.0, -0.3) == UNKNOWN
    assert grid.value_at(-0.3, 2.0) == UNKNOWN
    assert grid.value_at(fx + 0.3, 2.0) == UNKNOWN
    assert grid.value_at(100.0, 2.0) is None


def test_start_poses_are_clear(grid):
    # 起始框的車中心是空的，離最近的障礙物至少半個車寬（0.25 m）
    occ = [grid.position(i, j) for j in range(grid.ny) for i in range(grid.nx)
           if grid.cells[j * grid.nx + i] == OCCUPIED]
    for name, (x, y, _) in field_spec.START_POSES.items():
        assert grid.value_at(x, y) == FREE, name
        d = min(math.hypot(x - ox, y - oy) for ox, oy in occ)
        assert d >= 0.25 - 1e-9, (name, d)


def test_operator_wall_gap():
    spec = spec_with(OPERATOR_WALL_GAPS=[(1.6, 2.4)])
    g = field_map.build_grid(spec)
    assert g.value_at(0.0, 1.5) == OCCUPIED
    assert g.value_at(0.0, 2.0) != OCCUPIED
    assert g.value_at(0.0, 2.5) == OCCUPIED
    names = [n for n, _ in field_map.obstacle_boxes(spec)]
    assert names.count('操作區那側的隔板') == 2
    assert field_map.build_grid(spec_with(OPERATOR_WALL=False)).value_at(0.0, 2.0) != OCCUPIED


def test_box_edges_between_cells_do_not_grow():
    # 邊剛好在兩格中間（0.45、0.55）：0.10 m 寬的柱子佔 5 格，不會變 6 格
    g = field_map.build_grid(spec_with(TRUSS_POSTS=[(1.45, 1.45, 1.55, 1.55)]))
    cells = [(i, j) for j in range(g.ny) for i in range(g.nx) if g.cells[j * g.nx + i] == OCCUPIED
             and 1.3 < g.position(i, j)[0] < 1.7 and 1.3 < g.position(i, j)[1] < 1.7]
    assert len(cells) == 25


def test_bad_box_rejected():
    with pytest.raises(ValueError):
        field_map.obstacle_boxes(spec_with(EXTRA_BOXES=[(1.0, 1.0, 0.5, 1.5)]))


def test_pgm_and_yaml(grid):
    data = grid.pgm_bytes()
    header = f'P5\n{grid.nx} {grid.ny}\n255\n'.encode()
    assert data.startswith(header) and len(data) == len(header) + grid.nx * grid.ny
    # 影像第一列是 y 最大
    top = data[len(header):len(header) + grid.nx]
    assert top == bytes(grid.cells[(grid.ny - 1) * grid.nx:])
    text = grid.yaml_text('field.pgm')
    assert 'resolution: 0.02\n' in text and 'origin: [-0.5, -0.5, 0.0]\n' in text
    # map_server：205 要落在「不知道」（free_thresh < 0.196 < occupied_thresh）
    occ = (255 - UNKNOWN) / 255
    assert field_map.FREE_THRESH < occ < field_map.OCCUPIED_THRESH
    assert (255 - FREE) / 255 < field_map.FREE_THRESH
    assert (255 - OCCUPIED) / 255 > field_map.OCCUPIED_THRESH


def test_segments_cover_boxes():
    segs = field_map.obstacle_segments()
    assert len(segs) == 4 * len(field_map.obstacle_boxes())


def test_preview_has_walls(grid):
    lines = grid.preview().splitlines()
    assert lines and any('#' in ln for ln in lines) and any('.' in ln for ln in lines)


# ---------------- 跟其他檔案一致 ----------------
def _yaml_number(path, key):
    """簡單的 YAML 讀法（電腦上沒有 PyYAML）：找第一個「key: 數字」。"""
    m = re.search(rf'^\s*{key}:\s*(-?[0-9.]+)', Path(path).read_text(encoding='utf-8'), re.M)
    assert m, f'{path} 找不到 {key}'
    return float(m.group(1))


def test_lidar_mount_height_matches_scan_height():
    assert _yaml_number(PKG / 'config/lidar_mount.yaml', 'z') == pytest.approx(field_spec.SCAN_HEIGHT)


def test_amcl_initial_pose_is_right_start():
    text = (PKG / 'config/amcl.yaml').read_text(encoding='utf-8')
    block = text[text.index('initial_pose:'):]
    x, y, _ = field_spec.START_POSES['right']
    assert _yaml_number_in(block, 'x') == pytest.approx(x)
    assert _yaml_number_in(block, 'y') == pytest.approx(y)
    assert _yaml_number_in(block, 'yaw') == pytest.approx(0.0)


def _yaml_number_in(text, key):
    m = re.search(rf'^\s*{key}:\s*(-?[0-9.]+)', text, re.M)
    assert m, key
    return float(m.group(1))


@pytest.mark.skipif(not FIELD_CONSTANTS.is_file(), reason='沒有 TEL-RIO（Pi 上）')
def test_matches_field_constants():
    java = FIELD_CONSTANTS.read_text(encoding='utf-8')

    def const(name):
        m = re.search(rf'double {name} = ([0-9.]+);', java)
        assert m, f'FieldConstants.java 找不到 {name}'
        return float(m.group(1))

    assert const('workAreaDepth') == field_spec.WORK_AREA_DEPTH
    assert const('workAreaWidth') == field_spec.WORK_AREA_WIDTH
    assert const('boardTiltDeg') == field_spec.BOARD_TILT_DEG
    m = re.search(r'double boardX = redLineX \+ ([0-9.]+);', java)
    assert m and float(m.group(1)) == field_spec.BOARD_DISTANCE
    assert re.search(r'double redLineX = workAreaDepth;', java)
    assert re.search(r'double fieldCenterY = workAreaWidth / 2\.0;', java)
    m = re.search(r'rightStartPose = new Pose2d\(([0-9.]+), ([0-9.]+), Rotation2d\.kZero\)', java)
    assert m and (float(m.group(1)), float(m.group(2))) == field_spec.START_POSES['right'][:2]
    m = re.search(r'leftStartPose =\s*new Pose2d\(([0-9.]+), workAreaWidth - ([0-9.]+), Rotation2d\.kZero\)', java)
    assert m and (float(m.group(1)), field_spec.WORK_AREA_WIDTH - float(m.group(2))) == \
        field_spec.START_POSES['left'][:2]
