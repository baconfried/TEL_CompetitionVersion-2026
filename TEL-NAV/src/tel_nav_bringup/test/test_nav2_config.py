"""第 4 部分 Nav2 的設定（config/nav2.yaml、behavior_trees/navigate_tel.xml、launch）：前後一致、照計畫書、跟 nav_spec.py、
TEL-RIO 的常數、nav_bridge 的速度指令 topic 對得上。電腦上沒有 PyYAML：用下面的 load_yaml_lite 讀（只支援 nav2.yaml 用到的
寫法：縮排的 mapping、純量、[...] 清單）。"""

import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from tel_nav_bringup import nav_spec

PKG = Path(__file__).resolve().parents[1]
SRC = PKG.parent
TEL_RIO = Path(__file__).resolve().parents[4] / 'TEL-RIO/src/main/java/frc/robot'


# ---------------- 簡單的 YAML 讀法 ----------------
def _strip_comment(line):
    quote = None
    for i, ch in enumerate(line):
        if quote:
            if ch == quote:
                quote = None
        elif ch in '"\'':
            quote = ch
        elif ch == '#':
            return line[:i]
    return line


def _split_flow(s):
    items, depth, cur, quote = [], 0, '', None
    for ch in s:
        if quote:
            cur += ch
            if ch == quote:
                quote = None
            continue
        if ch in '"\'':
            quote = ch
        elif ch == '[':
            depth += 1
        elif ch == ']':
            depth -= 1
        elif ch == ',' and depth == 0:
            items.append(cur)
            cur = ''
            continue
        cur += ch
    if cur.strip():
        items.append(cur)
    return items


def _scalar(s):
    s = s.strip()
    if s.startswith('[') and s.endswith(']'):
        return [_scalar(v) for v in _split_flow(s[1:-1])]
    if len(s) >= 2 and s[0] == s[-1] and s[0] in '"\'':
        return s[1:-1]
    if s in ('true', 'True'):
        return True
    if s in ('false', 'False'):
        return False
    try:
        return int(s)
    except ValueError:
        pass
    try:
        return float(s)
    except ValueError:
        return s


def load_yaml_lite(text):
    lines = [ln.rstrip() for ln in (_strip_comment(raw) for raw in text.splitlines()) if ln.strip()]
    joined, buf = [], None
    for line in lines:
        if buf is not None:
            buf += ' ' + line.strip()
            if buf.count('[') <= buf.count(']'):
                joined.append(buf)
                buf = None
        elif line.count('[') > line.count(']'):
            buf = line
        else:
            joined.append(line)
    root = {}
    stack = [(-1, root)]
    for line in joined:
        indent = len(line) - len(line.lstrip(' '))
        key, _, rest = line.strip().partition(':')
        while stack[-1][0] >= indent:
            stack.pop()
        parent = stack[-1][1]
        if rest.strip() == '':
            parent[key] = {}
            stack.append((indent, parent[key]))
        else:
            parent[key] = _scalar(rest)
    return root


def test_yaml_lite():
    y = load_yaml_lite('a:\n  b: 1  # x\n  c: "s#t"\n  d: [1.5, -2, "x"]\n  e:\n    f: true\n  g: ["a",\n      "b"]\nh: 0.5\n')
    assert y == {'a': {'b': 1, 'c': 's#t', 'd': [1.5, -2, 'x'], 'e': {'f': True}, 'g': ['a', 'b']}, 'h': 0.5}


@pytest.fixture(scope='module')
def nav2():
    return load_yaml_lite((PKG / 'config/nav2.yaml').read_text(encoding='utf-8'))


def params(nav2, node):
    d = nav2[node]
    if 'ros__parameters' not in d:  # costmap：global_costmap: global_costmap: ros__parameters
        d = d[node]
    return d['ros__parameters']


def parse_footprint(text):
    return [tuple(p) for p in _scalar(text)]


# ---------------- 計畫書的數字 ----------------
def test_mppi_follows_plan(nav2):
    c = params(nav2, 'controller_server')
    m = c['FollowPath']
    assert m['plugin'] == 'nav2_mppi_controller::MPPIController'
    assert m['motion_model'] == 'Omni'
    assert c['controller_frequency'] == 20.0
    assert m['model_dt'] == pytest.approx(1.0 / c['controller_frequency'])  # model_dt 要跟控制週期對上
    assert m['batch_size'] == 1000
    assert m['time_steps'] * m['model_dt'] == pytest.approx(2.8)
    # 起始值：vx／vy 1.5、wz 3.0、ax 3.0（分段往上調時一起改，見 nav2.yaml 開頭）
    assert m['vx_max'] == m['vy_max'] == 1.5
    assert m['vx_min'] == -m['vx_max']  # 全向車往哪個方向都一樣快
    assert m['wz_max'] == 3.0
    assert m['ax_max'] == m['ay_max'] == 3.0 and m['ax_min'] == m['ay_min'] == -3.0
    # roboRIO 執行 Nav2 指令時還會再限一次，MPPI 不能比它快
    assert m['vx_max'] <= nav_spec.NAV_MAX_LINEAR_SPEED and m['wz_max'] <= nav_spec.NAV_MAX_ANGULAR_SPEED
    # MPPI 看得到整段預測
    assert m['prune_distance'] >= m['vx_max'] * m['time_steps'] * m['model_dt']
    # 全向車：不用只適合差速車的 critic
    assert not {'PreferForwardCritic', 'PathAngleCritic', 'TwirlingCritic'} & set(m['critics'])
    for critic in m['critics']:
        assert m[critic]['enabled'] is True, critic
    assert m['CostCritic']['consider_footprint'] is True
    # 每圈重新產生抖動：false 時整趟用同一組（種子固定，開機後第一趟每次都一樣），11/12 左邊起始框出發一路轉車頭、慢到 0.26 m/s
    assert m['regenerate_noises'] is True
    # 全向車：y 的門檻不能是預設的 0.5（會把慢的橫移當成 0）
    assert c['min_y_velocity_threshold'] <= 0.01 and c['min_x_velocity_threshold'] <= 0.01
    # 到點容許 0.1 m
    gc = c[c['goal_checker_plugins'][0]]
    assert gc['xy_goal_tolerance'] == 0.1
    assert len(c['controller_plugins']) == 1 and len(c['goal_checker_plugins']) == 1
    assert len(c['progress_checker_plugins']) == 1


def test_velocity_smoother_matches_mppi(nav2):
    m = params(nav2, 'controller_server')['FollowPath']
    v = params(nav2, 'velocity_smoother')
    assert v['max_velocity'] == [m['vx_max'], m['vy_max'], m['wz_max']]
    assert v['min_velocity'] == [m['vx_min'], -m['vy_max'], -m['wz_max']]
    assert v['max_velocity'][1] != 0  # 預設 0：swerve 會不能橫移
    assert v['max_accel'][:2] == [m['ax_max'], m['ay_max']] == [3.0, 3.0]
    assert v['max_decel'] == [-a for a in v['max_accel']]
    assert v['feedback'] == 'OPEN_LOOP'
    assert v['smoothing_frequency'] >= params(nav2, 'controller_server')['controller_frequency']
    # controller 當掉時 velocity_smoother 會一直重發最後的速度（每筆時間都是新的，roboRIO 照開）：不能比 roboRIO 的
    # 指令逾時久（11/10 --kill controller_server 時車子盲開撞上對手）
    assert v['velocity_timeout'] <= nav_spec.NAV_COMMAND_TIMEOUT


def test_cmd_vel_chain_reaches_nav_bridge(nav2):
    """controller → /cmd_vel_nav → velocity_smoother → /cmd_vel（Twist）→ nav_bridge（cmd_vel_topic、cmd_vel_stamped 的預設）。"""
    launch = (PKG / 'launch/nav.launch.py').read_text(encoding='utf-8')
    ctrl = launch[launch.index("executable='controller_server'"):]
    assert "remappings=[('cmd_vel', 'cmd_vel_nav'), ('/scan_obstacles', mark_topic)]" in ctrl[:ctrl.index('Node(')]
    smoother = launch[launch.index("executable='velocity_smoother'"):]
    assert "remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]" in smoother[:smoother.index('Node(')]
    bridge = (SRC / 'tel_nav_bridge/tel_nav_bridge/nav_bridge.py').read_text(encoding='utf-8')
    assert "declare_parameter('cmd_vel_topic', '/cmd_vel')" in bridge
    assert "declare_parameter('cmd_vel_stamped', False)" in bridge
    # 兩個都發 Twist（不是 TwistStamped）
    assert params(nav2, 'velocity_smoother')['enable_stamped_cmd_vel'] is False
    assert params(nav2, 'controller_server')['enable_stamped_cmd_vel'] is False
    # nav_bridge 送目標的 action 名稱 = bt_navigator 的 navigate_to_pose
    assert "declare_parameter('nav2_action', 'navigate_to_pose')" in bridge
    assert params(nav2, 'bt_navigator')['navigators'] == ['navigate_to_pose']


def test_costmaps(nav2):
    filter_info = params(nav2, 'costmap_filter_info_server')
    mask = params(nav2, 'filter_mask_server')
    # costmap 照 filter info 裡的名稱訂閱遮罩：要是絕對的名稱（相對的會變成 /global_costmap/...）
    assert filter_info['type'] == 0 and filter_info['mask_topic'] == '/' + mask['topic_name'].lstrip('/')
    assert filter_info['base'] == 0.0 and filter_info['multiplier'] == 1.0
    m = params(nav2, 'controller_server')['FollowPath']
    for name in ('global_costmap', 'local_costmap'):
        c = params(nav2, name)
        assert parse_footprint(c['footprint']) == [tuple(p) for p in nav_spec.FOOTPRINT], name
        assert c['footprint_padding'] == 0.0
        assert c['robot_base_frame'] == 'base_link'
        infl = c['inflation_layer']
        assert infl['inflation_radius'] == pytest.approx(nav_spec.INFLATION_RADIUS, abs=0.001), name
        ol = c['obstacle_layer']
        assert ol['observation_sources'] == 'scan_mark scan_clear'
        # 標記只用扣掉地圖上的點的 /scan_obstacles（牆的雜訊不標），清除用整份 /scan_filtered
        mark, clear = ol['scan_mark'], ol['scan_clear']
        assert (mark['topic'], mark['marking'], mark['clearing']) == ('/scan_obstacles', True, False), name
        assert (clear['topic'], clear['marking'], clear['clearing']) == ('/scan_filtered', False, True), name
        assert mark['data_type'] == clear['data_type'] == 'LaserScan'
        assert c['static_layer']['map_topic'] == '/map'
        assert c['filters'] == ['keepout_filter']
        k = c['keepout_filter']
        assert k['plugin'] == 'nav2_costmap_2d::KeepoutFilter' and k['enabled'] is True
        assert k['filter_info_topic'].lstrip('/') == filter_info['filter_info_topic']
        # 開機時等 TF 等到 roboRIO、AMCL 好了為止
        assert c['initial_transform_timeout'] >= 3600
    g, local = params(nav2, 'global_costmap'), params(nav2, 'local_costmap')
    assert g['global_frame'] == 'map' and g['rolling_window'] is False
    assert local['global_frame'] == 'map' and local['rolling_window'] is True
    # local costmap 要包得住 MPPI 整段預測（車子在中間）
    horizon = m['vx_max'] * m['time_steps'] * m['model_dt']
    assert min(local['width'], local['height']) / 2 >= horizon
    # Theta*：場地外（不知道）不能走
    p = params(nav2, 'planner_server')
    assert p[p['planner_plugins'][0]]['plugin'] == 'nav2_theta_star_planner::ThetaStarPlanner'
    assert p[p['planner_plugins'][0]]['allow_unknown'] is False and g['track_unknown_space'] is True


def test_lifecycle(nav2):
    launch = (PKG / 'launch/nav.launch.py').read_text(encoding='utf-8')
    m = re.search(r"NAV2_NODES = (\[[^\]]*\])", launch)
    assert m
    nodes = [s.strip().strip("'") for s in m.group(1).strip('[]').split(',')]
    lm = params(nav2, 'lifecycle_manager_navigation')
    assert lm['node_names'] == nodes
    assert lm['bond_timeout'] == 0.0  # bond 會卡死（amcl.yaml），當掉重開交給 lifecycle_watchdog
    assert lm['autostart'] is True
    for n in nodes:
        assert f"name='{n}'" in launch, n
        assert n in nav2, n
    # 地圖、costmap filter 先開，bt_navigator 最後（它要 planner、controller 的 action server）
    assert nodes[-1] == 'bt_navigator'
    assert nodes.index('filter_mask_server') < nodes.index('controller_server')


def test_behavior_tree(nav2):
    tree = ET.parse(PKG / 'behavior_trees/navigate_tel.xml').getroot()
    assert tree.get('BTCPP_format') == '4'
    main = tree.get('main_tree_to_execute')
    assert [bt.get('ID') for bt in tree.findall('BehaviorTree')] == [main]
    tags = {el.tag for el in tree.iter()} - {'root', 'BehaviorTree'}
    # 不原地轉、不倒退、沒有恢復行為：失敗就回報
    allowed = {'PipelineSequence', 'RateController', 'Fallback', 'ReactiveSequence', 'Sequence', 'Inverter',
               'GlobalUpdatedGoal', 'GoalUpdatedController', 'PathExpiringTimer', 'IsPathValid', 'Script',
               'ScriptCondition', 'ComputePathToPose', 'FollowPath'}
    assert tags <= allowed, tags - allowed
    # 途中重新規劃失敗：只有「這個目標規劃成功過、舊路徑還能走」才照舊路徑開；每個新目標開始時 have_path 設回 false
    reset = tree.find(".//GoalUpdatedController/Script")
    assert reset is not None and reset.get('code').replace(' ', '') == 'have_path:=false'
    keep = tree.find(".//Sequence[@name='KeepOldPathIfReplanFailed']")
    assert [c.tag for c in keep] == ['ScriptCondition', 'IsPathValid']
    plan_seq = tree.find(".//Sequence[@name='Plan']")
    assert [c.tag for c in plan_seq] == ['ComputePathToPose', 'Script']
    assert plan_seq[1].get('code').replace(' ', '') == 'have_path:=true'
    assert tree.find(".//ReactiveSequence[@name='KeepCurrentPath']")[0].tag == 'ScriptCondition'
    c = params(nav2, 'controller_server')
    p = params(nav2, 'planner_server')
    bt = params(nav2, 'bt_navigator')
    (plan,) = tree.iter('ComputePathToPose')
    (follow,) = tree.iter('FollowPath')
    assert plan.get('planner_id') in p['planner_plugins']
    assert follow.get('controller_id') in c['controller_plugins']
    assert follow.get('goal_checker_id') in c['goal_checker_plugins']
    assert follow.get('progress_checker_id') in c['progress_checker_plugins']
    assert {plan.get('error_code_id').strip('{}'), follow.get('error_code_id').strip('{}')} == set(bt['error_code_names'])
    launch = (PKG / 'launch/nav.launch.py').read_text(encoding='utf-8')
    assert "'behavior_trees', 'navigate_tel.xml'" in launch


# ---------------- 跟 TEL-RIO 一樣 ----------------
def _java_double(path, name):
    m = re.search(rf'double {name} =\s*([0-9.]+);', path.read_text(encoding='utf-8'))
    assert m, f'{path.name} 找不到 {name}'
    return float(m.group(1))


@pytest.mark.skipif(not TEL_RIO.is_dir(), reason='沒有 TEL-RIO（Pi 上）')
def test_matches_tel_rio():
    drive = TEL_RIO / 'subsystems/drive/DriveConstants.java'
    guard = TEL_RIO / 'util/OpponentGuard.java'
    auto = TEL_RIO / 'auto/AutoConstants.java'
    field = TEL_RIO / 'FieldConstants.java'
    assert _java_double(drive, 'halfFrameLength') == nav_spec.HALF_FRAME_LENGTH
    assert _java_double(drive, 'halfFrameWidth') == nav_spec.HALF_FRAME_WIDTH
    assert _java_double(guard, 'opponentHalfDiagonalMeters') == nav_spec.OPPONENT_HALF_DIAGONAL
    assert _java_double(guard, 'marginMeters') == nav_spec.OPPONENT_MARGIN
    g = guard.read_text(encoding='utf-8')
    assert re.search(r'ourHalfDiagonalMeters =\s*Math\.hypot\(DriveConstants\.halfFrameLength, DriveConstants\.halfFrameWidth\)', g)
    assert 'return opponentHalfDiagonalMeters + marginMeters + ourHalfDiagonalMeters;' in g
    assert _java_double(auto, 'navGoalSetbackMeters') == nav_spec.NAV_GOAL_SETBACK
    assert _java_double(auto, 'handoverDistanceMeters') == nav_spec.HANDOVER_DISTANCE
    assert _java_double(auto, 'navCommandTimeoutSec') == nav_spec.NAV_COMMAND_TIMEOUT
    assert _java_double(auto, 'navFirstCommandTimeoutSec') == nav_spec.NAV_FIRST_COMMAND_TIMEOUT
    assert _java_double(auto, 'navMaxLinearSpeed') == nav_spec.NAV_MAX_LINEAR_SPEED
    assert _java_double(auto, 'navMaxAngularSpeed') == nav_spec.NAV_MAX_ANGULAR_SPEED
    assert _java_double(field, 'shootingSetback') == nav_spec.SHOOTING_SETBACK
    assert _java_double(field, 'columnSpacing') == nav_spec.COLUMN_SPACING
    assert _java_double(field, 'backupSetbackMeters') == nav_spec.BACKUP_SETBACK
    assert _java_double(field, 'backupOutwardMeters') == nav_spec.BACKUP_OUTWARD
    assert re.search(r'double redLineX = workAreaDepth;', field.read_text(encoding='utf-8'))


def test_derived_values():
    assert nav_spec.OUR_HALF_DIAGONAL == pytest.approx(math.hypot(0.25, 0.25))
    assert nav_spec.SAFE_CENTER_DISTANCE == pytest.approx(0.9036, abs=1e-4)  # OpponentGuard.safeCenterDistance()
    assert nav_spec.INFLATION_RADIUS == pytest.approx(0.5536, abs=1e-4)
    # footprint 0.5 × 0.5 m 方形
    xs = [p[0] for p in nav_spec.FOOTPRINT]
    ys = [p[1] for p in nav_spec.FOOTPRINT]
    assert max(xs) - min(xs) == pytest.approx(0.5) and max(ys) - min(ys) == pytest.approx(0.5)
    pts = nav_spec.shooting_points()
    assert pts['center'] == (4.55, 2.0, 0.0)
    assert pts['left'] == pytest.approx((4.55, 2.9, 0.0)) and pts['right'] == pytest.approx((4.55, 1.1, 0.0))
    assert pts['left_backup'] == pytest.approx((3.75, 3.5, 0.0)) and pts['right_backup'] == pytest.approx((3.75, 0.5, 0.0))
    assert nav_spec.nav_goal(pts['center']) == pytest.approx((4.35, 2.0, 0.0))


def test_opponents_and_avoid_balls_wiring():
    """第 5 部分：opponent_tracker 在 launch 裡；avoid_balls:=false 時兩個 costmap 的標記從 /scan_obstacles 換成 opponent_tracker
    的 /scan_no_balls（scan_obstacles 不開）；/tel/opponents 接到 nav_bridge。"""
    launch = (PKG / 'launch/nav.launch.py').read_text(encoding='utf-8')
    assert "executable='opponent_tracker'" in launch and "package='tel_opponents'" in launch
    assert "DeclareLaunchArgument(\n            'avoid_balls', default_value='true'" in launch
    assert "DeclareLaunchArgument(\n            'opponents', default_value='true'" in launch
    assert "mark_topic = PythonExpression([\"'/scan_obstacles' if \"] + balls_true + [\" else '/scan_no_balls'\"])" in launch
    for exe in ('controller_server', 'planner_server'):
        node = launch[launch.index(f"executable='{exe}'"):]
        assert "('/scan_obstacles', mark_topic)" in node[:node.index('Node(')], exe
    obstacles = launch[launch.index("executable='scan_obstacles'"):]
    assert "+ balls_true" in obstacles[:obstacles.index('Node(')]
    tracker = (SRC / 'tel_opponents/tel_opponents/opponent_tracker.py').read_text(encoding='utf-8')
    assert "'/scan_no_balls'" in tracker and "'/tel/opponents'" in tracker and "'/scan_filtered'" in tracker
    bridge = (SRC / 'tel_nav_bridge/tel_nav_bridge/nav_bridge.py').read_text(encoding='utf-8')
    assert "'/tel/opponents', self.on_opponents" in bridge
    # PythonExpression 照字串算出來的 topic
    for value, topic in (('true', '/scan_obstacles'), ('True', '/scan_obstacles'), ('false', '/scan_no_balls')):
        assert eval(f"'/scan_obstacles' if '{value}'.lower() in ('true', '1', 'yes') else '/scan_no_balls'") == topic
