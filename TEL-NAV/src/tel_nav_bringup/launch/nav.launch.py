"""定位避障 Pi 整套程式（tel-nav.service 啟動的就是這個）。

每個部分把自己的節點加在這裡：
  nav_bridge        roboRIO 的 NT ↔ ROS（第 2 部分；topic 見 tel_nav_bridge/nav_bridge.py 開頭）
  sllidar_node      RPLIDAR C1 → /scan（config/sllidar_c1.yaml；時間戳 ≈ 一圈開始，見 tel_nav_bringup/scan_timing.py）
  第 3 部分（LiDAR＋地圖＋AMCL）：
    base_link → laser 靜態 TF（config/lidar_mount.yaml ★）
    scan_stamp        /scan → /scan_stamped：時間戳改成一圈中間
    scan_filter       laser_filters：/scan_stamped → /scan_filtered（車身、四個模組、邊緣混合點；config/laser_filters.yaml）
    map_server        /map（maps/field.yaml，tel_nav_bringup/field_map.py 從 field_spec.py 產生）
    amcl              /scan_filtered＋/odom → /amcl_pose、map → odom（config/amcl.yaml）；服務 /request_nomotion_update、
                      訂閱 /initialpose（nav_bridge）
    lifecycle_manager_localization  開機時開 map_server、amcl（不用 bond）
    lifecycle_watchdog  map_server、amcl 當掉、launch 重開它們之後重新 configure、activate（lifecycle_watch.py）
  第 4 部分（Nav2，config/nav2.yaml；launch 參數 navigation）：
    filter_mask_server、costmap_filter_info_server  紅線的 keepout 遮罩（maps/keepout.yaml，keepout_mask.py 產生）
    controller_server MPPI（Omni）→ /cmd_vel_nav；local_costmap（map，9 × 9 m，跟著車子）
    planner_server    Theta*；global_costmap（map，整個場地 2 cm）
    velocity_smoother /cmd_vel_nav → /cmd_vel（Twist）→ nav_bridge → /pi/nav/cmd_vel
    scan_obstacles    /scan_filtered → /scan_obstacles（扣掉地圖上的點，costmap 只用它標記障礙物；map_points.py）
    bt_navigator      navigate_to_pose（nav_bridge 送目標）；行為樹 behavior_trees/navigate_tel.xml（不原地轉、不倒退，
                      失敗就回報）
    lifecycle_manager_navigation  開機時照 NAV2_NODES 的順序開（不用 bond；等 TF 等到 roboRIO、AMCL 好了為止）
    lifecycle_watchdog 也看著 Nav2 的節點（當掉、launch 重開後重新 configure、activate）
  第 5 部分（對手偵測與追蹤，tel_opponents；launch 參數 opponents、avoid_balls）：
    opponent_tracker  /scan_filtered → /tel/opponents（只有下半場；nav_bridge 轉成 /pi/opponents）、/tel/opponent_detections；
                      avoid_balls:=false 時另外發 /scan_no_balls（扣掉球），兩個 costmap 的標記改用它（Nav2 不繞球，
                      scan_obstacles 不開）

全部在根 namespace。

手動測試（先 sudo systemctl stop tel-nav.service）：
  ros2 launch tel_nav_bringup nav.launch.py                                    # 跟服務一樣（連 roboRIO 10.69.98.2）
  ros2 launch tel_nav_bringup nav.launch.py lidar:=false                       # 不開 LiDAR（用 rosbag 或 fake_scan 的 /scan）
  ros2 launch tel_nav_bringup nav.launch.py nt_server:=127.0.0.1 lidar:=false  # 連同一片 Pi 上的假 roboRIO
                                                                               # （scripts/amcl_test.sh）
  ... localization:=false navigation:=false                                   # 不開 map_server、AMCL、Nav2（scripts/e2e_test.sh：
                                                                               # 用 fake_nav2 的假 AMCL、假 Nav2）
  ... navigation:=false                                                        # 不開 Nav2
  ... opponents:=false                                                         # 不開對手追蹤（e2e_test.sh：用 fake_nav2 的
                                                                               # 假 /tel/opponents）
  ... avoid_balls:=false                                                       # Nav2 不繞球（見 HANDOFF「待確認」球要不要繞）
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# Nav2 的 lifecycle 節點，照啟動的順序（config/nav2.yaml 的 lifecycle_manager_navigation.node_names 也一樣，pytest 會比對）
NAV2_NODES = ['filter_mask_server', 'costmap_filter_info_server', 'controller_server', 'planner_server',
              'velocity_smoother', 'bt_navigator']
LOCALIZATION_NODES = ['map_server', 'amcl']


def _true(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ('true', '1', 'yes')


def lifecycle_watchdog(context):
    """一個 lifecycle_watchdog 看著有開的節點（定位在前：Nav2 的 costmap 要先有地圖）。"""
    names = (LOCALIZATION_NODES if _true(context, 'localization') else []) + \
        (NAV2_NODES if _true(context, 'navigation') else [])
    if not names:
        return []
    return [Node(
        package='tel_nav_bringup',
        executable='lifecycle_watchdog',
        name='lifecycle_watchdog',
        parameters=[{'node_names': names}],
        output='screen',
        respawn=True,
        respawn_delay=2.0,
    )]


def static_tf_arguments(mount_file):
    """lidar_mount.yaml → static_transform_publisher 的參數（base_link → laser）。"""
    with open(mount_file, encoding='utf-8') as f:
        m = yaml.safe_load(f)
    args = []
    for key in ('x', 'y', 'z', 'yaw', 'pitch', 'roll'):
        args += [f'--{key}', str(float(m.get(key, 0.0)))]
    return args + ['--frame-id', 'base_link', '--child-frame-id', 'laser']


def generate_launch_description():
    share = get_package_share_directory('tel_nav_bringup')
    config = os.path.join(share, 'config')
    amcl_yaml = os.path.join(config, 'amcl.yaml')
    nav2_yaml = os.path.join(config, 'nav2.yaml')
    localization = IfCondition(LaunchConfiguration('localization'))
    navigation = IfCondition(LaunchConfiguration('navigation'))
    # costmap 開機時等 TF 的 INFO（「Timed out waiting for transform」每 0.5 s 一行）太多：沒有 roboRIO 時會一直印。
    # costmap 只印 WARN 以上；Nav2 還沒開好時 nav_bridge 會回報失敗、lifecycle_watchdog 會 log 狀態
    quiet_costmap = ['--log-level', 'local_costmap.local_costmap:=warn',
                     '--log-level', 'global_costmap.global_costmap:=warn']
    restamp = LaunchConfiguration('scan_restamp')
    # 第 5 部分：球要不要繞（avoid_balls，預設 true = 跟第 4 部分一樣，costmap 用 scan_obstacles 的 /scan_obstacles，球也
    # 標成障礙物）。false：opponent_tracker 發扣掉球的 /scan_no_balls，兩個 costmap 的 /scan_obstacles 換成它，scan_obstacles
    # 不開
    avoid_balls = LaunchConfiguration('avoid_balls')
    balls_true = ["'", avoid_balls, "'.lower() in ('true', '1', 'yes')"]
    mark_topic = PythonExpression(["'/scan_obstacles' if "] + balls_true + [" else '/scan_no_balls'"])
    opponents_true = ["'", LaunchConfiguration('opponents'), "'.lower() in ('true', '1', 'yes')"]
    return LaunchDescription([
        DeclareLaunchArgument(
            'nt_server', default_value='10.69.98.2',
            description='NT server（roboRIO）的 IP；用假的 roboRIO 測試時改成它的 IP'),
        DeclareLaunchArgument(
            'lidar', default_value='true',
            description='開 RPLIDAR C1；false = 不開（用 rosbag 或 fake_scan 的 /scan）'),
        DeclareLaunchArgument(
            'localization', default_value='true',
            description='開 map_server、AMCL；false = 不開（e2e_test.sh 用 fake_nav2 的假 AMCL）'),
        DeclareLaunchArgument(
            'map', default_value=os.path.join(share, 'maps', 'field.yaml'),
            description='map_server 的地圖（yaml）'),
        DeclareLaunchArgument(
            'scan_restamp', default_value='true',
            description='/scan 的時間戳改成一圈中間（scan_stamp）；false = 照 sllidar 的（約一圈開始）'),
        DeclareLaunchArgument(
            'navigation', default_value='true',
            description='開 Nav2（第 4 部分）；false = 不開（e2e_test.sh 用 fake_nav2 的假 Nav2）'),
        DeclareLaunchArgument(
            'keepout_mask', default_value=os.path.join(share, 'maps', 'keepout.yaml'),
            description='紅線的 keepout 遮罩（yaml）'),
        DeclareLaunchArgument(
            'opponents', default_value='true',
            description='開對手追蹤（第 5 部分，只在下半場追）；false = 不開（e2e_test.sh 用 fake_nav2 的假 /tel/opponents）'),
        DeclareLaunchArgument(
            'avoid_balls', default_value='true',
            description='Nav2 繞開地上的球（true，跟第 4 部分一樣）；false = costmap 用 opponent_tracker 扣掉球的 /scan_no_balls'),
        Node(
            package='tel_nav_bridge',
            executable='nav_bridge',
            name='nav_bridge',
            parameters=[{
                'nt_server': LaunchConfiguration('nt_server'),
                # 開賽重設起點後先等 AMCL 套用、清 costmap 再送目標（tel_nav_bridge/reset_gate.py）：沒開 AMCL（e2e_test.sh 用假的
                # AMCL）時不等；沒開 Nav2 時不清 costmap
                'reset_hold_sec': ParameterValue(PythonExpression(
                    ["0.35 if '", LaunchConfiguration('localization'), "'.lower() in ('true', '1', 'yes') else 0.0"]),
                    value_type=float),
                'clear_costmaps': ParameterValue(PythonExpression(
                    ["'", LaunchConfiguration('navigation'), "'.lower() in ('true', '1', 'yes')"]), value_type=bool),
            }],
            output='screen',
            # 單一節點當掉就自己重開，不影響其他節點（這段時間 roboRIO 看 heartbeat 判斷離線，改走直線）
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            parameters=[os.path.join(config, 'sllidar_c1.yaml')],
            condition=IfCondition(LaunchConfiguration('lidar')),
            output='screen',
            # 沒接 LiDAR、USB 鬆掉時節點會結束：隔幾秒自己重開，不影響其他節點
            respawn=True,
            respawn_delay=5.0,
        ),
        # ---------------- 第 3 部分：LiDAR 前處理、地圖、AMCL ----------------
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='laser_tf',
            arguments=static_tf_arguments(os.path.join(config, 'lidar_mount.yaml')),
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='tel_nav_bringup',
            executable='scan_stamp',
            name='scan_stamp',
            condition=IfCondition(restamp),
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            name='scan_filter',
            parameters=[os.path.join(config, 'laser_filters.yaml')],
            remappings=[('scan', PythonExpression(["'scan_stamped' if '", restamp, "'.lower() == 'true' else 'scan'"])),
                        ('scan_filtered', 'scan_filtered')],
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            parameters=[amcl_yaml, {'yaml_filename': LaunchConfiguration('map')}],
            condition=localization,
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            parameters=[amcl_yaml],
            condition=localization,
            output='screen',
            # 重開後 AMCL 回到 amcl.yaml 的 initial_pose（起始框）：比賽中重開見 HANDOFF「待確認」
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            parameters=[amcl_yaml],
            condition=localization,
            output='screen',
        ),
        # ---------------- 第 4 部分：Nav2 ----------------
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='filter_mask_server',
            parameters=[nav2_yaml, {'yaml_filename': LaunchConfiguration('keepout_mask')}],
            condition=navigation,
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            # /scan_filtered → /scan_obstacles：扣掉地圖上的點，costmap 只用它標記障礙物（牆的雜訊不會伸進場地）
            package='tel_nav_bringup',
            executable='scan_obstacles',
            name='scan_obstacles',
            # avoid_balls:=false 時 costmap 改用 opponent_tracker 的 /scan_no_balls，這個不用開
            condition=IfCondition(PythonExpression(["'", LaunchConfiguration('navigation'), "'.lower() in ('true', '1', 'yes') and "]
                                                   + balls_true)),
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='nav2_map_server',
            executable='costmap_filter_info_server',
            name='costmap_filter_info_server',
            parameters=[nav2_yaml],
            condition=navigation,
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            parameters=[nav2_yaml],
            # local costmap 標記用的掃描（avoid_balls:=false 時換成 /scan_no_balls）
            remappings=[('cmd_vel', 'cmd_vel_nav'), ('/scan_obstacles', mark_topic)],
            ros_arguments=quiet_costmap,
            condition=navigation,
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            parameters=[nav2_yaml],
            remappings=[('/scan_obstacles', mark_topic)],  # global costmap 標記用的掃描（同上）
            ros_arguments=quiet_costmap,
            condition=navigation,
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            parameters=[nav2_yaml],
            # 收 controller 的 /cmd_vel_nav，平滑後發 /cmd_vel（nav_bridge 收）
            remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')],
            condition=navigation,
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            parameters=[nav2_yaml,
                        {'default_nav_to_pose_bt_xml': os.path.join(share, 'behavior_trees', 'navigate_tel.xml')}],
            condition=navigation,
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            parameters=[nav2_yaml],
            condition=navigation,
            output='screen',
        ),
        OpaqueFunction(function=lifecycle_watchdog),
        # ---------------- 第 5 部分：對手偵測與追蹤 ----------------
        Node(
            package='tel_opponents',
            executable='opponent_tracker',
            name='opponent_tracker',
            parameters=[{
                'track_opponents': ParameterValue(PythonExpression(opponents_true), value_type=bool),
                'publish_no_balls': ParameterValue(PythonExpression(['not ('] + balls_true + [')']), value_type=bool),
            }],
            # 對手追蹤開著，或 Nav2 要用它扣掉球的掃描時才開
            condition=IfCondition(PythonExpression(opponents_true + [' or not ('] + balls_true + [')'])),
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
    ])
