"""視覺 Pi 整套程式（tel-vision.service 啟動的就是這個）。

  vision_bridge  roboRIO 的 NT ↔ ROS（第 2 部分）
  camera         RealSense D455，只開彩色（realsense2_camera；config/realsense.yaml）
  led_detector   LED 指定格（第 3 部分；config/led_detector.yaml）
  yolo_aim       YOLO 瞄準（第 4 部分；config/yolo_aim.yaml，相機和板子的位置讀 led_detector.yaml）

手動測試（先 sudo systemctl stop tel-vision.service）：
  ros2 launch tel_vision_bringup vision.launch.py                                     # 連 roboRIO（10.69.98.2）
  ros2 launch tel_vision_bringup vision.launch.py nt_server:=127.0.0.1                # 連同一片 Pi 上的假 roboRIO
  ros2 launch tel_vision_bringup vision.launch.py nt_server:=127.0.0.1 camera:=false  # 不開 RealSense（用 fake_camera、rosbag）
  … yolo_config:=yolo_aim_frc_fuel.yaml   # yolo_aim 多載入一個參數檔（config/ 底下的檔名或絕對路徑），蓋過 yolo_aim.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def yolo_aim(context, config):
    params = [os.path.join(config, 'led_detector.yaml'), os.path.join(config, 'yolo_aim.yaml')]
    extra = LaunchConfiguration('yolo_config').perform(context)
    if extra:
        params.append(os.path.join(config, extra))  # 絕對路徑的話 join 會直接用它
    return [Node(
        package='tel_vision',
        executable='yolo_aim',
        name='yolo_aim',
        parameters=params,
        output='screen',
        respawn=True,
        respawn_delay=2.0,
    )]


def generate_launch_description():
    config = os.path.join(get_package_share_directory('tel_vision_bringup'), 'config')
    return LaunchDescription([
        DeclareLaunchArgument(
            'nt_server', default_value='10.69.98.2',
            description='NT server（roboRIO）的 IP；用假的 roboRIO 測試時改成它的 IP'),
        DeclareLaunchArgument(
            'camera', default_value='true',
            description='開 RealSense；false = 不開（用 fake_camera 或 rosbag 的影像）'),
        DeclareLaunchArgument(
            'yolo_config', default_value='',
            description='yolo_aim 多載入的參數檔（config/ 底下的檔名或絕對路徑），例如 yolo_aim_frc_fuel.yaml'),
        Node(
            package='tel_vision_bridge',
            executable='vision_bridge',
            name='vision_bridge',
            parameters=[{'nt_server': LaunchConfiguration('nt_server')}],
            output='screen',
            # 單一節點當掉就自己重開，不影響其他節點
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            # topic 是 /camera/camera/color/…：led_detector.yaml、yolo_aim.yaml、record_bag.sh --images 用的都是這個名稱，
            # 改了要一起改
            namespace='camera',
            name='camera',
            parameters=[os.path.join(config, 'realsense.yaml')],
            condition=IfCondition(LaunchConfiguration('camera')),
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        Node(
            package='tel_vision',
            executable='led_detector',
            name='led_detector',
            parameters=[os.path.join(config, 'led_detector.yaml')],
            output='screen',
            respawn=True,
            respawn_delay=2.0,
        ),
        OpaqueFunction(function=yolo_aim, args=[config]),
    ])
