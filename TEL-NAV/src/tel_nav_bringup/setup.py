from glob import glob

from setuptools import setup

package_name = 'tel_nav_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        # field_map.py 產生的地圖（map_server 用）、keepout_mask.py 產生的紅線遮罩（第 4 部分）
        ('share/' + package_name + '/maps', glob('maps/*')),
        # Nav2 的行為樹（第 4 部分，bt_navigator 用）
        ('share/' + package_name + '/behavior_trees', glob('behavior_trees/*.xml')),
        # scripts/、systemd/、udev/ 直接從 src 執行（Pi 上還沒編譯也能用），不裝
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TEL',
    maintainer_email='todo@todo.todo',
    description='定位避障 Pi 的啟動設定：launch、config、地圖、systemd、udev、安裝腳本、錄 rosbag 的腳本',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'scan_stamp = tel_nav_bringup.scan_stamp:main',
            'lifecycle_watchdog = tel_nav_bringup.lifecycle_watchdog:main',
            'make_field_map = tel_nav_bringup.field_map:main',
            'fake_scan = tel_nav_bringup.fake_scan:main',
            'amcl_test_rio = tel_nav_bringup.amcl_test_rio:main',
            'make_keepout_mask = tel_nav_bringup.keepout_mask:main',
            'nav2_test_rio = tel_nav_bringup.nav2_test_rio:main',
            'scan_obstacles = tel_nav_bringup.scan_obstacles:main',
            'opponents_test_rio = tel_nav_bringup.opponents_test_rio:main',
            'prematch_check = tel_nav_bringup.prematch_check:main',
        ],
    },
)
