from glob import glob

from setuptools import setup

package_name = 'tel_vision_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        # scripts/、systemd/ 直接從 src 執行（Pi 上還沒編譯也能用），不裝
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TEL',
    maintainer_email='todo@todo.todo',
    description='視覺 Pi 的啟動設定：launch、config、systemd、安裝腳本、錄 rosbag 的腳本、端到端測試、賽前檢查',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            # scripts/e2e_test.sh、scripts/prematch_check.sh 開的
            'e2e_collect = tel_vision_bringup.e2e_collect:main',
            'prematch_check = tel_vision_bringup.prematch_check:main',
        ],
    },
)
