from setuptools import find_packages, setup

package_name = 'tel_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TEL',
    maintainer_email='todo@todo.todo',
    description='視覺 Pi 的影像處理：led_detector、yolo_aim',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'led_detector = tel_vision.led_detector:main',
            'yolo_aim = tel_vision.yolo_aim:main',
            # 測試用：還沒有相機時，照 /tel/rio_pose 畫出燈環（或整片九宮格板）的假相機
            'fake_camera = tel_vision.fake_camera:main',
        ],
    },
)
