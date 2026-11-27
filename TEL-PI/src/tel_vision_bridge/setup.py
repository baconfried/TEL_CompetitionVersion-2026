from setuptools import find_packages, setup

package_name = 'tel_vision_bridge'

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
    description='視覺 Pi 的 vision_bridge：pyntcore ↔ ROS 2',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'vision_bridge = tel_vision_bridge.vision_bridge:main',
            # 測試用：假的 roboRIO（NT server）、假的 led_detector＋yolo_aim
            'fake_rio = tel_vision_bridge.fake_rio:main',
            'fake_vision = tel_vision_bridge.fake_vision:main',
        ],
    },
)
