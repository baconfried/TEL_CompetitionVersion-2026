from setuptools import find_packages, setup

package_name = 'tel_nav_bridge'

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
    description='定位避障 Pi 的 nav_bridge：pyntcore ↔ ROS 2',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'nav_bridge = tel_nav_bridge.nav_bridge:main',
            # 測試用：假的 roboRIO（NT server）、假的 Nav2＋AMCL＋對手追蹤（tel_nav_bringup 的 e2e_test.sh）
            'fake_rio = tel_nav_bridge.fake_rio:main',
            'fake_nav2 = tel_nav_bridge.fake_nav2:main',
        ],
    },
)
