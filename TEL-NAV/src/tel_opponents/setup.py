from setuptools import find_packages, setup

package_name = 'tel_opponents'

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
    description='定位避障 Pi 的 opponent_tracker：對手偵測與追蹤',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            # 第 5 部分（11/11）
            'opponent_tracker = tel_opponents.opponent_tracker:main',
            'opponent_sim = tel_opponents.sim:main',
        ],
    },
)
