from glob import glob

from setuptools import find_packages, setup

package_name = 'ares_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/maps', glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='세웅',
    maintainer_email='todo@example.com',
    description='ARES 임무 상태 머신 (1·7·8·11)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission_fsm = ares_mission.mission_fsm_node:main',
            'fake_victim_detector = ares_mission.fake_victim_detector:main',
            'fake_lidar = ares_mission.fake_lidar:main',
            'fake_mapper = ares_mission.fake_mapper:main',
            'mission_recorder = ares_mission.mission_recorder:main',
            'robot_task_server = ares_mission.robot_task_server:main',
        ],
    },
)
