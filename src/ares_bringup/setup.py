from glob import glob

from setuptools import setup

package_name = 'ares_bringup'
NODES = ['sim', 'filter', 'mapper', 'people', 'inputs', 'controller', 'planner', 'bridge', 'slam', 'nav', 'web', 'heartbeat']

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ares',
    maintainer_email='ares@example.com',
    description='ARES version2 실행: pc_a / pc_b / full_mission launch, 노드마다 ros2 run 진입점',
    license='Apache-2.0',
    entry_points={'console_scripts': [f'ares_{n} = ares_bringup.nodes:{n}' for n in NODES]},
)
