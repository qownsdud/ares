from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'ares_ui'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'),
         glob(os.path.join('launch', '*.launch.py'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ARES A1 Team',
    maintainer_email='todo@todo.todo',
    description='ARES 관제 웹 UI 용 ROS 측 패키지 (ui_mock, mission_states)',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'ui_mock = ares_ui.ui_mock:main',
        ],
    },
)
