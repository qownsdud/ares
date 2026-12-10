"""rescue_ui + ui_mock 데모.

    ros2 launch ares_ui ui_demo.launch.py
    ros2 launch ares_ui ui_demo.launch.py mock_speed:=2.0   # 빠르게 확인
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    mock_speed = ParameterValue(LaunchConfiguration('mock_speed'), value_type=float)

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='/clock 시간을 쓸지 여부 (mock 데모는 false 로 둘 것)'),
        DeclareLaunchArgument(
            'mock_speed', default_value='0.5',
            description='ui_mock 로봇 이동 속도 [m/s], 소수점으로 적기 (예: 2.0)'),
        Node(
            package='ares_ui',
            executable='ui_mock',
            name='ui_mock',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'speed': mock_speed}],
        ),
        Node(
            package='ares_ui',
            executable='rescue_ui',
            name='rescue_ui',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
