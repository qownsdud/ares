"""rosbridge_websocket(9090) + ui_mock 데모.

    ros2 launch ares_ui ui_demo.launch.py
    ros2 launch ares_ui ui_demo.launch.py mock_speed:=2.0   # 시나리오를 4배 빠르게

웹 UI 는 별도 터미널에서: cd ui_web && npm run dev
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    port = LaunchConfiguration('port')
    mock_speed = ParameterValue(LaunchConfiguration('mock_speed'), value_type=float)

    rosbridge = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('rosbridge_server'), 'launch',
            'rosbridge_websocket_launch.xml',
        ])),
        launch_arguments={'port': port, 'use_sim_time': use_sim_time}.items(),
    )

    mock = Node(
        package='ares_ui',
        executable='ui_mock',
        name='ui_mock',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'speed': mock_speed,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='9090',
                              description='rosbridge websocket 포트'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='/clock 사용 여부 (mock 데모는 false)'),
        DeclareLaunchArgument('mock_speed', default_value='0.5',
                              description='ui_mock 로봇 속도 [m/s], 소수점으로 (예: 2.0)'),
        rosbridge,
        mock,
    ])
