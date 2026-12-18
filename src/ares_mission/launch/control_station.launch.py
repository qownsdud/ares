"""관제 PC(CPU) 전용 launch: 관제 노드 · 작업 서버 · rosbridge · 기록만 띄운다.

시뮬레이터 · 탐색 · 탐지 · Nav2 는 GPU PC 에서 돌린다 (integration). 같은 노드가 두 PC 에 뜨지 않게
GPU PC 는 관제 · rosbridge 를 끄고 실행한다:

    # GPU PC
    python3 integration/run.py --log ~/ares_logs/run1 --stack explore --sim "..."
    ros2 launch integration/nav.launch.py mission:=false rosbridge:=false

    # 관제 PC (이 파일)
    ros2 launch ares_mission control_station.launch.py

실행되는 것
    mission_fsm         config (기본 integration/config/mission_integration.yaml) + 지도 /map_web, 제한 시간 time_limit
    robot_task_server   /robot_task → /robotN/navigate (GPU PC 의 mission_bridge 가 받는다)
    rosbridge + rosapi  ws://0.0.0.0:9090. 웹이 /map 을 구독하면 가벼운 /map_ui 를 받게 바꿔 준다 (integration 과 같음)
    mission_recorder    관제 · 임무 기록 → SQLite (기본 ~/ares_logs/ares.db)

모든 노드는 Isaac 의 /clock 을 쓴다 (use_sim_time:=true). 두 PC 는 같은 ROS_DOMAIN_ID 여야 한다.
"""

import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare

LOG_FORMAT = '[{severity}] [{date_time_with_ms}] [{name}]: {message}'


def _true(v):
    return v.lower() in ('1', 'true', 'yes')


def _default_config():
    """레포의 integration 설정. --symlink-install 이면 이 파일의 실제 위치에서 레포 루트를 찾는다."""
    d = os.path.dirname(os.path.realpath(__file__))
    while d != os.path.dirname(d):                      # 위로 올라가며 integration/ 가 있는 레포 루트를 찾는다
        path = os.path.join(d, 'integration', 'config', 'mission_integration.yaml')
        if os.path.isfile(path):
            return path
        d = os.path.dirname(d)
    return ''


def setup(ctx):
    cfg = lambda n: LaunchConfiguration(n).perform(ctx)       # noqa: E731
    mission_cfg = os.path.expanduser(cfg('config'))
    if not os.path.isfile(mission_cfg):
        raise RuntimeError(f'설정 파일이 없습니다: "{mission_cfg}". config:=<mission yaml> 로 지정하세요.')
    sim = {'use_sim_time': _true(cfg('use_sim_time'))}

    actions = [
        LogInfo(msg=f'[control_station] 설정 {mission_cfg} · 지도 {cfg("map_topic")} · '
                    f'제한 {cfg("time_limit")} s · rosbridge {cfg("port") if _true(cfg("rosbridge")) else "끔"} · '
                    f'기록 {cfg("db_path") if _true(cfg("record")) else "끔"}'),
        Node(package='ares_mission', executable='mission_fsm', name='mission_fsm', output='screen',
             parameters=[mission_cfg, {**sim, 'map_topic': cfg('map_topic'),
                                       'time_limit_s': float(cfg('time_limit'))}]),
        Node(package='ares_mission', executable='robot_task_server', name='robot_task_server',
             output='screen', parameters=[sim]),
    ]
    if _true(cfg('rosbridge')):
        xml = os.path.join(FindPackageShare('rosbridge_server').perform(ctx), 'launch',
                           'rosbridge_websocket_launch.xml')
        remap = [SetRemap('/map', cfg('web_map_topic'))] if cfg('web_map_topic') not in ('', '/map') else []
        actions.append(GroupAction(remap + [IncludeLaunchDescription(
            AnyLaunchDescriptionSource(xml),
            launch_arguments={'port': cfg('port'), 'use_sim_time': cfg('use_sim_time')}.items())]))
    if _true(cfg('record')):
        actions.append(Node(package='ares_mission', executable='mission_recorder', name='mission_recorder',
                            output='screen', parameters=[{**sim, 'db_path': cfg('db_path')}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_CONSOLE_OUTPUT_FORMAT',
                               os.environ.get('RCUTILS_CONSOLE_OUTPUT_FORMAT', LOG_FORMAT)),
        DeclareLaunchArgument('config', default_value=_default_config(),
                              description='mission_fsm 설정 (기본 integration/config/mission_integration.yaml)'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Isaac /clock 사용'),
        DeclareLaunchArgument('map_topic', default_value='/map_web', description='관제가 쓰는 지도 (integration 중계)'),
        DeclareLaunchArgument('time_limit', default_value='600.0', description='임무 제한 시간 [s]'),
        DeclareLaunchArgument('rosbridge', default_value='true'),
        DeclareLaunchArgument('port', default_value='9090'),
        DeclareLaunchArgument('web_map_topic', default_value='/map_ui',
                              description='웹의 /map 구독을 이 토픽으로 바꿈 (빈 값이면 그대로)'),
        DeclareLaunchArgument('record', default_value='true', description='관제 · 임무 기록 (SQLite)'),
        DeclareLaunchArgument('db_path', default_value=os.path.join('~', 'ares_logs', 'ares.db')),
        OpaqueFunction(function=setup),
    ])
