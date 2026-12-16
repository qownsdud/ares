"""실제 시험용 임무 launch (Isaac Go2 브리지 · 진짜 탐지 노드와 같이 쓴다). 가짜 로봇 · 가짜 탐지는 띄우지 않는다.

    # 1) 정찰로봇 1대 + Isaac (기본)
    ros2 launch ares_mission mission_real.launch.py map:=~/ares_maps/hospital_fire_disaster.yaml
    # 2) 로봇 2대 (Isaac 에 Go2 두 대가 /robot1 · /robot2 로 떠 있을 때)
    ros2 launch ares_mission mission_real.launch.py map:=... robots:=2
    # 3) Isaac 없이 리허설: 같은 구성에 가짜 Go2 만 붙인다 (config 의 robotN_home 에서 시작)
    ros2 launch ares_mission mission_real.launch.py map:=... fake_go2:=true

실행되는 것
    map_server (+ lifecycle)              /map
    static TF                             map → odom (정찰로봇) · map → robot2/odom (보급로봇)
    mission_fsm                           config (기본 config/mission.yaml) + require_robot2 = (robots == 2)
    robot_task_server                     /robot_task → /robotN/navigate
    로봇마다 path_planner · path_follower  /robotN/{plan, plan_status, cmd_vel, follow_status, navigate}
    rosbridge (rosbridge:=false 로 끔)    ws://0.0.0.0:9090

로봇(Isaac 브리지)이 낼 것:   /robotN/odom (nav_msgs/Odometry, pose 는 map 좌표) · /robotN/cmd_vel 구독
탐지 노드가 낼 것:            /victim/candidate (ares_interfaces/msg/VictimCandidate, pose 는 map 좌표)
                              → 탐지 노드가 도는 PC 에도 ares_interfaces 를 빌드해야 한다
LiDAR 장애물 (scan:=true):    로봇마다 /robotN/scan → Nav2 costmap → path_planner 가 costmap 으로 계획
                              (TF map → <odom> → <base_link> 가 있어야 한다. 보급로봇은 robot2/odom · robot2/base_link)

모든 PC: 같은 ROS_DOMAIN_ID, use_sim_time 은 기본 false (Isaac 브리지는 /clock 을 내지 않고 실제 시계를 쓴다).
"""

import os

import yaml
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# (namespace, odom frame, base frame, config 의 기지 키)
ROBOTS = [('robot1', 'odom', 'base_link', 'robot1_home'),
          ('robot2', 'robot2/odom', 'robot2/base_link', 'robot2_home')]


# 터미널 로그 시각을 사람이 읽는 날짜·시간으로 (기본은 1797235213.98 같은 초 단위 숫자).
# 다른 형식을 쓰려면 실행 전에 RCUTILS_CONSOLE_OUTPUT_FORMAT 을 직접 정하면 그 값을 따른다.
LOG_FORMAT = '[{severity}] [{date_time_with_ms}] [{name}]: {message}'


def log_time_format():
    return SetEnvironmentVariable('RCUTILS_CONSOLE_OUTPUT_FORMAT',
                                  os.environ.get('RCUTILS_CONSOLE_OUTPUT_FORMAT', LOG_FORMAT))


def _true(v):
    return v.lower() in ('1', 'true', 'yes')


def _homes(mission_cfg):
    """config yaml 에서 robotN_home 을 읽는다 (가짜 Go2 시작 위치)."""
    with open(mission_cfg) as f:
        params = (yaml.safe_load(f) or {}).get('mission_fsm', {}).get('ros__parameters', {})
    return {key: [float(v) for v in params.get(key, [0.0, 0.0, 0.0])] for *_, key in ROBOTS}


def _costmap(ns, base):
    """실제 LiDAR (/robotN/scan) 로 지도에 없는 장애물을 반영하는 costmap. 지나간 로봇이 남지 않게 clearing 을 켠다."""
    return {
        'global_frame': 'map', 'robot_base_frame': base, 'transform_tolerance': 0.5,
        'update_frequency': 5.0, 'publish_frequency': 2.0, 'robot_radius': 0.3,
        'rolling_window': False, 'track_unknown_space': True, 'always_send_full_costmap': True,
        'plugins': ['static_layer', 'obstacle_layer'],
        'static_layer.plugin': 'nav2_costmap_2d::StaticLayer',
        'static_layer.map_topic': '/map',
        'static_layer.map_subscribe_transient_local': True,
        'obstacle_layer.plugin': 'nav2_costmap_2d::ObstacleLayer',
        'obstacle_layer.observation_sources': 'scan',
        'obstacle_layer.scan.topic': f'/{ns}/scan',
        'obstacle_layer.scan.data_type': 'LaserScan',
        'obstacle_layer.scan.marking': True,
        'obstacle_layer.scan.clearing': True,
        'obstacle_layer.scan.inf_is_valid': True,
        'obstacle_layer.scan.obstacle_max_range': 6.0,
        'obstacle_layer.scan.raytrace_max_range': 7.0,
        'obstacle_layer.scan.max_obstacle_height': 2.0,
    }


def _setup(context):
    cfg = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    map_yaml = os.path.abspath(os.path.expanduser(cfg('map')))
    mission_cfg = os.path.abspath(os.path.expanduser(cfg('config')))
    for path in (map_yaml, mission_cfg):
        if not os.path.isfile(path):
            raise RuntimeError(f'파일이 없습니다: {path}  (map:=/경로/지도.yaml · config:=/경로/mission.yaml)')
    n_robots = int(cfg('robots'))
    if n_robots not in (1, 2):
        raise RuntimeError(f'robots 는 1 또는 2: {n_robots}')
    fake = _true(cfg('fake_go2'))
    scan = _true(cfg('scan'))
    common = {'use_sim_time': _true(cfg('use_sim_time'))}
    planning_cfg = PathJoinSubstitution([FindPackageShare('ares_planning'), 'config', 'path_planner.yaml'])
    control_cfg = PathJoinSubstitution([FindPackageShare('ares_control'), 'config', 'path_follower.yaml'])
    homes = _homes(mission_cfg)

    actions = [
        LogInfo(msg=f'[mission_real] 지도 {map_yaml} · 설정 {mission_cfg} · 로봇 {n_robots}대 · '
                    + ('가짜 Go2 (리허설)' if fake else '로봇은 Isaac 브리지 (/robotN/odom · cmd_vel)')
                    + (' · LiDAR costmap' if scan else ' · 지도만으로 경로 계획')),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{**common, 'yaml_filename': map_yaml, 'topic_name': 'map', 'frame_id': 'map'}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_map', output='screen',
             parameters=[{**common, 'autostart': True, 'node_names': ['map_server']}]),
        Node(package='ares_mission', executable='mission_fsm', name='mission_fsm', output='screen',
             parameters=[mission_cfg, {**common, 'require_robot2': n_robots == 2}]),
        Node(package='ares_mission', executable='robot_task_server', name='robot_task_server',
             output='screen', parameters=[common]),
    ]
    if cfg('record').lower() in ('1', 'true'):
        # 11. 관제 · 임무 기록 → SQLite (기본 ~/ares_logs/ares.db)
        actions.append(Node(package='ares_mission', executable='mission_recorder', name='mission_recorder',
                            output='screen', parameters=[{**common, 'db_path': cfg('db_path'),
                                                          'robots': [r[0] for r in ROBOTS[:n_robots]]}]))
    for ns, odom, base, home_key in ROBOTS[:n_robots]:
        map_topic = f'/{ns}/costmap' if scan else '/map'
        actions += [
            Node(package='tf2_ros', executable='static_transform_publisher', name=f'map_to_{ns}_odom',
                 arguments=['--frame-id', 'map', '--child-frame-id', odom], parameters=[common]),
            Node(package='ares_planning', executable='path_planner', name='path_planner', namespace=ns,
                 output='screen', parameters=[planning_cfg, {**common, 'map_yaml': '', 'map_topic': map_topic}]),
            Node(package='ares_control', executable='path_follower', name='path_follower', namespace=ns,
                 output='screen', parameters=[control_cfg, common]),
        ]
        if scan:
            actions += [
                Node(package='nav2_costmap_2d', executable='nav2_costmap_2d', name='costmap', namespace=ns,
                     output='screen', parameters=[{**common, **_costmap(ns, base)}]),
                Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_costmap', namespace=ns, output='screen',
                     # bond 끔: 두 로봇 costmap 이 같은 이름이라 생존 신호가 섞인다
                     parameters=[{**common, 'autostart': True, 'node_names': ['costmap'], 'bond_timeout': 0.0}]),
            ]
        if fake:
            x, y, yaw = homes[home_key]
            actions.append(Node(package='ares_control', executable='fake_go2', name='fake_go2', namespace=ns,
                                output='screen',
                                parameters=[{**common, 'start_x': x, 'start_y': y, 'start_yaw': yaw,
                                             'odom_frame': odom, 'base_frame': base}]))
    return actions


def generate_launch_description():
    rosbridge = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('rosbridge_server'), 'launch', 'rosbridge_websocket_launch.xml'])),
        launch_arguments={'port': LaunchConfiguration('port'),
                          'use_sim_time': LaunchConfiguration('use_sim_time')}.items(),
        condition=IfCondition(LaunchConfiguration('rosbridge')),
    )
    return LaunchDescription([
        log_time_format(),
        DeclareLaunchArgument('map', default_value=os.path.join('~', 'ares_maps', 'hospital_fire_disaster.yaml'),
                              description='Isaac 병원 지도 yaml (map 좌표 = Isaac 월드 좌표여야 한다)'),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution(
            [FindPackageShare('ares_mission'), 'config', 'mission.yaml'])),
        DeclareLaunchArgument('robots', default_value='1',
                              description='1: 정찰로봇만 (지원은 기록만) · 2: 정찰 + 보급로봇'),
        DeclareLaunchArgument('fake_go2', default_value='false',
                              description='true: Isaac 없이 가짜 Go2 로 리허설'),
        DeclareLaunchArgument('scan', default_value='false',
                              description='true: /robotN/scan 으로 costmap 장애물 반영'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rosbridge', default_value='true'),
        DeclareLaunchArgument('port', default_value='9090'),
        DeclareLaunchArgument('record', default_value='true',
                              description='true: 관제 · 임무 기록을 SQLite 에 남긴다 (mission_recorder)'),
        DeclareLaunchArgument('db_path', default_value=os.path.join('~', 'ares_logs', 'ares.db')),
        OpaqueFunction(function=_setup),
        rosbridge,
    ])
