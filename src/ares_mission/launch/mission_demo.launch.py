"""임무 데모 (Isaac·GPU 없이): 지도 + 로봇 2대(A* 계획 + 추종 + 가짜 Go2) + mission_fsm.

    ros2 launch ares_mission mission_demo.launch.py                    # 테스트 지도 test_hospital
    ros2 launch ares_mission mission_demo.launch.py map:=~/ares_maps/hospital_fire_disaster.yaml \
        config:=/경로/mission.yaml                                     # 실제 병원 지도 + 그 좌표 설정
    ros2 launch ares_mission mission_demo.launch.py rosbridge:=true    # 관제 웹 연결 (rosbridge-suite 필요)
    ros2 launch ares_mission mission_demo.launch.py speed:=1.0         # 이동 속도 원래대로 (기본 2.0 = 두 배)

출동:      ros2 service call /start_mission std_srvs/srv/Trigger
상태:      ros2 topic echo /mission/state
후보:      fake_victim_detector 가 정찰로봇 위치를 보고 /victim/candidate 를 낸다 (요구조자 + 오탐).
           관제 판단: ros2 service call /confirm_victim ares_interfaces/srv/ConfirmVictim "{id: 1, decision: 0}"
                      (0 지원: 보급로봇 출동 · 1 취소). 15초 안에 판단이 없으면 자동 지원.
           fake_victims:=false 로 끄고 직접 보낼 수도 있다:
           ros2 topic pub --once /victim/candidate ares_interfaces/msg/VictimCandidate \
             "{id: 1, pose: {header: {frame_id: map}, pose: {position: {x: 11.0, y: 5.5}}}, confidence: 0.9}"

장애물 실시간 반영 (obstacles:=true, 기본):
    로봇마다 fake_lidar(/robotN/scan) → Nav2 costmap(/robotN/costmap: 지도 + LiDAR 장애물)
    → path_planner 가 /map 대신 costmap 을 읽고, 남은 경로가 막히면 다시 계획한다.
    fake_lidar 는 world(기본 maps/test_hospital_world.yaml: /map 에 없는 잔해 3개)를 '실제 세계'로 본다.
    Isaac 으로 바꿀 때는 fake_lidar 대신 Isaac 이 /robotN/scan 을 내면 된다 (나머지 그대로).
    obstacles:=false 면 예전처럼 /map 만 쓴다.

"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

import os


# 터미널 로그 시각을 사람이 읽는 날짜·시간으로 (기본은 1797235213.98 같은 초 단위 숫자).
# 다른 형식을 쓰려면 실행 전에 RCUTILS_CONSOLE_OUTPUT_FORMAT 을 직접 정하면 그 값을 따른다.
LOG_FORMAT = '[{severity}] [{date_time_with_ms}] [{name}]: {message}'


def log_time_format():
    return SetEnvironmentVariable('RCUTILS_CONSOLE_OUTPUT_FORMAT',
                                  os.environ.get('RCUTILS_CONSOLE_OUTPUT_FORMAT', LOG_FORMAT))


def costmap_params(ns, base_frame, speed=1.0, map_topic='/map'):
    """로봇 하나의 Nav2 costmap: 지도(static) + LiDAR 장애물(obstacle). 부풀리기는 path_planner 가 한다.
    빨리 달리면(speed) 장애물이 지도에 늦게 올라가는 만큼 더 다가가므로 갱신 · 발행을 그만큼 자주 한다."""
    k = max(1.0, speed)
    return {
        'global_frame': 'map',
        'robot_base_frame': base_frame,
        'update_frequency': min(10.0, 5.0 * k),
        'publish_frequency': min(10.0, 2.0 * k),
        'transform_tolerance': 0.5,
        'robot_radius': 0.3,
        'rolling_window': False,
        'track_unknown_space': True,
        'always_send_full_costmap': True,
        'plugins': ['static_layer', 'obstacle_layer'],
        'static_layer.plugin': 'nav2_costmap_2d::StaticLayer',
        'static_layer.map_topic': map_topic,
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
            raise RuntimeError(f'파일이 없습니다: {path}')
    common = {'use_sim_time': cfg('use_sim_time').lower() in ('1', 'true')}
    # 미리 아는 지도 토픽. 기본 /map 이면 예전 그대로. 다른 이름이면 map_server 는 그 토픽으로 내고
    # (경로 계획 · costmap · 관제가 씀), /map 은 fake_mapper 가 LiDAR 로 조금씩 채운다 (웹 [매퍼 지도])
    prior = cfg('prior_map_topic')
    use_mapper = prior != '/map'
    obstacles = cfg('obstacles').lower() in ('1', 'true')
    world_yaml = os.path.abspath(os.path.expanduser(cfg('world')))
    if obstacles and not os.path.isfile(world_yaml):
        raise RuntimeError(f'파일이 없습니다: {world_yaml}')
    planning_cfg = PathJoinSubstitution([FindPackageShare('ares_planning'), 'config', 'path_planner.yaml'])
    control_cfg = PathJoinSubstitution([FindPackageShare('ares_control'), 'config', 'path_follower.yaml'])
    # 테스트 속도 배율: path_follower.yaml 의 속도 한계(max_vx 0.8, min_vx 0.15, max_wz 1.0)에 곱한다.
    # 감속 시작 거리도 같이 늘려 빨라진 만큼 일찍 줄인다. Isaac(실제 정책) 에서는 쓰지 않는다 (학습 범위 1.0 m/s).
    speed = float(cfg('speed'))
    if not 0.1 <= speed <= 4.0:
        raise RuntimeError(f'speed 는 0.1 ~ 4.0 이어야 합니다: {speed}')
    speed_params = {'max_vx': 0.8 * speed, 'min_vx': 0.15 * speed, 'max_wz': 1.0 * speed,
                    'slowdown_dist': 1.0 * max(1.0, speed)}
    # 빨라진 만큼 경로 계획도 맞춘다: 막힌 경로를 더 자주 다시 짜고, 추종 오차만큼 장애물 여유를 조금 더 둔다
    k = max(1.0, speed)
    planner_speed_params = {'replan_min_period': 1.0 / k, 'inflation_radius': min(0.40, 0.35 + 0.05 * (k - 1.0))}   # 0.45 면 병실 문이 막힌다

    actions = [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{**common, 'yaml_filename': map_yaml, 'topic_name': prior, 'frame_id': 'map'}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_map', output='screen',
             parameters=[{**common, 'autostart': True, 'node_names': ['map_server']}]),
        Node(package='ares_mission', executable='mission_fsm', name='mission_fsm', output='screen',
             parameters=[mission_cfg, {**common, 'map_topic': prior}]),
        # /robot_task (RobotTask) → 로봇별 /robotN/navigate 로 넘기는 로봇 제어 창구
        Node(package='ares_mission', executable='robot_task_server', name='robot_task_server',
             output='screen', parameters=[common]),
    ]
    if cfg('fake_victims').lower() in ('1', 'true'):
        actions.append(Node(package='ares_mission', executable='fake_victim_detector',
                            name='fake_victim_detector', output='screen',
                            # 세계 지도(벽 + 잔해)로 카메라 가림 검사: 벽 · 잔해 너머 요구조자는 못 본다
                            parameters=[mission_cfg, {**common, 'world_yaml':
                                        world_yaml if os.path.isfile(world_yaml) else ''}]))
    # 로봇마다 같은 노드 묶음, 네임스페이스와 TF 이름만 다르다.
    # 정찰로봇은 기존 웹 데모와 같은 odom/base_link, 보급로봇은 robot2/ 접두어.
    robots = [('robot1', 'odom', 'base_link', 'r1'), ('robot2', 'robot2/odom', 'robot2/base_link', 'r2')]
    for ns, odom, base, key in robots:
        x, y, yaw = (float(cfg(f'{key}_{a}')) for a in ('x', 'y', 'yaw'))
        map_topic = f'/{ns}/costmap' if obstacles else prior
        if obstacles:
            actions += [
                Node(package='ares_mission', executable='fake_lidar', name='fake_lidar', namespace=ns,
                     output='screen', parameters=[{**common, 'world_yaml': world_yaml, 'frame_id': base,
                                                   # lidar_sees_robots:=true 면 상대 로봇도 LiDAR 에 보인다.
                                                   # 기본 끔: costmap 에 지나간 자리가 유령 장애물로 남아 길을 막는다.
                                                   # 로봇끼리 충돌은 mission_fsm 의 양보 규칙(traffic.py)이 막는다.
                                                   'other_odoms': [f'/{o}/odom' for o, *_ in robots if o != ns]
                                                   if cfg('lidar_sees_robots').lower() in ('1', 'true') else ['']}]),
                Node(package='nav2_costmap_2d', executable='nav2_costmap_2d', name='costmap', namespace=ns,
                     output='screen', parameters=[{**common, **costmap_params(ns, base, speed, prior)}]),
                Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_costmap', namespace=ns, output='screen',
                     # bond(생존 신호)는 끈다: bond 는 노드를 이름(costmap)으로만 구분해서
                     # 정찰로봇·보급로봇 costmap 신호가 섞여 서로 '죽었다'고 판단한다
                     parameters=[{**common, 'autostart': True, 'node_names': ['costmap'],
                                  'bond_timeout': 0.0}]),
            ]
        actions += [
            Node(package='tf2_ros', executable='static_transform_publisher', name=f'map_to_{key}_odom',
                 arguments=['--frame-id', 'map', '--child-frame-id', odom], parameters=[common]),
            Node(package='ares_planning', executable='path_planner', name='path_planner', namespace=ns,
                 output='screen', parameters=[planning_cfg, planner_speed_params,
                                              {**common, 'map_yaml': '', 'map_topic': map_topic}]),
            Node(package='ares_control', executable='path_follower', name='path_follower', namespace=ns,
                 output='screen', parameters=[control_cfg, speed_params, common]),
            Node(package='ares_control', executable='fake_go2', name='fake_go2', namespace=ns, output='screen',
                 parameters=[{**common, 'start_x': x, 'start_y': y, 'start_yaw': yaw,
                              'odom_frame': odom, 'base_frame': base}]),
        ]
    if cfg('record').lower() in ('1', 'true'):
        # 11. 관제 · 임무 기록 → SQLite (기본 ~/ares_logs/ares.db)
        actions.append(Node(package='ares_mission', executable='mission_recorder', name='mission_recorder',
                            output='screen', parameters=[{**common, 'db_path': cfg('db_path'),
                                                          'robots': ['robot1', 'robot2']}]))
    if use_mapper:
        actions.append(Node(package='ares_mission', executable='fake_mapper', name='fake_mapper', output='screen',
                            parameters=[{**common, 'prior_map_topic': prior, 'map_topic': '/map',
                                         'robots': ['robot1', 'robot2']}]))
    return actions


def generate_launch_description():
    share = FindPackageShare('ares_mission')
    rosbridge = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('rosbridge_server'), 'launch', 'rosbridge_websocket_launch.xml'])),
        launch_arguments={'port': LaunchConfiguration('port')}.items(),
        condition=IfCondition(LaunchConfiguration('rosbridge')),
    )
    args = [
        DeclareLaunchArgument('map', default_value=PathJoinSubstitution(
            [FindPackageShare('ares_planning'), 'maps', 'test_hospital.yaml'])),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution(
            [share, 'config', 'mission_demo.yaml'])),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rosbridge', default_value='false'),
        DeclareLaunchArgument('fake_victims', default_value='true',
                              description='정찰로봇이 숨긴 요구조자 근처에 가면 자동 발견 (false 면 /victims 직접 발행)'),
        DeclareLaunchArgument('port', default_value='9090'),
        DeclareLaunchArgument('record', default_value='true',
                              description='true: 관제 · 임무 기록을 SQLite 에 남긴다 (mission_recorder)'),
        DeclareLaunchArgument('db_path', default_value=os.path.join('~', 'ares_logs', 'ares.db')),
        DeclareLaunchArgument('prior_map_topic', default_value='/map',
                              description='미리 아는 지도 토픽. /map 이 아니면 /map 은 fake_mapper 가 LiDAR 로 채운다'),
        DeclareLaunchArgument('speed', default_value='2.0',
                              description='시험용 로봇 이동 속도 배율 (1.0 = path_follower.yaml 그대로, 2.0 = 두 배)'),
        DeclareLaunchArgument('obstacles', default_value='true',
                              description='LiDAR + costmap 으로 지도에 없는 장애물을 실시간 반영'),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution(
            [share, 'maps', 'test_hospital_world.yaml']),
            description='가짜 LiDAR 가 보는 실제 세계 지도 (obstacles:=true 일 때)'),
        # 시작 자세는 config 의 robot1_home / robot2_home 과 같게 둔다
        DeclareLaunchArgument('lidar_sees_robots', default_value='false',
                              description='가짜 LiDAR 가 상대 로봇도 보게 (costmap 유령 장애물 주의)'),
        # 기지: 두 로봇이 나란히 (예전처럼 한 줄이면 정찰로봇이 기지로 갈 때 보급로봇 자리를 지나간다)
        DeclareLaunchArgument('r1_x', default_value='-13.0'),
        DeclareLaunchArgument('r1_y', default_value='0.7'),
        DeclareLaunchArgument('r1_yaw', default_value='0.0'),
        DeclareLaunchArgument('r2_x', default_value='-13.0'),
        DeclareLaunchArgument('r2_y', default_value='-0.7'),
        DeclareLaunchArgument('r2_yaw', default_value='0.0'),
    ]
    return LaunchDescription([log_time_format()] + args + [OpaqueFunction(function=_setup), rosbridge])
