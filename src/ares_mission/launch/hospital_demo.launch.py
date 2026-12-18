"""NVIDIA 공식 병원 지도로 임무 데모 (Isaac · GPU 없이): mission_demo.launch.py 에 지도 · 설정 · 기지만 바꿔 넣는다.

    ros2 launch ares_mission hospital_demo.launch.py                 # 관제 웹 연결 (rosbridge 9090) 까지
    ros2 launch ares_mission hospital_demo.launch.py port:=9091      # rosbridge 포트 바꾸기
    ros2 launch ares_mission hospital_demo.launch.py speed:=1.0      # 이동 속도 원래대로 (기본 2.0 = 두 배)

지도:   maps/carter_hospital_navigation.yaml (NVIDIA Isaac Sim carter_navigation, 1532 x 836 칸, 0.05 m/칸)
        좌표는 Isaac 병원 씬과 같다 (통합 실행 지도와 겹쳐 확인). 웹 관제의 /map 도 이 지도가 된다.
지도 토픽: /hospital/map = 공식 지도 (경로 계획 · 관제 · 웹 [공식 병원])
          /map = fake_mapper 가 LiDAR 로 채워 가는 지도 (웹 [매퍼 지도], 출동하면 비우고 다시 시작)
설정:   config/mission_carter_hospital.yaml (탐색 방 8곳 · 기지 · 가짜 조난자 방)
세계:   가짜 LiDAR 와 가짜 조난자 가림 검사도 같은 지도를 쓴다 (지도에 없는 잔해 없음).
        잔해를 넣어 보려면 world:=/경로/세계지도.yaml

출동:   웹 [출동] 또는 ros2 service call /start_mission std_srvs/srv/Trigger
판단:   웹 후보 창 [지원] / [취소] 또는
        ros2 service call /confirm_victim ares_interfaces/srv/ConfirmVictim "{id: 1, decision: 0}"
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

# config/mission_carter_hospital.yaml 의 robot1_home · robot2_home 과 같아야 한다
R1 = ('2.8', '-0.9', '3.14')
R2 = ('8.0', '-1.6', '3.14')


def generate_launch_description():
    share = FindPackageShare('ares_mission')
    hospital_map = PathJoinSubstitution([share, 'maps', 'carter_hospital_navigation.yaml'])
    args = [
        DeclareLaunchArgument('map', default_value=hospital_map),
        DeclareLaunchArgument('config', default_value=PathJoinSubstitution(
            [share, 'config', 'mission_carter_hospital.yaml'])),
        DeclareLaunchArgument('world', default_value=hospital_map,
                              description='가짜 LiDAR 가 보는 실제 세계 (기본: 지도와 같음)'),
        DeclareLaunchArgument('rosbridge', default_value='true'),
        DeclareLaunchArgument('port', default_value='9090'),
        DeclareLaunchArgument('speed', default_value='2.0'),
        DeclareLaunchArgument('fake_victims', default_value='true'),
        # 공식 병원 지도는 /hospital/map (경로 계획 · 관제 · 웹 [공식 병원]),
        # /map 은 fake_mapper 가 두 로봇의 LiDAR 로 채워 가는 지도 (웹 [매퍼 지도])
        DeclareLaunchArgument('prior_map_topic', default_value='/hospital/map'),
    ]
    demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([share, 'launch', 'mission_demo.launch.py'])),
        launch_arguments={
            **{n: LaunchConfiguration(n) for n in ('map', 'config', 'world', 'rosbridge', 'port', 'speed',
                                                    'fake_victims', 'prior_map_topic')},
            'r1_x': R1[0], 'r1_y': R1[1], 'r1_yaw': R1[2],
            'r2_x': R2[0], 'r2_y': R2[1], 'r2_yaw': R2[2],
        }.items(),
    )
    return LaunchDescription(args + [demo])
