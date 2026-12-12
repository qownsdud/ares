"""Go2 N 대 + 라이다 + Nav2 (지도에 없는 잔해와 다른 로봇을 피해 목표까지). Isaac 브리지 · 관제 웹과 같이 쓴다.

    ros2 launch <저장소>/src/ares_planning/launch/nav2_go2.launch.py robots:=robot1,robot2 rosbridge:=true

액션 /<ns>/navigate (nav2_msgs/NavigateToPose). 웹의 /<ns>/goal_pose → 액션, 진행 상태 → /<ns>/plan_status (tools/nav2_goal_relay.py).
path_planner (multi_robot_demo.launch.py) 도 같은 이름 /<ns>/navigate 를 쓰므로 같은 로봇에 둘을 함께 띄우지 말 것.
위치: 브리지 odom 이 이미 map (Isaac 월드) 좌표라 map → <ns>/odom 은 항등 고정 변환 (AMCL 없음).
시계: 브리지의 /clock (use_sim_time true). 속도 명령은 controller_server 가 /<ns>/cmd_vel 로 바로 낸다 (velocity_smoother 없음).
"""
import os
import tempfile

import yaml
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

_PKG = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))      # 저장소 파일을 직접 읽는다 (설치 폴더가 아님)
CONFIG, TOOLS = os.path.join(_PKG, "config"), os.path.join(_PKG, "tools")


def _robot(ns, text, sim, map_tf, retreat=False):
    """로봇 하나의 TF (map → odom) · Nav2 노드 · 웹 연결 노드"""
    tmp = tempfile.NamedTemporaryFile("w", prefix=f"nav2_{ns}_", suffix=".yaml", delete=False, encoding="utf-8")
    text = text.replace("{bt_xml}", os.path.join(CONFIG, "nav2_go2_bt_retreat.xml" if retreat else "nav2_go2_bt.xml"))
    with tmp:
        yaml.dump({ns: yaml.safe_load(text.replace("{ns}", ns))}, tmp, Dumper=_NoAlias, allow_unicode=True)
    # 액션 이름 바꾸기: 액션 하나는 서비스 3개 + 토픽 2개. goal_pose 는 nav2_goal_relay 가 받으므로 bt_navigator 것은 비켜 둔다
    act = [(f"navigate_to_pose/_action/{k}", f"navigate/_action/{k}")
           for k in ("send_goal", "cancel_goal", "get_result", "feedback", "status")] + [("goal_pose", "nav2_goal_pose")]
    names = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]
    out = [LogInfo(msg=f"[nav2_go2] /{ns} 설정 → {tmp.name}")]
    if map_tf:                       # SLAM 이 이 변환을 내면 끈다 (map_tf_robots)
        out.append(Node(package="tf2_ros", executable="static_transform_publisher", name=f"map_to_{ns}_odom",
                        arguments=["--frame-id", "map", "--child-frame-id", f"{ns}/odom"], parameters=[sim]))
    for pkg, exe in zip(("nav2_controller", "nav2_planner", "nav2_behaviors", "nav2_bt_navigator"), names):
        out.append(Node(package=pkg, executable=exe, name=exe, namespace=ns, output="screen",
                        parameters=[tmp.name, sim], remappings=act if exe == "bt_navigator" else []))
    out.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_nav",
                    namespace=ns, output="screen", parameters=[{**sim, "autostart": True, "node_names": names}]))
    out.append(Node(executable=os.path.join(TOOLS, "nav2_goal_relay.py"), name="nav2_goal_relay", namespace=ns,
                    output="screen", parameters=[sim]))
    return out


def _setup(context):
    lc = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    robots = [r.strip() for r in lc("robots").split(",") if r.strip()]
    if not robots or len(set(robots)) != len(robots):
        raise RuntimeError(f"robots 는 쉼표로 나눈 서로 다른 이름: {lc('robots')!r}")
    map_yaml = os.path.abspath(os.path.expanduser(lc("map")))
    params = os.path.expanduser(lc("params")) or os.path.join(CONFIG, "nav2_go2.yaml")
    for path in (map_yaml, params):
        if not os.path.isfile(path):
            raise RuntimeError(f"파일이 없습니다: {path}")
    camera = lc("front_camera").lower() in ("1", "true")
    with open(params, encoding="utf-8") as fh:
        text = (fh.read()
                .replace("{cam_layer}", '"cam_layer", ' if camera else "").replace("{scan_topic}", lc("scan_topic")).replace("{map_topic}", lc("map_topic")))
    sim = {"use_sim_time": True}
    out = [LogInfo(msg=f"[nav2_go2] 로봇 {robots} 지도={map_yaml} 설정={params} "
                           f"앞쪽 카메라 {'켬' if camera else '끔'}, 라이다 /<ns>/{lc('scan_topic')}")]
    if lc("start_map").lower() in ("1", "true"):
        out += [Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
                     parameters=[{**sim, "yaml_filename": map_yaml, "topic_name": "map", "frame_id": "map"}]),
                Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_map",
                     output="screen", parameters=[{**sim, "autostart": True, "node_names": ["map_server"]}])]
    tf_for = robots if lc("map_tf_robots") == "all" else [r.strip() for r in lc("map_tf_robots").split(",")]
    for ns in robots:
        out += _robot(ns, text, sim, ns in tf_for, ns in lc("retreat_robots").split(","))
    if lc("rosbridge").lower() in ("1", "true"):        # 관제 웹
        out.append(IncludeLaunchDescription(AnyLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare("rosbridge_server"), "launch", "rosbridge_websocket_launch.xml"])),
            launch_arguments={"port": lc("port"), "use_sim_time": "true"}.items()))
    return out


class _NoAlias(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True                       # rcl 파라미터 파서는 yaml 별칭 (&, *) 을 못 읽는다


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robots", default_value="robot1", description="로봇 이름 = 네임스페이스, 쉼표로"),
        DeclareLaunchArgument("map", default_value="~/ares_maps/hospital_fire_disaster.yaml"),
        DeclareLaunchArgument("params", default_value="", description="Nav2 설정 (비우면 config/nav2_go2.yaml)"),
        DeclareLaunchArgument("start_map", default_value="true",
                              description="false: 저장된 지도를 띄우지 않음 (SLAM 이 지도를 낼 때)"),
        DeclareLaunchArgument("map_topic", default_value="/map", description="Nav2 가 쓸 지도 토픽"),
        DeclareLaunchArgument("map_tf_robots", default_value="all",
                              description="map → <ns>/odom 고정 변환을 낼 로봇. all, 쉼표 목록 (예: robot2), none"),
        DeclareLaunchArgument("retreat_robots", default_value="",
                              description="출발할 때마다 먼저 뒤로 1 m 물러날 로봇 (쉼표). 사람 앞에 섰다가 돌아 나오는 보급 로봇용"),
        DeclareLaunchArgument("front_camera", default_value="false",
                              description="앞쪽 카메라 깊이도 장애물로 (브리지 --front-cam 필요)"),
        DeclareLaunchArgument("scan_topic", default_value="scan",
                              description="장애물용 라이다: scan, 또는 여러 높이 scan_obstacles (브리지 --lidar-layers 필요)"),
        DeclareLaunchArgument("rosbridge", default_value="false", description="관제 웹용 rosbridge 도 띄움"),
        DeclareLaunchArgument("port", default_value="9090"),
        DeclareLaunchArgument("ros_domain_id", default_value=os.environ.get("ROS_DOMAIN_ID", "0")),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("ros_domain_id")),
        OpaqueFunction(function=_setup),
    ])
