"""int4 의 이동 · 관제 · 웹 연결: 로봇마다 Nav2 (지도 = robot1 이 지금 만들고 있는 /map) + 관제 (원본 mission_fsm, robot_task_server) + rosbridge.
robot2: 관제 → /robot2/navigate (mission_bridge.py 가 목표 자리를 다듬음) → /robot2/nav2_navigate → Nav2 → /robot2/cmd_vel.   robot1: /robot1/navigate 는 mission_bridge.py, Nav2 는 /robot1/nav2_navigate → cmd_vel_nav
map → robot2/odom 은 여기서 고정 변환, map → robot1/odom 은 매퍼가 낸다 (AMCL 없음: odom 이 시뮬레이터 정답 위치)."""
import os, tempfile, yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from ament_index_python.packages import get_package_share_directory as share

C = os.path.join(os.path.dirname(os.path.realpath(__file__)), "config"); SIM = {"use_sim_time": True}


class NoAlias(yaml.SafeDumper):
    def ignore_aliases(self, data): return True


def setup(ctx):
    lc = lambda k: LaunchConfiguration(k).perform(ctx)  # noqa: E731
    text = open(os.path.join(C, "nav2_int4.yaml"), encoding="utf-8").read().replace("{bt_xml}", os.path.join(C, "nav_bt.xml")); out = []
    for ns in ("robot1", "robot2"):
        f = tempfile.NamedTemporaryFile("w", prefix=f"int4_{ns}_", suffix=".yaml", delete=False); yaml.dump({ns: yaml.safe_load(text.replace("{ns}", ns))}, f, Dumper=NoAlias, allow_unicode=True); f.close()
        name = "nav2_navigate"; vel = [("cmd_vel", "cmd_vel_nav")] if ns == "robot1" else []
        act = [(f"navigate_to_pose/_action/{k}", f"{name}/_action/{k}") for k in ("send_goal", "cancel_goal", "get_result", "feedback", "status")]; names = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]
        for pkg, exe in zip(("nav2_controller", "nav2_planner", "nav2_behaviors", "nav2_bt_navigator"), names):
            out.append(Node(package=pkg, executable=exe, name=exe, namespace=ns, output="screen", parameters=[f.name, SIM], remappings=act if exe == "bt_navigator" else vel, respawn=True, respawn_delay=2.0))
        out.append(Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_nav", namespace=ns, output="screen", parameters=[{**SIM, "autostart": True, "node_names": names, "attempt_respawn_reconnection": True}]))
    out.append(Node(package="tf2_ros", executable="static_transform_publisher", name="map_to_robot2_odom", arguments=["--frame-id", "map", "--child-frame-id", "robot2/odom"], parameters=[SIM]))
    if lc("mission") == "true":
        out += [Node(package="ares_mission", executable="mission_fsm", name="mission_fsm", output="screen", parameters=[lc("config"), {**SIM, "map_topic": "/map_web", "time_limit_s": float(lc("time_limit"))}]),
                Node(package="ares_mission", executable="robot_task_server", name="robot_task_server", output="screen", parameters=[SIM])]
    if lc("rosbridge") == "true":       # 웹은 /map 을 구독한다 → 이 묶음에서만 천천히 오는 지도 (/map_ui) 로 바꿔 준다 (웹 코드는 그대로)
        out.append(GroupAction([SetRemap("/map", "/map_ui"), IncludeLaunchDescription(AnyLaunchDescriptionSource(os.path.join(share("rosbridge_server"), "launch", "rosbridge_websocket_launch.xml")), launch_arguments={"port": lc("port"), "use_sim_time": "true"}.items())]))
    return out


def generate_launch_description():
    A = DeclareLaunchArgument
    return LaunchDescription([A("mission", default_value="true"), A("rosbridge", default_value="true"), A("port", default_value="9090"), A("time_limit", default_value="600.0"), A("config", default_value=os.path.join(C, "mission_int4.yaml")), OpaqueFunction(function=setup)])
