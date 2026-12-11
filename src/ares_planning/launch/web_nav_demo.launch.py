"""웹 관제 내비게이션 데모 (Isaac 없이): 지도 클릭 → A* 경로 → 가짜 Go2 가 따라감.

    ros2 launch ares_planning web_nav_demo.launch.py
    ros2 launch ares_planning web_nav_demo.launch.py map:=/path/to/map.yaml start_x:=-4.8 start_y:=4.0
    ros2 launch ares_planning web_nav_demo.launch.py use_fake_go2:=false   # Isaac Go2 (run_bridge.sh) 사용

실행되는 것
    /map_server + /lifecycle_manager_map (autostart)   /map (OccupancyGrid, TRANSIENT_LOCAL)
    static_transform_publisher                          TF map → odom (항등)
    /robot1/path_planner                                goal_pose → plan, plan_status
    /robot1/path_follower                               plan + odom → cmd_vel (20 Hz), follow_status
    /robot1/fake_go2                                    cmd_vel → odom (50 Hz) + TF odom → base_link
                                                        (use_fake_go2:=false 면 띄우지 않음: Isaac 브리지
                                                         isaacpjt/scripts/run_bridge.sh 가 같은 토픽을 낸다)
    rosbridge_websocket                                 ws://0.0.0.0:<port> (기본 9090)

웹 UI 는 별도 터미널에서: cd ui_web && npm run dev
ui_mock(ares_ui) 은 이 데모에서 실행하지 않는다 (같은 /robot1/odom 을 발행해 충돌).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

DEFAULT_MAP = os.path.join("~", "ares_maps", "hospital_fire_disaster.yaml")
NS = "robot1"


def _floats(context, *names):
    return [float(LaunchConfiguration(n).perform(context)) for n in names]


def _setup(context):
    map_yaml = os.path.abspath(os.path.expanduser(LaunchConfiguration("map").perform(context)))
    if not os.path.isfile(map_yaml):
        raise RuntimeError(f"지도 파일이 없습니다: {map_yaml} (map:=/경로/지도.yaml 로 지정)")
    sx, sy, syaw = _floats(context, "start_x", "start_y", "start_yaw")
    sim = LaunchConfiguration("use_sim_time").perform(context).lower() in ("1", "true")
    use_fake = LaunchConfiguration("use_fake_go2").perform(context).lower() in ("1", "true")
    common = {"use_sim_time": sim}

    planning_cfg = PathJoinSubstitution([FindPackageShare("ares_planning"), "config", "path_planner.yaml"])
    control_cfg = PathJoinSubstitution([FindPackageShare("ares_control"), "config", "path_follower.yaml"])

    actions = [
        LogInfo(msg=f"[web_nav_demo] 지도: {map_yaml}, " + (
            f"fake_go2 시작 ({sx}, {sy}, {syaw})" if use_fake else
            "use_fake_go2:=false → /robot1/odom · cmd_vel 은 Isaac 브리지 (isaacpjt/scripts/run_bridge.sh)")),
        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
             parameters=[{**common, "yaml_filename": map_yaml, "topic_name": "map", "frame_id": "map"}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_map", output="screen",
             parameters=[{**common, "autostart": True, "node_names": ["map_server"]}]),
        Node(package="tf2_ros", executable="static_transform_publisher", name="map_to_odom",
             arguments=["--frame-id", "map", "--child-frame-id", "odom"],
             parameters=[common]),
        Node(package="ares_planning", executable="path_planner", name="path_planner",
             namespace=NS, output="screen",
             parameters=[planning_cfg, {**common, "map_yaml": "", "map_topic": "/map"}]),
        Node(package="ares_control", executable="path_follower", name="path_follower",
             namespace=NS, output="screen", parameters=[control_cfg, common]),
    ]
    if use_fake:
        actions.append(Node(package="ares_control", executable="fake_go2", name="fake_go2",
                            namespace=NS, output="screen",
                            parameters=[{**common, "start_x": sx, "start_y": sy, "start_yaw": syaw}]))
    return actions


def generate_launch_description():
    rosbridge = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("rosbridge_server"), "launch", "rosbridge_websocket_launch.xml"])),
        launch_arguments={"port": LaunchConfiguration("port"),
                          "use_sim_time": LaunchConfiguration("use_sim_time")}.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value=DEFAULT_MAP,
                              description="map_server 형식 지도 yaml (~ 사용 가능)"),
        DeclareLaunchArgument("start_x", default_value="-4.8", description="가짜 Go2 시작 x [m]"),
        DeclareLaunchArgument("start_y", default_value="4.0", description="가짜 Go2 시작 y [m]"),
        DeclareLaunchArgument("start_yaw", default_value="0.0", description="가짜 Go2 시작 yaw [rad]"),
        DeclareLaunchArgument("port", default_value="9090", description="rosbridge websocket 포트"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("use_fake_go2", default_value="true",
                              description="false 면 fake_go2 를 띄우지 않는다 (Isaac Go2 브리지 사용)"),
        OpaqueFunction(function=_setup),
        rosbridge,
    ])
