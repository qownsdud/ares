"""관제 (ares_mission, 원본 그대로) + Nav2 두 대. 개인 저장소의 mission_real_override.launch.py 를 Nav2 용으로 바꾼 것.

    source install/setup.bash && ros2 launch int3/mission_nav2_override.launch.py

원본 mission_real.launch.py 는 path_planner · path_follower 를 항상 함께 띄운다 (/robotN/navigate 이름이 Nav2 와 겹침).
→ 그 launch 는 부르지 않고, 거기서 쓰는 관제 노드 둘 (mission_fsm, robot_task_server) 만 같은 이름 · 같은 방법으로 띄운다.
흐름: mission_fsm → /robot_task → robot_task_server → /robotN/navigate → Nav2 navigate_to_pose (nav2_go2.launch.py 의 remap)
설정은 복사본 mission_nav2.yaml (원본 mission.yaml 은 그대로). 지도 · 고정 변환 · rosbridge 는 nav2_go2.launch.py 가 띄운다.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.realpath(__file__))
NAV2 = os.path.join(HERE, "..", "src", "ares_planning", "launch", "nav2_go2.launch.py")

PASS = ("map", "scan_topic", "start_map", "map_topic", "map_tf_robots", "port", "ros_domain_id")      # nav2_go2.launch.py 로 그대로 넘긴다


def _setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)  # noqa: E731
    sim = {"use_sim_time": True}
    return [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.realpath(NAV2)), launch_arguments={
            "robots": "robot1,robot2", "rosbridge": "true", "retreat_robots": "robot2", **{k: lc(k) for k in PASS}}.items()),
        Node(package="ares_mission", executable="mission_fsm", name="mission_fsm", output="screen",
             parameters=[os.path.expanduser(lc("config")), {**sim, "require_robot2": True}]),
        Node(package="ares_mission", executable="robot_task_server", name="robot_task_server", output="screen", parameters=[sim]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=os.path.join(HERE, "mission_nav2.yaml")),
        DeclareLaunchArgument("scan_topic", default_value="scan_obstacles"),
        DeclareLaunchArgument("map", default_value=os.path.join(HERE, "maps", "hospital_fire_disaster.yaml")),
        DeclareLaunchArgument("start_map", default_value="true", description="false: 저장된 지도를 띄우지 않음 (SLAM)"),
        DeclareLaunchArgument("map_topic", default_value="/map"),
        DeclareLaunchArgument("map_tf_robots", default_value="all", description="map → odom 고정 변환을 낼 로봇: all, robot2, none"),
        DeclareLaunchArgument("port", default_value="9090"),
        DeclareLaunchArgument("ros_domain_id", default_value=os.environ.get("ROS_DOMAIN_ID", "0")),
        OpaqueFunction(function=_setup),
    ])
