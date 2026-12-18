"""robot1 slam_toolbox (online async). 설정은 config/slam_integration.yaml
    mode:=shadow  비교만. 지도 /slam/map (프레임 slam_map). TF slam_map → robot1/odom 은 /slam/tf 로만 낸다
                  (/tf 로 내면 robot1/odom 의 부모가 map, slam_map 둘이 되어 기존 시스템의 map → robot1 변환이 깨진다)
    mode:=on      실제로 쓴다. 지도 /map, TF map → robot1/odom 을 /tf 로 낸다 (매퍼는 이 TF 를 내지 않는다: t1_nodes.py mapper --slam-on).
                  탐색기가 이 지도를 쓰므로 지도를 1초마다 새로 그린다 (그림자 모드는 2초)
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition as T

CFG = os.path.join(os.path.dirname(os.path.realpath(__file__)), "config", "slam_integration.yaml")


def setup(ctx):
    mode = LaunchConfiguration("mode").perform(ctx)
    if mode not in ("shadow", "on"): raise RuntimeError(f"모르는 mode: {mode}")
    on = mode == "on"; remap = [("pose", "/slam/pose")] if on else [("/map", "/slam/map"), ("/map_metadata", "/slam/map_metadata"), ("/map_updates", "/slam/map_updates"), ("pose", "/slam/pose")]
    # TF 듣기는 노드 안의 다른 이름 (transform_listener_impl_...) 이 하므로, slam_toolbox 라는 이름에만 걸면 '내는' TF 만 옮겨진다
    n = LifecycleNode(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox", namespace="", output="screen",
                      parameters=[LaunchConfiguration("params").perform(ctx), {"map_frame": "map" if on else "slam_map", "use_lifecycle_manager": False, **({"map_update_interval": 1.0} if on else {})}], remappings=remap, ros_arguments=[] if on else ["-r", "slam_toolbox:/tf:=/slam/tf"])
    go = lambda t: EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(n), transition_id=t))  # noqa: E731
    return [n, RegisterEventHandler(OnStateTransition(target_lifecycle_node=n, start_state="configuring", goal_state="inactive", entities=[go(T.TRANSITION_ACTIVATE)])), go(T.TRANSITION_CONFIGURE)]


def generate_launch_description(): return LaunchDescription([DeclareLaunchArgument("mode", default_value="shadow"), DeclareLaunchArgument("params", default_value=CFG), OpaqueFunction(function=setup)])
