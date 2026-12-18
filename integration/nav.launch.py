"""Launch the version1 two-robot Nav2, mission, and web bridge stack.

Keep mission action endpoints, TF ownership, and robot2 parameters. Robot1
adds a smoother and uses a separate overlay; internal path topics are remapped.
Robot1 exploration uses ComputePathToPose/SmoothPath/FollowPath. Mission goals
continue to use NavigateToPose; the bridge serializes these two action owners.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from nav2_config import robot_configuration

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from nav2_common.launch import ReplaceString, RewrittenYaml

CONFIG_DIR = os.path.join(os.path.dirname(os.path.realpath(__file__)), "config")
SIM_TIME = {"use_sim_time": True}
ROBOT_NAMESPACES = ("robot1", "robot2")

# Keep package/executable pairs together so the lifecycle list cannot drift
# from the servers actually launched. Robot1 additionally starts a smoother.
NAV2_SERVERS = (
    ("nav2_controller", "controller_server"),
    ("nav2_planner", "planner_server"),
    ("nav2_behaviors", "behavior_server"),
    ("nav2_bt_navigator", "bt_navigator"),
)
ACTION_ENDPOINTS = ("send_goal", "cancel_goal", "get_result", "feedback", "status")


class NoAlias(yaml.SafeDumper):
    """Retain version1's alias-free parameter files for ROS consumers.

    nav2_integration.yaml deliberately shares obstacle/inflation settings with YAML
    anchors. RewrittenYaml can emit those aliases again; do not remove this
    final serialization step without checking the ROS parameter parser.
    """

    def ignore_aliases(self, data):
        return True


def robot_parameters(context, namespace: str) -> str:
    """Resolve the existing placeholders and namespace through Nav2 utilities.

    The base stays in nav2_integration.yaml/nav_bt.xml; nav2_robot1.yaml overrides only robot1.
    Materialize once per robot, as in version1, then share the resulting path
    among the robot's servers. Robot2 remains on its original RPP configuration.
    """
    substituted = ReplaceString(
        source_file=os.path.join(CONFIG_DIR, "nav2_integration.yaml"),
        replacements={
            "{bt_xml}": os.path.join(CONFIG_DIR, "nav_bt.xml"),
            "{ns}": namespace,
        },
    ).perform(context)
    try:
        namespaced = RewrittenYaml(
            source_file=substituted,
            root_key=namespace,
            param_rewrites={},
            convert_types=False,
        ).perform(context)
    finally:
        # ReplaceString's intermediate is no longer needed after rewriting.
        os.unlink(substituted)

    with open(namespaced, encoding="utf-8") as stream:
        parameters = yaml.safe_load(stream)
    with open(os.path.join(CONFIG_DIR, "nav2_robot1.yaml"), encoding="utf-8") as stream:
        override = yaml.safe_load(stream)
    parameters[namespace] = robot_configuration(
        parameters[namespace], override, namespace,
        float(LaunchConfiguration("max_vx").perform(context)))
    with open(namespaced, "w", encoding="utf-8") as stream:
        yaml.dump(parameters, stream, Dumper=NoAlias, allow_unicode=True)
    return namespaced


def navigation_nodes(context, namespace: str) -> list:
    """Build a namespaced stack; only robot1 receives the exploration additions."""
    parameter_file = robot_parameters(context, namespace)
    velocity_remaps = [("cmd_vel", "cmd_vel_nav")] if namespace == "robot1" else []
    action_remaps = [
        (f"navigate_to_pose/_action/{endpoint}", f"nav2_navigate/_action/{endpoint}")
        for endpoint in ACTION_ENDPOINTS
    ]
    servers = list(NAV2_SERVERS)
    if namespace == "robot1":
        servers.insert(2, ("nav2_smoother", "smoother_server"))
    server_names = [executable for _, executable in servers]
    nodes = []
    for package, executable in servers:
        remaps = list(action_remaps if executable == "bt_navigator" else velocity_remaps)
        if namespace == "robot1" and executable == "planner_server":
            remaps.append(("plan", "plan_nav2_raw"))
        nodes.append(
            Node(
                package=package,
                executable=executable,
                name=executable,
                namespace=namespace,
                output="screen",
                parameters=[parameter_file, SIM_TIME],
                remappings=remaps,
                respawn=True,
                respawn_delay=2.0,
            )
        )
    nodes.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_nav",
            namespace=namespace,
            output="screen",
            parameters=[{
                **SIM_TIME,
                "autostart": True,
                "node_names": server_names,
                "attempt_respawn_reconnection": True,
            }],
        )
    )
    return nodes


def setup(context):
    """Keep the original mission/TF/web setup around the Nav2 server stacks."""
    def value(name):
        return LaunchConfiguration(name).perform(context)

    actions = []
    for namespace in ROBOT_NAMESPACES:
        actions.extend(navigation_nodes(context, namespace))

    # map -> robot1/odom remains the mapper's responsibility, not this launch.
    actions.append(
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="map_to_robot2_odom",
            arguments=["--frame-id", "map", "--child-frame-id", "robot2/odom"],
            parameters=[SIM_TIME],
        )
    )
    if value("mission") == "true":
        actions.extend([
            Node(
                package="ares_mission",
                executable="mission_fsm",
                name="mission_fsm",
                output="screen",
                parameters=[value("config"), {
                    **SIM_TIME,
                    "map_topic": "/map_web",
                    # 0 = 제한 없음. mission_fsm 은 0 을 받지 않으므로 (time_limit_s > 0) 아주 큰 값으로 넘긴다
                    "time_limit_s": float(value("time_limit")) or 1e9,
                }],
            ),
            Node(
                package="ares_mission",
                executable="robot_task_server",
                name="robot_task_server",
                output="screen",
                parameters=[SIM_TIME],
            ),
        ])
    if value("rosbridge") == "true":
        # Remap only inside the rosbridge group; leave the web code untouched.
        actions.append(
            GroupAction([
                SetRemap("/map", "/map_ui"),
                IncludeLaunchDescription(
                    AnyLaunchDescriptionSource(os.path.join(
                        get_package_share_directory("rosbridge_server"),
                        "launch",
                        "rosbridge_websocket_launch.xml",
                    )),
                    launch_arguments={
                        "port": value("port"),
                        "use_sim_time": "true",
                    }.items(),
                ),
            ])
        )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mission", default_value="true"),
        DeclareLaunchArgument("rosbridge", default_value="true"),
        DeclareLaunchArgument("port", default_value="9090"),
        DeclareLaunchArgument("time_limit", default_value="0", description="임무 제한 시간 [s]. 0 = 제한 없음"),
        DeclareLaunchArgument("max_vx", default_value="1.0"),
        DeclareLaunchArgument(
            "config", default_value=os.path.join(CONFIG_DIR, "mission_integration.yaml")
        ),
        OpaqueFunction(function=setup),
    ])
