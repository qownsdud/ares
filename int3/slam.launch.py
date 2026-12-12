"""robot1 라이다로 slam_toolbox (공식 online_async_launch.py 를 부른다).

    ros2 launch int3/slam.launch.py                비교만: 지도를 /slam_map 으로 내고 TF 는 내지 않는다 (Nav2 는 그대로)
    ros2 launch int3/slam.launch.py mode:=live     실제 사용: 지도를 /map 으로, TF map → robot1/odom 도 낸다
                                                   (Nav2 는 start_map:=false map_tf_robots:=robot2 로 띄울 것)
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap

HERE = os.path.dirname(os.path.realpath(__file__))


def _setup(context):
    mode = LaunchConfiguration("mode").perform(context)
    if mode not in ("compare", "live"):
        raise RuntimeError(f"mode 는 compare 또는 live: {mode}")
    live = mode == "live"
    with open(os.path.join(HERE, "slam.yaml"), encoding="utf-8") as f:
        cfg = yaml.safe_load(f)
    cfg["slam_toolbox"]["ros__parameters"]["transform_publish_period"] = 0.05 if live else 0.0      # 0 = TF 를 내지 않음
    with tempfile.NamedTemporaryFile("w", prefix="slam_", suffix=".yaml", delete=False, encoding="utf-8") as f:
        yaml.safe_dump(cfg, f)
    official = os.path.join(get_package_share_directory("slam_toolbox"), "launch", "online_async_launch.py")
    remaps = [] if live else [SetRemap("/map", "/slam_map"), SetRemap("/map_metadata", "/slam_map_metadata")]
    return [GroupAction([*remaps, IncludeLaunchDescription(PythonLaunchDescriptionSource(official), launch_arguments={
        "slam_params_file": f.name, "use_sim_time": "true"}.items())])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("mode", default_value="compare", description="compare 또는 live"),
                              OpaqueFunction(function=_setup)])
