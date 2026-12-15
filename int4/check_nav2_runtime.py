#!/usr/bin/env python3
"""Read-only local dependency check. Does not start nodes or send motion goals.

Run with the ROS 2 Jazzy system Python, after sourcing ROS and this workspace.
Passing this check is NOT a runtime, plugin loading, DDS, or simulation test.
"""
from __future__ import annotations

import importlib
import os
import platform
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

PACKAGES = (
    "nav2_common", "nav2_msgs", "nav2_controller", "nav2_planner", "nav2_navfn_planner",
    "nav2_smoother", "nav2_behaviors", "nav2_bt_navigator", "nav2_costmap_2d",
    "nav2_lifecycle_manager", "dwb_core", "dwb_plugins", "dwb_critics", "ares_interfaces",
)
PLUGINS = {
    "nav2_navfn_planner": {"nav2_navfn_planner::NavfnPlanner"},
    "nav2_controller": {"nav2_controller::PoseProgressChecker", "nav2_controller::SimpleGoalChecker"},
    "nav2_smoother": {"nav2_smoother::SimpleSmoother"},
    "nav2_behaviors": {"nav2_behaviors::BackUp", "nav2_behaviors::Wait", "nav2_behaviors::Spin"},
    "nav2_costmap_2d": {"nav2_costmap_2d::KeepoutFilter", "nav2_costmap_2d::ObstacleLayer", "nav2_costmap_2d::InflationLayer"},
    "dwb_core": {"dwb_core::DWBLocalPlanner"},
}
ACTION_FIELDS = {
    "ComputePathToPose": ("goal", "use_start", "planner_id"),
    "SmoothPath": ("path", "smoother_id", "max_smoothing_duration", "check_for_collisions"),
    "FollowPath": ("path", "controller_id", "goal_checker_id", "progress_checker_id"),
    "BackUp": ("target", "speed", "time_allowance"),
    "Spin": ("target_yaw", "time_allowance"),
    "Wait": ("time",),
}


def declared_plugins(directory: Path) -> set[str]:
    """Inspect plugin XML declarations without loading executable libraries."""
    found = set()
    for path in directory.rglob("*.xml"):
        try:
            root = ET.parse(path).getroot()
        except (OSError, ET.ParseError):
            continue
        for entry in root.iter("class"):
            found.update(entry.attrib.get(key, "") for key in ("type", "name"))
    return found


def main() -> int:
    failures = []
    def check(label, function):
        try:
            function()
            print(f"PASS {label}")
        except Exception as exc:
            failures.append(label)
            print(f"FAIL {label}: {exc}")
    def require(condition, message):
        if not condition:
            raise RuntimeError(message)
    print(f"Python {platform.python_version()} ({sys.executable})")
    check("ROS distro", lambda: require(os.environ.get("ROS_DISTRO") == "jazzy", "source /opt/ros/jazzy/setup.bash"))
    check("target Python", lambda: require(sys.version_info[:2] == (3, 12), "expected ROS2 Jazzy Ubuntu 24.04 system Python 3.12"))
    for module in ("rclpy", "tf2_ros", "numpy", "cv2", "yaml", "ares_interfaces.msg"):
        check(f"import {module}", lambda name=module: importlib.import_module(name))
    def launch_api():
        module = importlib.import_module("nav2_common.launch")
        require(hasattr(module, "ReplaceString") and hasattr(module, "RewrittenYaml"), "missing launch utility")
    check("Nav2 launch utilities", launch_api)
    for package in PACKAGES:
        def inspect(name=package):
            index = importlib.import_module("ament_index_python.packages")
            share = Path(index.get_package_share_directory(name))
            missing = PLUGINS.get(name, set()) - declared_plugins(share)
            require(not missing, "plugin declarations not found: " + ", ".join(sorted(missing)))
        check(f"package/plugins {package}", inspect)
    for action, fields in ACTION_FIELDS.items():
        def inspect(name=action, required=fields):
            cls = getattr(importlib.import_module("nav2_msgs.action"), name)
            message = cls.Goal()
            require(all(hasattr(message, field) for field in required), "generated action schema mismatch")
        check(f"schema {action}", inspect)
    print("NOT CHECKED: lifecycle activation, TF/DDS traffic, plugin execution, Isaac motion, collision behavior.")
    print(f"Result: {len(failures)} failed check(s). No nodes or motion goals were started.")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
