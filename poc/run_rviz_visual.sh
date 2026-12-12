#!/usr/bin/env bash
set -euo pipefail

POC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

set +u
source /opt/ros/jazzy/setup.bash
set -u

export ROS_DOMAIN_ID="${ARES_ROS_DOMAIN_ID:-155}"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

exec rviz2 -d "$POC_DIR/ares_visual.rviz" --ros-args -p use_sim_time:=true
