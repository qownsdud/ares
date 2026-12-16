#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$root_dir/install/setup.bash" ]]; then
    source "$root_dir/install/setup.bash"
fi
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-102}"

ros2 run rqt_image_view rqt_image_view /robot1/camera/detection/image_raw &
rgb_pid=$!
ros2 run rqt_image_view rqt_image_view /robot1/camera/thermal/image_raw &
thermal_pid=$!

cleanup() {
    kill "$rgb_pid" "$thermal_pid" 2>/dev/null || true
    wait "$rgb_pid" "$thermal_pid" 2>/dev/null || true
}
trap cleanup INT TERM EXIT
wait
