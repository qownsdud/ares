#!/usr/bin/env bash
set -eo pipefail

scripts_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
project_root="$(cd "${scripts_dir}/../.." && pwd)"
isaac_dir="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
detector_python="${GO2_PERSON_PYTHON:-$HOME/.venvs/go2-person/bin/python}"
bridge_lib="$isaac_dir/exts/isaacsim.ros2.bridge/jazzy/lib"
args=("$@")
trained_weights="$project_root/isaacpjt/models/go2_person_yolo11n.pt"
if [[ -n "${GO2_PERSON_WEIGHTS:-}" ]]; then
    detector_weights="${GO2_PERSON_WEIGHTS}"
elif [[ -f "$trained_weights" ]]; then
    detector_weights="$trained_weights"
else
    detector_weights="$project_root/yolo11n.pt"
    echo "[WARN] Fine-tuned survivor weights are missing; using the original COCO model."
fi
detector_args=(--weights "$detector_weights")
for arg in "${args[@]}"; do
    if [[ "$arg" == --no-person ]]; then
        detector_args+=(--no-person)
    elif [[ "$arg" == --help || "$arg" == -h ]]; then
        echo "Usage: bash $0 [--headless] [--no-person] [--person-usd PATH]"
        exit 0
    fi
done

if [[ ! -x "$isaac_dir/python.sh" || ! -d "$bridge_lib" ]]; then
    echo "Set ISAAC_SIM_ROOT to an Isaac Sim 5.1 installation with the Jazzy bridge." >&2
    exit 1
fi
if [[ ! -x "$detector_python" || ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "Install ROS 2 Jazzy and set up the detector environment as described in README.md." >&2
    exit 1
fi

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
pids=()
sim_pid=
cleanup() {
    if [[ -n "$sim_pid" ]]; then
        kill -TERM -- "-$sim_pid" 2>/dev/null || true
    fi
    if (( ${#pids[@]} )); then
        kill "${pids[@]}" 2>/dev/null || true
        wait "${pids[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

(
    source /opt/ros/jazzy/setup.bash
    exec "$detector_python" "$scripts_dir/go2_person_detector.py" "${detector_args[@]}"
) &
pids+=("$!")

(
    source /opt/ros/jazzy/setup.bash
    exec rviz2 -d "$scripts_dir/../config/go2_person_test.rviz"
) &
pids+=("$!")

# Isaac Sim 5.1 uses its own Python 3.11 Jazzy bridge, not the system ROS Python.
setsid env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH     ROS_DISTRO=jazzy LD_LIBRARY_PATH="$bridge_lib"     "$isaac_dir/python.sh" "$scripts_dir/run_go2_person_test.py" "${args[@]}" &
pids+=("$!")
sim_pid=$!
wait -n "${pids[@]}"
