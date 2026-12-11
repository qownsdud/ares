#!/usr/bin/env bash
set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-${HOME}/isaacsim}"
SIM_SCRIPT="${SCRIPT_DIR}/run_nova_carter_hospital_mapping.py"
HOSPITAL_SCENE="${PROJECT_ROOT}/isaacpjt/scenes/hospital_fire_disaster.usd"
POINTCLOUD_CONFIG="${PROJECT_ROOT}/isaacpjt/config/nova_carter_pointcloud_to_laserscan.yaml"
SLAM_CONFIG="${PROJECT_ROOT}/isaacpjt/config/nova_carter_slam.yaml"
RVIZ_CONFIG="${PROJECT_ROOT}/isaacpjt/config/nova_carter_slam.rviz"

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    printf '[ERROR] ROS 2 Jazzy setup was not found at /opt/ros/jazzy.\n' >&2
    exit 1
fi
if [[ ! -x "${ISAAC_SIM_ROOT}/python.sh" ]]; then
    printf '[ERROR] Isaac Sim python.sh was not found under %s.\n' "${ISAAC_SIM_ROOT}" >&2
    exit 1
fi
for path in "${SIM_SCRIPT}" "${HOSPITAL_SCENE}" "${POINTCLOUD_CONFIG}" "${SLAM_CONFIG}" "${RVIZ_CONFIG}"; do
    if [[ ! -f "${path}" ]]; then
        printf '[ERROR] Required file is missing: %s\n' "${path}" >&2
        exit 1
    fi
done

set +u
source /opt/ros/jazzy/setup.bash
set -u

for command_name in ros2 rviz2 timeout; do
    if ! command -v "${command_name}" >/dev/null 2>&1; then
        printf '[ERROR] Required command is unavailable: %s\n' "${command_name}" >&2
        exit 1
    fi
done
for package_name in pointcloud_to_laserscan slam_toolbox; do
    if ! ros2 pkg prefix "${package_name}" >/dev/null 2>&1; then
        printf '[ERROR] ROS 2 package is unavailable: %s\n' "${package_name}" >&2
        exit 1
    fi
done

PROCESS_PIDS=()
PROCESS_NAMES=()

cleanup() {
    local pid
    for pid in "${PROCESS_PIDS[@]}"; do
        kill -INT "${pid}" 2>/dev/null || true
    done
    for pid in "${PROCESS_PIDS[@]}"; do
        wait "${pid}" 2>/dev/null || true
    done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

start_background() {
    local name="$1"
    shift
    "$@" &
    PROCESS_PIDS+=("$!")
    PROCESS_NAMES+=("${name}")
    printf '[START] %s (PID %s)\n' "${name}" "$!"
}

check_processes() {
    local index pid status
    for index in "${!PROCESS_PIDS[@]}"; do
        pid="${PROCESS_PIDS[index]}"
        if ! kill -0 "${pid}" 2>/dev/null; then
            status=0
            wait "${pid}" || status=$?
            printf '[ERROR] %s exited with status %s.\n' \
                "${PROCESS_NAMES[index]}" "${status}" >&2
            return 1
        fi
    done
}

wait_for_message() {
    local topic="$1"
    local timeout_seconds="$2"
    local started="${SECONDS}"
    printf '[WAIT] Waiting for a message on %s...\n' "${topic}"
    while (( SECONDS - started < timeout_seconds )); do
        check_processes || return 1
        if timeout 3s ros2 topic echo "${topic}" --once \
            --qos-reliability best_effort >/dev/null 2>&1; then
            printf '[READY] Receiving messages on %s.\n' "${topic}"
            return 0
        fi
        sleep 1
    done
    printf '[ERROR] Timed out waiting for %s. Check the process output above.\n' \
        "${topic}" >&2
    return 1
}

wait_for_map() {
    local timeout_seconds=180
    local started="${SECONDS}"
    local map_info width height
    printf '[WAIT] Waiting for a non-empty SLAM map on /map...\n'
    while (( SECONDS - started < timeout_seconds )); do
        check_processes || return 1
        map_info="$(timeout 5s ros2 topic echo /map --once --field info \
            --qos-reliability reliable --qos-durability transient_local \
            2>/dev/null || true)"
        width="$(awk '$1 == "width:" {print $2; exit}' <<< "${map_info}")"
        height="$(awk '$1 == "height:" {print $2; exit}' <<< "${map_info}")"
        if [[ "${width}" =~ ^[0-9]+$ && "${height}" =~ ^[0-9]+$ ]] \
            && (( width > 0 && height > 0 )); then
            printf '[READY] /map has non-zero dimensions: %sx%s cells.\n' \
                "${width}" "${height}"
            return 0
        fi
        sleep 1
    done
    printf '[ERROR] /map did not receive a non-empty grid within %s seconds.\n' \
        "${timeout_seconds}" >&2
    return 1
}

start_background "PointCloud-to-LaserScan" \
    ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
    --ros-args \
    -r cloud_in:=/nova_carter/lidar/points \
    -r scan:=/nova_carter/lidar/scan \
    --params-file "${POINTCLOUD_CONFIG}" \
    -p use_sim_time:=true

start_background "SLAM Toolbox" \
    ros2 launch slam_toolbox online_async_launch.py \
    "slam_params_file:=${SLAM_CONFIG}" \
    use_sim_time:=true

start_background "RViz map window" \
    rviz2 -d "${RVIZ_CONFIG}" --ros-args -p use_sim_time:=true

start_background "Isaac Sim hospital mapping" \
    bash -c 'source /opt/ros/jazzy/setup.bash; source "$1/setup_ros_env.sh"; exec "$1/python.sh" "$2"' \
    _ "${ISAAC_SIM_ROOT}" "${SIM_SCRIPT}"

wait_for_message /nova_carter/lidar/scan 240
wait_for_map
printf '[READY] SLAM map is publishing. RViz is configured with Fixed Frame "map".\n'

while true; do
    check_processes || exit 1
    sleep 2
done
