#!/usr/bin/env bash
set -Eeuo pipefail

HEADLESS=false
AUTO_PATROL=true
MAX_WAYPOINTS=0

while (( $# > 0 )); do
    case "$1" in
        --headless)
            HEADLESS=true
            shift
            ;;
        --no-patrol)
            AUTO_PATROL=false
            shift
            ;;
        --max-waypoints)
            if (( $# < 2 )); then
                printf '[ERROR] --max-waypoints requires an integer argument.\n' >&2
                exit 2
            fi
            MAX_WAYPOINTS="$2"
            shift 2
            ;;
        *)
            printf '[ERROR] Unknown argument: %s\n' "$1" >&2
            printf 'Usage: %s [--headless] [--no-patrol] [--max-waypoints N]\n' "$0" >&2
            exit 2
            ;;
    esac
done

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-${HOME}/isaacsim}"
SIM_SCRIPT="${SCRIPT_DIR}/run_nova_carter_hospital_mapping.py"
POSE_MARKER_SCRIPT="${SCRIPT_DIR}/publish_nova_carter_pose_marker.py"
CAMERA_CLOUD_SCRIPT="${SCRIPT_DIR}/camera_depth_to_costmap_cloud.py"
PATROL_SCRIPT="${SCRIPT_DIR}/nav2_frontier_explorer.py"
HOSPITAL_SCENE="${PROJECT_ROOT}/isaacpjt/scenes/hospital_fire_disaster.usd"
POINTCLOUD_CONFIG="${PROJECT_ROOT}/isaacpjt/config/nova_carter_pointcloud_to_laserscan.yaml"
SLAM_CONFIG="${PROJECT_ROOT}/isaacpjt/config/nova_carter_slam.yaml"
NAV2_CONFIG="${PROJECT_ROOT}/isaacpjt/config/nova_carter_nav2.yaml"
RVIZ_CONFIG="${PROJECT_ROOT}/isaacpjt/config/nova_carter_slam.rviz"

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    printf '[ERROR] ROS 2 Jazzy setup was not found at /opt/ros/jazzy.\n' >&2
    exit 1
fi
if [[ ! -x "${ISAAC_SIM_ROOT}/python.sh" ]]; then
    printf '[ERROR] Isaac Sim python.sh was not found under %s.\n' "${ISAAC_SIM_ROOT}" >&2
    exit 1
fi
for path in \
    "${SIM_SCRIPT}" \
    "${POSE_MARKER_SCRIPT}" \
    "${CAMERA_CLOUD_SCRIPT}" \
    "${PATROL_SCRIPT}" \
    "${HOSPITAL_SCENE}" \
    "${POINTCLOUD_CONFIG}" \
    "${SLAM_CONFIG}" \
    "${NAV2_CONFIG}" \
    "${RVIZ_CONFIG}"; do
    if [[ ! -f "${path}" ]]; then
        printf '[ERROR] Required file is missing: %s\n' "${path}" >&2
        exit 1
    fi
done

set +u
source /opt/ros/jazzy/setup.bash
set -u

for command_name in ros2 timeout; do
    if ! command -v "${command_name}" >/dev/null 2>&1; then
        printf '[ERROR] Required command is unavailable: %s\n' "${command_name}" >&2
        exit 1
    fi
done
if [[ "${HEADLESS}" == false ]] && ! command -v rviz2 >/dev/null 2>&1; then
    printf '[ERROR] Required command is unavailable: rviz2\n' >&2
    exit 1
fi
for package_name in \
    pointcloud_to_laserscan \
    slam_toolbox \
    nav2_controller \
    nav2_planner \
    nav2_behaviors \
    nav2_bt_navigator \
    nav2_velocity_smoother \
    nav2_lifecycle_manager \
    nav2_map_server; do
    if ! ros2 pkg prefix "${package_name}" >/dev/null 2>&1; then
        printf '[ERROR] ROS 2 package is unavailable: %s\n' "${package_name}" >&2
        exit 1
    fi
done

PROCESS_PIDS=()
PROCESS_NAMES=()
PATROL_PID=""

cleanup() {
    local pid
    if [[ -n "${PATROL_PID}" ]]; then
        kill -INT "${PATROL_PID}" 2>/dev/null || true
    fi
    for pid in "${PROCESS_PIDS[@]}"; do
        kill -INT "${pid}" 2>/dev/null || true
    done
    if [[ -n "${PATROL_PID}" ]]; then
        wait "${PATROL_PID}" 2>/dev/null || true
    fi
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

wait_for_grid() {
    local topic="$1"
    local label="$2"
    local durability="${3:-transient_local}"
    local timeout_seconds=180
    local started="${SECONDS}"
    local grid_info width height
    printf '[WAIT] Waiting for a non-empty %s on %s...\n' "${label}" "${topic}"
    while (( SECONDS - started < timeout_seconds )); do
        check_processes || return 1
        grid_info="$(timeout 5s ros2 topic echo "${topic}" --once --field info \
            --qos-reliability reliable --qos-durability "${durability}" \
            2>/dev/null || true)"
        width="$(awk '$1 == "width:" {print $2; exit}' <<< "${grid_info}")"
        height="$(awk '$1 == "height:" {print $2; exit}' <<< "${grid_info}")"
        if [[ "${width}" =~ ^[0-9]+$ && "${height}" =~ ^[0-9]+$ ]] \
            && (( width > 0 && height > 0 )); then
            printf '[READY] %s has non-zero dimensions: %sx%s cells.\n' \
                "${topic}" "${width}" "${height}"
            return 0
        fi
        sleep 1
    done
    printf '[ERROR] %s did not receive a non-empty grid within %s seconds.\n' \
        "${topic}" "${timeout_seconds}" >&2
    return 1
}

start_background "PointCloud-to-LaserScan" \
    ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
    --ros-args \
    -r cloud_in:=/nova_carter/lidar/points \
    -r scan:=/nova_carter/lidar/scan \
    --params-file "${POINTCLOUD_CONFIG}" \
    -p use_sim_time:=true

start_background "Camera depth-to-costmap cloud" \
    python3 "${CAMERA_CLOUD_SCRIPT}" --ros-args -p use_sim_time:=true

start_background "SLAM Toolbox" \
    ros2 launch slam_toolbox online_async_launch.py \
    "slam_params_file:=${SLAM_CONFIG}" \
    use_sim_time:=true

if [[ "${HEADLESS}" == false ]]; then
    start_background "RViz map window" \
        rviz2 -d "${RVIZ_CONFIG}" --ros-args -p use_sim_time:=true
fi

start_background "Nova Carter pose marker" \
    python3 "${POSE_MARKER_SCRIPT}" --ros-args -p use_sim_time:=true

SIM_EXTRA_ARGS=(--nav2 --lite-scene)
if [[ "${HEADLESS}" == true ]]; then
    SIM_EXTRA_ARGS+=(--headless)
fi

start_background "Isaac Sim hospital mapping (Nav2 /cmd_vel)" \
    bash -c 'set +u; source /opt/ros/jazzy/setup.bash; set -u; isaac_root="$1"; shift; source "${isaac_root}/setup_ros_env.sh"; exec "${isaac_root}/python.sh" "$@"' \
    _ "${ISAAC_SIM_ROOT}" "${SIM_SCRIPT}" "${SIM_EXTRA_ARGS[@]}"

wait_for_message /nova_carter/lidar/scan 240
wait_for_message /nova_carter/camera/obstacle_points 120
wait_for_message /odom 60
wait_for_grid /map "SLAM map"

printf '[INFO] SLAM /map, /odom, and camera cloud are ready. Starting Nav2 stack...\n'

start_background "Nav2 Controller Server" \
    ros2 run nav2_controller controller_server \
    --ros-args \
    --params-file "${NAV2_CONFIG}" \
    -r cmd_vel:=cmd_vel_nav

start_background "Nav2 Planner Server" \
    ros2 run nav2_planner planner_server \
    --ros-args \
    --params-file "${NAV2_CONFIG}"

start_background "Nav2 Behavior Server" \
    ros2 run nav2_behaviors behavior_server \
    --ros-args \
    --params-file "${NAV2_CONFIG}" \
    -r cmd_vel:=cmd_vel_nav

start_background "Nav2 BT Navigator" \
    ros2 run nav2_bt_navigator bt_navigator \
    --ros-args \
    --params-file "${NAV2_CONFIG}"

start_background "Nav2 Velocity Smoother" \
    ros2 run nav2_velocity_smoother velocity_smoother \
    --ros-args \
    --params-file "${NAV2_CONFIG}" \
    -r cmd_vel:=cmd_vel_nav \
    -r cmd_vel_smoothed:=/cmd_vel

sleep 2

start_background "Nav2 Lifecycle Manager" \
    ros2 run nav2_lifecycle_manager lifecycle_manager \
    --ros-args \
    -r __node:=lifecycle_manager_navigation \
    --params-file "${NAV2_CONFIG}"

wait_for_grid /global_costmap/costmap "Nav2 Global Costmap (SLAM + Camera)" transient_local
wait_for_grid /local_costmap/costmap "Nav2 Local Costmap (Camera + Lidar)" volatile
printf '[READY] SLAM + Depth Camera Costmaps + Nav2 stack are active.\n'

if [[ "${AUTO_PATROL}" == true ]]; then
    python3 "${PATROL_SCRIPT}" --ros-args -p use_sim_time:=true &
    PATROL_PID="$!"
    printf '[START] Conservative Frontier Explorer (PID %s)\n' "${PATROL_PID}"
fi

while true; do
    check_processes || exit 1
    sleep 2
done
