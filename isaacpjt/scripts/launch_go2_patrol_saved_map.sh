#!/usr/bin/env bash
set -Eeuo pipefail

HEADLESS=false
FULL_SCENE=false
NO_RVIZ=false
NO_RGB=false
NO_AUTO_PATROL=false
POLICY_MODE="mixed_74k"
MAX_VX="1.65"
MAP_YAML=""

while (( $# > 0 )); do
    case "$1" in
        --map)
            MAP_YAML="$2"
            shift 2
            ;;
        --max-vx)
            MAX_VX="$2"
            shift 2
            ;;
        --policy)
            POLICY_MODE="$2"
            shift 2
            ;;
        --manual-only)
            NO_AUTO_PATROL=true
            shift
            ;;
        --no-rgb)
            NO_RGB=true
            shift
            ;;
        --no-rviz)
            NO_RVIZ=true
            shift
            ;;
        --headless)
            HEADLESS=true
            NO_RVIZ=true
            shift
            ;;
        --full-scene)
            FULL_SCENE=true
            shift
            ;;
        *)
            printf '[ERROR] Unknown argument: %s\n' "$1" >&2
            printf 'Usage: %s [--map <path.yaml>] [--max-vx 1.65] [--manual-only] [--policy mixed_74k|moe_cts|run] [--no-rgb] [--headless]\n' "$0" >&2
            exit 2
            ;;
    esac
done

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-${HOME}/isaacsim}"
SIM_SCRIPT="${SCRIPT_DIR}/run_go2_hospital_mapping.py"
NAV_SCRIPT="${SCRIPT_DIR}/go2_saved_map_navigator.py"
CTRL_SCRIPT="${SCRIPT_DIR}/go2_local_controller.py"
RVIZ_CONFIG="${PROJECT_ROOT}/isaacpjt/config/go2_rtabmap_2d.rviz"

if [[ -z "${MAP_YAML}" ]]; then
    MAP_YAML="${PROJECT_ROOT}/ares_maps/hospital_light_latest.yaml"
fi

if [[ ! -f "${MAP_YAML}" ]]; then
    printf '[ERROR] Saved map not found: %s\n' "${MAP_YAML}" >&2
    printf 'Run Stage 1 mapping first:\n  bash %s/launch_go2_light_map.sh\n' "${SCRIPT_DIR}" >&2
    exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
set -u

PROCESS_PIDS=()
PROCESS_NAMES=()

for stale in '/rtabmap_slam/rtabmap' 'lightweight_depth_mapper.py' 'go2_global_planner.py' 'go2_saved_map_navigator.py' 'go2_local_controller.py' 'camera_map_explorer.py'; do
    if pgrep -f "${stale}" >/dev/null 2>&1; then
        printf '[CLEANUP] Stopping stale process matching %s...\n' "${stale}"
        pkill -TERM -f "${stale}" 2>/dev/null || true
    fi
done

cleanup() {
    local pid
    for pid in "${PROCESS_PIDS[@]}"; do
        pkill -INT -P "${pid}" 2>/dev/null || true
        kill -INT "${pid}" 2>/dev/null || true
    done
    sleep 1
    for pid in "${PROCESS_PIDS[@]}"; do
        pkill -TERM -P "${pid}" 2>/dev/null || true
        kill -TERM "${pid}" 2>/dev/null || true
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
    printf '[ERROR] Timed out waiting for %s.\n' "${topic}" >&2
    return 1
}

SIM_ARGS=(--policy "${POLICY_MODE}")
if [[ "${HEADLESS}" == true ]]; then
    SIM_ARGS+=(--headless)
fi
if [[ "${FULL_SCENE}" == true ]]; then
    SIM_ARGS+=(--full-scene)
fi
if [[ "${NO_RGB}" == true ]]; then
    SIM_ARGS+=(--no-rgb)
fi

start_background "Isaac Sim Unitree Go2 (${POLICY_MODE} High-Speed Patrol)" \
    bash -c 'set +u; source /opt/ros/jazzy/setup.bash; set -u; isaac_root="$1"; shift; source "${isaac_root}/setup_ros_env.sh"; exec "${isaac_root}/python.sh" "$@"' \
    _ "${ISAAC_SIM_ROOT}" "${SIM_SCRIPT}" ${SIM_ARGS[@]+"${SIM_ARGS[@]}"}

if [[ "${NO_RVIZ}" == false ]]; then
    start_background "RViz 2D Patrol Window" \
        rviz2 -d "${RVIZ_CONFIG}" --ros-args -p use_sim_time:=true
fi

wait_for_message /go2/camera/depth/image_raw 240
wait_for_message /scan 60
wait_for_message /odom 60

NAV_ARGS=(--map "${MAP_YAML}" --base-frame base)
if [[ "${NO_AUTO_PATROL}" == true ]]; then
    NAV_ARGS+=(--no-auto-patrol)
fi

start_background "Stage 2 Saved-Map A* Navigator" \
    python3 "${NAV_SCRIPT}" \
    "${NAV_ARGS[@]}" \
    --ros-args -p use_sim_time:=true

start_background "Go2 Local Controller (30 Hz, max_vx=${MAX_VX}m/s)" \
    python3 "${CTRL_SCRIPT}" \
    --base-frame base \
    --depth-topic /go2/camera/depth/image_raw \
    --camera-info-topic /go2/camera/camera_info \
    --scan-topic /scan \
    --max-vx "${MAX_VX}" \
    --ros-args -p use_sim_time:=true

printf '[READY] Stage 2 High-Speed Patrol on saved map (%s) is running! (Click RViz 2D Goal Pose anytime)\n' "${MAP_YAML}"

while true; do
    check_processes || exit 1
    sleep 2
done
