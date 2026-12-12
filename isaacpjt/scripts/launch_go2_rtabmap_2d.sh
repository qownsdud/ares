#!/usr/bin/env bash
set -Eeuo pipefail

HEADLESS=false
FULL_SCENE=false
CAMERA_HD=false
NO_RVIZ=false
POLICY_MODE="mixed_74k"

while (( $# > 0 )); do
    case "$1" in
        --headless)
            HEADLESS=true
            NO_RVIZ=true
            shift
            ;;
        --no-rviz)
            NO_RVIZ=true
            shift
            ;;
        --full-scene)
            FULL_SCENE=true
            shift
            ;;
        --camera-hd)
            CAMERA_HD=true
            shift
            ;;
        --policy)
            POLICY_MODE="$2"
            shift 2
            ;;
        *)
            printf '[ERROR] Unknown argument: %s\n' "$1" >&2
            printf 'Usage: %s [--policy mixed_74k|moe_cts|run] [--headless] [--no-rviz] [--full-scene] [--camera-hd]\n' "$0" >&2
            exit 2
            ;;
    esac
done

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-${HOME}/isaacsim}"
SIM_SCRIPT="${SCRIPT_DIR}/run_go2_hospital_mapping.py"
EXPLORER_SCRIPT="${SCRIPT_DIR}/camera_map_explorer.py"
RVIZ_CONFIG="${PROJECT_ROOT}/isaacpjt/config/go2_rtabmap_2d.rviz"

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    printf '[ERROR] ROS 2 Jazzy setup was not found at /opt/ros/jazzy.\n' >&2
    exit 1
fi
if [[ ! -x "${ISAAC_SIM_ROOT}/python.sh" ]]; then
    printf '[ERROR] Isaac Sim python.sh was not found under %s.\n' "${ISAAC_SIM_ROOT}" >&2
    exit 1
fi
for path in "${SIM_SCRIPT}" "${EXPLORER_SCRIPT}" "${RVIZ_CONFIG}"; do
    if [[ ! -f "${path}" ]]; then
        printf '[ERROR] Required file is missing: %s\n' "${path}" >&2
        exit 1
    fi
done

set +u
source /opt/ros/jazzy/setup.bash
set -u

if ! ros2 pkg prefix rtabmap_slam >/dev/null 2>&1; then
    printf '[ERROR] rtabmap_slam is not installed.\n' >&2
    printf 'Install it first with:\n  sudo apt update && sudo apt install -y ros-jazzy-rtabmap-ros\n' >&2
    exit 1
fi

PROCESS_PIDS=()
PROCESS_NAMES=()

# Clean any orphaned rtabmap / explorer processes left by interrupted previous runs
# (duplicate /rtabmap nodes conflict on /map, /tf, and /rtabmap/pause services)
if pgrep -f '/rtabmap_slam/rtabmap' >/dev/null 2>&1; then
    printf '[CLEANUP] Stopping stale orphaned rtabmap process(es)...\n'
    pkill -TERM -f '/rtabmap_slam/rtabmap' 2>/dev/null || true
    sleep 1
    pkill -KILL -f '/rtabmap_slam/rtabmap' 2>/dev/null || true
fi
if pgrep -f 'camera_map_explorer.py' >/dev/null 2>&1; then
    printf '[CLEANUP] Stopping stale camera_map_explorer process(es)...\n'
    pkill -TERM -f 'camera_map_explorer.py' 2>/dev/null || true
fi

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

wait_for_map() {
    local timeout_seconds=120
    local started="${SECONDS}"
    local grid_info width height
    printf '[WAIT] Waiting for RTAB-Map 2D /map...\n'
    while (( SECONDS - started < timeout_seconds )); do
        check_processes || return 1
        grid_info="$(timeout 5s ros2 topic echo /map --once --field info \
            --qos-reliability reliable --qos-durability transient_local \
            2>/dev/null || true)"
        width="$(awk '$1 == "width:" {print $2; exit}' <<< "${grid_info}")"
        height="$(awk '$1 == "height:" {print $2; exit}' <<< "${grid_info}")"
        if [[ "${width}" =~ ^[0-9]+$ && "${height}" =~ ^[0-9]+$ ]] \
            && (( width > 0 && height > 0 )); then
            printf '[READY] /map active: %sx%s cells.\n' "${width}" "${height}"
            return 0
        fi
        sleep 1
    done
    printf '[ERROR] /map did not become ready within %s seconds.\n' "${timeout_seconds}" >&2
    return 1
}

SIM_ARGS=(--policy "${POLICY_MODE}")
if [[ "${HEADLESS}" == true ]]; then
    SIM_ARGS+=(--headless)
fi
if [[ "${FULL_SCENE}" == true ]]; then
    SIM_ARGS+=(--full-scene)
fi
if [[ "${CAMERA_HD}" == true ]]; then
    SIM_ARGS+=(--camera-hd)
fi

start_background "Isaac Sim Unitree Go2" \
    bash -c 'set +u; source /opt/ros/jazzy/setup.bash; set -u; isaac_root="$1"; shift; source "${isaac_root}/setup_ros_env.sh"; exec "${isaac_root}/python.sh" "$@"' \
    _ "${ISAAC_SIM_ROOT}" "${SIM_SCRIPT}" ${SIM_ARGS[@]+"${SIM_ARGS[@]}"}

if [[ "${NO_RVIZ}" == false ]]; then
    start_background "RViz 2D Map Window" \
        rviz2 -d "${RVIZ_CONFIG}" --ros-args -p use_sim_time:=true
fi

wait_for_message /go2/camera/image_raw 240
wait_for_message /go2/camera/depth/image_raw 120
wait_for_message /odom 60

RTABMAP_BIN="$(ros2 pkg prefix rtabmap_slam)/lib/rtabmap_slam/rtabmap"
start_background "RTAB-Map 2D (RGB+Depth)" \
    "${RTABMAP_BIN}" \
    --delete_db_on_start \
    --Rtabmap/DetectionRate 2.0 \
    --Reg/Strategy 0 \
    --Grid/Sensor 1 \
    --Grid/3D false \
    --Grid/RayTracing true \
    --Grid/NormalsSegmentation false \
    --Grid/CellSize 0.05 \
    --Grid/RangeMax 5.5 \
    --Grid/MinGroundHeight -0.10 \
    --Grid/MaxGroundHeight 0.05 \
    --Grid/MaxObstacleHeight 1.8 \
    --Grid/NoiseFilteringRadius 0.06 \
    --Grid/NoiseFilteringMinNeighbors 2 \
    --Grid/ClusterRadius 0.08 \
    --RGBD/ProximityBySpace true \
    --RGBD/AngularUpdate 0.0 \
    --RGBD/LinearUpdate 0.0 \
    --Mem/IncrementalMemory true \
    --ros-args \
    -p use_sim_time:=true \
    -p frame_id:=base \
    -p odom_frame_id:=world \
    -p map_frame_id:=map \
    -p subscribe_rgb:=true \
    -p subscribe_depth:=true \
    -p subscribe_scan:=false \
    -p approx_sync:=true \
    -p approx_sync_max_interval:=0.20 \
    -p sync_queue_size:=30 \
    -p topic_queue_size:=30 \
    -r rgb/image:=/go2/camera/image_raw \
    -r depth/image:=/go2/camera/depth/image_raw \
    -r rgb/camera_info:=/go2/camera/camera_info \
    -r odom:=/odom \
    -r map:=/map

wait_for_map

start_background "Go2 Map+Depth Explorer" \
    python3 "${EXPLORER_SCRIPT}" \
    --base-frame base \
    --depth-topic /go2/camera/depth/image_raw \
    --ros-args -p use_sim_time:=true

printf '[READY] Unitree Go2 2D RTAB-Map + Depth obstacle-avoiding exploration is running.\n'

while true; do
    check_processes || exit 1
    sleep 2
done
