#!/usr/bin/env bash
set -Eeuo pipefail

HEADLESS=false
FULL_SCENE=false
CAMERA_HD=false
NO_RVIZ=false
NO_RGB=false
NO_YOLO=false
POLICY_MODE="mixed_74k"
WALL_SIDE="left"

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
        --no-rgb)
            NO_RGB=true
            NO_YOLO=true
            shift
            ;;
        --no-yolo)
            NO_YOLO=true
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
        --wall-side)
            WALL_SIDE="$2"
            shift 2
            ;;
        *)
            printf '[ERROR] Unknown argument: %s\n' "$1" >&2
            printf 'Usage: %s [--wall-side left|right] [--policy mixed_74k|moe_cts|run] [--no-rgb] [--no-yolo] [--headless] [--no-rviz] [--full-scene] [--camera-hd]\n' "$0" >&2
            exit 2
            ;;
    esac
done

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
ISAAC_SIM_ROOT="${ISAAC_SIM_ROOT:-${HOME}/isaacsim}"
SIM_SCRIPT="${SCRIPT_DIR}/run_go2_hospital_mapping.py"
MAPPER_SCRIPT="${SCRIPT_DIR}/lightweight_depth_mapper.py"
PLANNER_SCRIPT="${SCRIPT_DIR}/go2_global_planner.py"
CTRL_SCRIPT="${SCRIPT_DIR}/go2_local_controller.py"
PERSON_SCRIPT="${SCRIPT_DIR}/go2_hospital_person_mapper.py"
SUPPORT_SCRIPT="${SCRIPT_DIR}/go2_support_navigator.py"
PERSON_PYTHON="${GO2_PERSON_PYTHON:-${HOME}/.venvs/go2-person/bin/python}"
TRAINED_YOLO_WEIGHTS="${PROJECT_ROOT}/isaacpjt/models/go2_person_yolo11n.pt"
BASE_YOLO_WEIGHTS="${PROJECT_ROOT}/yolo11n.pt"
if [[ -n "${GO2_PERSON_WEIGHTS:-}" ]]; then
    YOLO_WEIGHTS="${GO2_PERSON_WEIGHTS}"
elif [[ -f "${TRAINED_YOLO_WEIGHTS}" ]]; then
    YOLO_WEIGHTS="${TRAINED_YOLO_WEIGHTS}"
else
    YOLO_WEIGHTS="${BASE_YOLO_WEIGHTS}"
    printf '[WARN] Fine-tuned survivor weights are missing; using the original COCO model. Train with README.md or set GO2_PERSON_WEIGHTS.\n'
fi
YOLO_IMGSZ="${GO2_PERSON_IMGSZ:-640}"
YOLO_CONFIDENCE="${GO2_PERSON_CONFIDENCE:-0.35}"
RVIZ_CONFIG="${PROJECT_ROOT}/isaacpjt/config/go2_rtabmap_2d.rviz"

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    printf '[ERROR] ROS 2 Jazzy setup was not found at /opt/ros/jazzy.\n' >&2
    exit 1
fi
if [[ ! -x "${ISAAC_SIM_ROOT}/python.sh" ]]; then
    printf '[ERROR] Isaac Sim python.sh was not found under %s.\n' "${ISAAC_SIM_ROOT}" >&2
    exit 1
fi
for path in "${SIM_SCRIPT}" "${MAPPER_SCRIPT}" "${PLANNER_SCRIPT}" "${CTRL_SCRIPT}" "${SUPPORT_SCRIPT}" "${RVIZ_CONFIG}"; do
    if [[ ! -f "${path}" ]]; then
        printf '[ERROR] Required file is missing: %s\n' "${path}" >&2
        exit 1
    fi
done

set +u
source /opt/ros/jazzy/setup.bash
set -u

PROCESS_PIDS=()
PROCESS_NAMES=()

# Ensure no stale mappers/planners/controllers/detectors collide on /map, /scan, or /cmd_vel
for stale in '/rtabmap_slam/rtabmap' 'lightweight_depth_mapper.py' 'go2_global_planner.py' 'go2_local_controller.py' 'go2_hospital_person_mapper.py' 'go2_support_navigator.py' 'camera_map_explorer.py'; do
    if pgrep -f "${stale}" >/dev/null 2>&1; then
        printf '[CLEANUP] Stopping stale process matching %s...\n' "${stale}"
        pkill -TERM -f "${stale}" 2>/dev/null || true
        for attempt in {1..50}; do
            if ! pgrep -f "${stale}" >/dev/null 2>&1; then
                break
            fi
            sleep 0.1
        done
        if pgrep -f "${stale}" >/dev/null 2>&1; then
            printf '[ERROR] Process matching %s did not stop; refusing to start a second map publisher.\n' "${stale}" >&2
            exit 1
        fi
    fi
done

archive_previous_map_outputs() {
    local maps_dir="${PROJECT_ROOT}/ares_maps"
    local run_id
    local archive_dir
    local output
    local archived=false
    local outputs=(
        "${maps_dir}/hospital_light_latest.pgm"
        "${maps_dir}/hospital_light_latest.yaml"
        "${maps_dir}/hospital_light_latest_with_people.png"
        "${maps_dir}/detected_people.json"
    )

    run_id="$(date +%Y%m%d_%H%M%S)_$$"
    archive_dir="${maps_dir}/previous_runs/${run_id}"
    for output in "${outputs[@]}"; do
        if [[ -f "${output}" ]]; then
            mkdir -p "${archive_dir}"
            mv -- "${output}" "${archive_dir}/"
            archived=true
        fi
    done
    if [[ "${archived}" == true ]]; then
        printf '[MAP RESET] Archived previous latest outputs under %s.\n' "${archive_dir}"
    fi
    printf '[MAP RESET] Starting a fresh in-memory map; previous maps will not be loaded.\n'
}

archive_previous_map_outputs

cleanup() {
    local pid
    for pid in "${PROCESS_PIDS[@]}"; do
        pkill -INT -P "${pid}" 2>/dev/null || true
        kill -INT "${pid}" 2>/dev/null || true
    done
    sleep 1.5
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
    local timeout_seconds=60
    local started="${SECONDS}"
    local grid_info width height
    printf '[WAIT] Waiting for 360° LiDAR + 2.5D Depth /map...\n'
    while (( SECONDS - started < timeout_seconds )); do
        check_processes || return 1
        grid_info="$(timeout 4s ros2 topic echo /map --once --field info \
            --qos-reliability reliable --qos-durability transient_local \
            2>/dev/null || true)"
        width="$(awk '$1 == "width:" {print $2; exit}' <<< "${grid_info}")"
        height="$(awk '$1 == "height:" {print $2; exit}' <<< "${grid_info}")"
        if [[ "${width}" =~ ^[0-9]+$ && "${height}" =~ ^[0-9]+$ ]] \
            && (( width > 0 && height > 0 )); then
            printf '[READY] /map active: %sx%s fixed cells.\n' "${width}" "${height}"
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
if [[ "${NO_RGB}" == true ]]; then
    SIM_ARGS+=(--no-rgb)
fi

start_background "Isaac Sim Unitree Go2 (${POLICY_MODE} + 360° LiDAR + Depth)" \
    bash -c 'set +u; source /opt/ros/jazzy/setup.bash; set -u; isaac_root="$1"; shift; source "${isaac_root}/setup_ros_env.sh"; exec "${isaac_root}/python.sh" "$@"' \
    _ "${ISAAC_SIM_ROOT}" "${SIM_SCRIPT}" ${SIM_ARGS[@]+"${SIM_ARGS[@]}"}

if [[ "${NO_RVIZ}" == false ]]; then
    start_background "RViz 2D Map Window" \
        rviz2 -d "${RVIZ_CONFIG}" --ros-args -p use_sim_time:=true
fi

wait_for_message /go2/camera/depth/image_raw 240
wait_for_message /go2/camera/camera_info 60
wait_for_message /scan 60
wait_for_message /odom 60
wait_for_message /robot2/odom 60
wait_for_message /robot2/scan 60
if [[ "${NO_RGB}" == false ]]; then
    wait_for_message /robot2/camera/image_raw 120
fi

# Publish the support robot's map transforms before the mapper consumes its LiDAR scan.
start_background "Go2 Support Navigator (confirmed survivor approach)" \
    python3 "${SUPPORT_SCRIPT}" \
    --ros-args -p use_sim_time:=true

# Process 1: Fixed-size 360° LiDAR + 2.5D Depth Fusion Mapper (auto-saves .pgm/.yaml)
start_background "Fusion 2D Mapper (360° LiDAR + 2.5D Depth)" \
    python3 "${MAPPER_SCRIPT}" \
    --depth-topic /go2/camera/depth/image_raw \
    --camera-info-topic /go2/camera/camera_info \
    --scan-topic /scan \
    --support-scan-topic /robot2/scan \
    --min-obstacle-z 0.12 \
    --max-obstacle-z 1.65 \
    --depth-max-range 2.8 \
    --lidar-max-range 12.0 \
    --lidar-no-return-range 4.0 \
    --autosave-interval 20.0 \
    --ros-args -p use_sim_time:=true

wait_for_map

# Process 2 (Method A): Background Global Planner (Firefighter Wall-Follow + Breadcrumb Safety)
start_background "Go2 Global Planner (Wall-Follow: ${WALL_SIDE})" \
    python3 "${PLANNER_SCRIPT}" \
    --base-frame base \
    --goal-timeout 35.0 \
    --replan-period 1.2 \
    --wall-side "${WALL_SIDE}" \
    --ros-args -p use_sim_time:=true

# Process 3 (Method A): Dedicated 30 Hz Local Controller (DWA + Wall Comfort + Breadcrumb Retreat)
start_background "Go2 Local Controller (30 Hz DWA, wall=${WALL_SIDE})" \
    python3 "${CTRL_SCRIPT}" \
    --base-frame base \
    --depth-topic /go2/camera/depth/image_raw \
    --camera-info-topic /go2/camera/camera_info \
    --scan-topic /scan \
    --max-vx 1.50 \
    --wall-side "${WALL_SIDE}" \
    --ros-args -p use_sim_time:=true

# Process 4: YOLO + 3D Depth Survivor Detector -> pins detected people onto 2D /map!
if [[ "${NO_YOLO}" == false && -x "${PERSON_PYTHON}" && -f "${PERSON_SCRIPT}" && -f "${YOLO_WEIGHTS}" ]]; then
    start_background "YOLO Survivor Person Mapper (RGB+Depth -> /person_markers)" \
        "${PERSON_PYTHON}" "${PERSON_SCRIPT}" \
        --weights "${YOLO_WEIGHTS}" \
        --confidence "${YOLO_CONFIDENCE}" \
        --imgsz "${YOLO_IMGSZ}" \
        --rgb-topic /go2/camera/image_raw \
        --depth-topic /go2/camera/depth/image_raw \
        --camera-info-topic /go2/camera/camera_info \
        --ros-args -p use_sim_time:=true
else
    printf '[INFO] YOLO person mapper skipped (use --no-yolo or check %s).\n' "${PERSON_PYTHON}"
fi

printf '[READY] Scout + autonomous support Go2 (%s), dual cameras/LiDAR, shared map, YOLO survivor pins, and split planner/controller running!\n' "${POLICY_MODE}"

while true; do
    check_processes || exit 1
    sleep 2
done
