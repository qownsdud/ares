#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
ISAAC_ROOT="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
PYTHON="${GO2_PERSON_PYTHON:-$HOME/.venvs/go2-person/bin/python}"
ROS_SETUP="/opt/ros/jazzy/setup.bash"
MODEL="${GO2_FIRE_MODEL:-$ROOT/isaacpjt/runs/go2_thermal/wispy_curriculum_100ep/weights/best.pt}"
INPUT_TOPIC="/go2/camera/image_raw"
THERMAL_TOPIC="/go2/thermal/image_raw"

if [[ ! -x "$ISAAC_ROOT/python.sh" ]]; then
    echo "Isaac Sim launcher not found: $ISAAC_ROOT/python.sh" >&2
    exit 1
fi
if [[ ! -x "$PYTHON" ]]; then
    echo "Python environment not found: $PYTHON" >&2
    exit 1
fi
if [[ ! -f "$ROS_SETUP" ]]; then
    echo "ROS setup file not found: $ROS_SETUP" >&2
    exit 1
fi
if [[ ! -f "$MODEL" ]]; then
    echo "Fire model not found: $MODEL (set GO2_FIRE_MODEL to override)" >&2
    exit 1
fi

set +u
source "$ROS_SETUP"
set -u
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-101}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-4}"

if ! command -v rqt >/dev/null || ! ros2 pkg prefix rqt_image_view >/dev/null 2>&1; then
    echo "ROS 2 rqt and rqt_image_view must be installed and sourced." >&2
    exit 1
fi

thermal_pid=""
sim_pid=""
rgb_ui_pid=""
thermal_ui_pid=""
cleanup() {
    local pid
    local attempt
    local pids=("$thermal_pid" "$sim_pid" "$rgb_ui_pid" "$thermal_ui_pid")
    for pid in "${pids[@]}"; do
        if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
            kill -INT "$pid" 2>/dev/null || true
        fi
    done
    for pid in "${pids[@]}"; do
        if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
            for attempt in 1 2 3 4 5; do
                kill -0 "$pid" 2>/dev/null || break
                sleep 1
            done
            if kill -0 "$pid" 2>/dev/null; then
                kill -TERM "$pid" 2>/dev/null || true
            fi
            wait "$pid" 2>/dev/null || true
        fi
    done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

"$PYTHON" "$ROOT/isaacpjt/scripts/go2_thermal_ros.py" --model "$MODEL" &
thermal_pid=$!

sim_args=(
    --full-scene
    --wispy-fire-test
    --no-people
    --no-lidar
    --camera-hd
    --headlight-intensity
    0
)
if [[ -n "${FIRE_SEED:-}" ]]; then
    sim_args+=(--fire-seed "$FIRE_SEED")
fi
"$ISAAC_ROOT/python.sh" "$ROOT/isaacpjt/scripts/run_go2_hospital_mapping.py" \
    "${sim_args[@]}" &
sim_pid=$!

ros2 run rqt_image_view rqt_image_view "$INPUT_TOPIC" &
rgb_ui_pid=$!
ros2 run rqt_image_view rqt_image_view "$THERMAL_TOPIC" &
thermal_ui_pid=$!
echo "RGB and synthetic thermal RQT windows are starting separately."
echo "RGB: $INPUT_TOPIC | Thermal: $THERMAL_TOPIC"

ready=false
readiness_deadline=$((SECONDS + 120))
while true; do
    for pid in "$rgb_ui_pid" "$thermal_ui_pid"; do
        if ! kill -0 "$pid" 2>/dev/null; then
            if wait "$pid"; then
                echo "An RQT window closed; stopping Isaac Sim and the thermal node."
                exit 0
            else
                echo "An RQT window failed; inspect the preceding terminal output." >&2
                exit 1
            fi
        fi
    done
    for pid in "$thermal_pid" "$sim_pid"; do
        if ! kill -0 "$pid" 2>/dev/null; then
            if wait "$pid"; then
                echo "A required process exited before image streaming began." >&2
            else
                echo "A required process failed; inspect the preceding terminal output." >&2
            fi
            exit 1
        fi
    done
    if [[ "$ready" != true ]] \
        && topics="$(ros2 topic list 2>/dev/null)" \
        && grep -Fqx "$INPUT_TOPIC" <<<"$topics" \
        && grep -Fqx "$THERMAL_TOPIC" <<<"$topics"; then
        ready=true
        echo "RGB and synthetic thermal streams are available."
    elif [[ "$ready" != true ]] && (( SECONDS >= readiness_deadline )); then
        ready=true
        echo "Image topics are not visible yet; RQT windows remain open for inspection." >&2
    fi
    sleep 2
done
