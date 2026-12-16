#!/usr/bin/env bash
set -euo pipefail

root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

export ROS_DOMAIN_ID=101
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export YOLO_PY="${YOLO_PY:-$HOME/.venvs/go2-person/bin/python}"
export THERMAL_FIRE_WEIGHTS="${THERMAL_FIRE_WEIGHTS:-$root_dir/isaacpjt/runs/fire_hardneg_run1-2/weights/best.pt}"
export THERMAL_PERSON_WEIGHTS="${THERMAL_PERSON_WEIGHTS:-$HOME/ares/isaacpjt/runs/person_thermal/yolo11n-seg.pt}"
export WEB_PORT="${WEB_PORT:-5176}"
export ROSBRIDGE_PORT="${ROSBRIDGE_PORT:-9091}"

for path in \
    "$root_dir/install/setup.bash" \
    "$root_dir/frontend/dist/index.html" \
    "$YOLO_PY" \
    "$THERMAL_FIRE_WEIGHTS" \
    "$THERMAL_PERSON_WEIGHTS"; do
    if [[ ! -e "$path" ]]; then
        printf '필수 파일을 찾을 수 없습니다: %s\n' "$path" >&2
        exit 1
    fi
done
if [[ ! -x "$YOLO_PY" ]]; then
    printf 'YOLO_PY 실행 권한이 없습니다: %s\n' "$YOLO_PY" >&2
    exit 1
fi

web_url="http://localhost:${WEB_PORT}/?ws=ws://localhost:${ROSBRIDGE_PORT}"
health_url="http://127.0.0.1:${WEB_PORT}/"
python3 "$root_dir/int4/run.py" \
    --stack full \
    --slam on \
    --thermal-camera \
    --rqt-cameras \
    --sim "--view split --fire-test --bed-fires 0 --fire-positions 2.7,1.25,0.0" \
    --no-auto-browser &
runner_pid=$!

stop_runner() {
    trap - INT TERM
    kill -INT "$runner_pid" 2>/dev/null || true
    wait "$runner_pid" || true
    exit 130
}
trap stop_runner INT TERM

browser_opened=0
for ((attempt = 0; attempt < 300; attempt++)); do
    if curl -fsS --max-time 2 "$health_url" >/dev/null 2>&1; then
        printf '웹 UI 준비 완료: %s\n' "$web_url"
        if command -v xdg-open >/dev/null 2>&1; then
            xdg-open "$web_url" >/dev/null 2>&1 || \
                printf '브라우저 자동 열기에 실패했습니다. 직접 열어 주세요: %s\n' "$web_url"
        else
            printf '브라우저에서 직접 열어 주세요: %s\n' "$web_url"
        fi
        browser_opened=1
        break
    fi
    if ! kill -0 "$runner_pid" 2>/dev/null; then
        wait "$runner_pid"
        exit $?
    fi
    sleep 1
done

if (( browser_opened == 0 )); then
    printf '웹 UI가 아직 응답하지 않습니다. 로그를 확인하고 수동으로 열어 주세요: %s\n' "$web_url"
fi

wait "$runner_pid"
