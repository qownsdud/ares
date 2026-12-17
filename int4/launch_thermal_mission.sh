#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"   # 이 파일은 int4/ 안: 한 단계 위가 레포 루트
scripts="$root/isaacpjt/scripts"
cd "${ARES_VERSION2_ROOT:-$root}"   # version3-fire: 실행기 · 열화상 모듈 · 통합 스택이 한 저장소에 있다
export ROS_DOMAIN_ID="${THERMAL_DOMAIN:-105}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export YOLO_PY="${YOLO_PY:-$HOME/yolo_venv/bin/python}"
export WEB_PORT="${WEB_PORT:-5176}" ROSBRIDGE_PORT="${ROSBRIDGE_PORT:-9091}"
logs="${THERMAL_LOG_DIR:-$HOME/ares_logs/thermal_$(date +%Y%m%d_%H%M%S)}"
url="http://localhost:$WEB_PORT/?ws=ws://127.0.0.1:$ROSBRIDGE_PORT"
for path in int4/run.py install/setup.bash "$YOLO_PY" "$scripts"/../runs/person_thermal/yolo11n-pose.pt; do
    [[ -f "$path" ]] || { echo "파일 확인 필요 $path" >&2; exit 1; }
done
[[ "${FIRE_SEED:-42}" =~ ^[0-9]+$ ]] || { echo "FIRE_SEED는 정수여야 합니다." >&2; exit 1; }
for port in "$WEB_PORT" "$ROSBRIDGE_PORT"; do
    if (: > /dev/tcp/localhost/"$port") 2>/dev/null; then
        echo "포트 $port 사용 중. 기존 관제를 먼저 종료해 주세요." >&2
        exit 1
    fi
done
mkdir -p "$logs"
echo "실행 로그 $logs"
echo "관제 화면 $url"
if [[ ! -f frontend/dist/index.html ]] || find frontend/src -newer frontend/dist/index.html -print -quit | grep -q .; then
    (cd frontend && npm run build)
fi
if [[ "${THERMAL_AUTO_OPEN:-1}" == 1 ]]; then
    parent=$$
    (
        while kill -0 "$parent" 2>/dev/null; do
            if [[ -f "$logs/up" ]] && (: >/dev/tcp/127.0.0.1/"$ROSBRIDGE_PORT") 2>/dev/null && curl -fsS "$url" >/dev/null 2>&1; then
                xdg-open "$url"
                break
            fi
            sleep 1
        done
    ) &
fi
# 기본은 Isaac Sim 창과 RViz를 띄운다. THERMAL_HEADLESS=1이면 창 없이 실행한다.
# 관제 브라우저는 위 루프가 rosbridge 준비 후 한 번만 연다.
if [[ "${THERMAL_HEADLESS:-0}" == 1 ]]; then view=(--headless); else view=(--no-auto-browser); fi
exec python3 int4/run.py --stack full "${view[@]}" --thermal-source "$scripts" \
    --sim "--bed-fire-seed ${FIRE_SEED:-42}" --note "$logs/restarts.log" --log "$logs"
