#!/usr/bin/env bash
# ARES 최종 원클릭 실행 스크립트
# - Headless Isaac Sim (고성능 RL 정책 v3_highspec + 화염 회피 + 계단 벽체 밀봉 + 요구조자 5명)
# - 무깜빡임 3카메라 통합 창 (1인칭 RGB + 합성 열화상 + 3인칭 추적 카메라)
# - 관제 웹 대시보드 (http://localhost:5175/)
# 종료: Ctrl+C (모든 노드 및 뷰어 자동 정리)
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-101}"
export DISPLAY="${DISPLAY:-:1}"

if [[ -z "${YOLO_PY:-}" ]]; then
  if [[ -x "$HOME/ares_yolo_venv/bin/python" ]]; then
    export YOLO_PY="$HOME/ares_yolo_venv/bin/python"
  elif [[ -x "$HOME/yolo_venv/bin/python" ]]; then
    export YOLO_PY="$HOME/yolo_venv/bin/python"
  else
    echo "[ERROR] YOLO_PY 가상환경을 찾을 수 없습니다 (YOLO_PY=/path/to/python 지정 필요)." >&2
    exit 1
  fi
fi

LOG_DIR="${LOG_DIR:-$HOME/ares_logs/ares_final_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$LOG_DIR"

RUN_PID=""
VIEW_PID=""
cleanup() {
  echo ""
  echo "[ARES] 종료 중..."
  [[ -n "$VIEW_PID" ]] && kill "$VIEW_PID" 2>/dev/null || true
  [[ -n "$RUN_PID" ]] && kill -INT "$RUN_PID" 2>/dev/null || true
  wait "$RUN_PID" 2>/dev/null || true
  wait "$VIEW_PID" 2>/dev/null || true
}
trap cleanup INT TERM EXIT

echo "[ARES] 로그 폴더: $LOG_DIR (ROS_DOMAIN_ID=$ROS_DOMAIN_ID)"
python3 "$REPO_DIR/int4/run.py" \
  --log "$LOG_DIR" \
  --headless \
  --area full \
  --max-vx 1.35 \
  --dwa-config "$REPO_DIR/rl_locomotion/dwa_highspec.json" \
  --thermal-source "$REPO_DIR/rl_locomotion/thermal_bridge" \
  --only sim,filter,mapper,people,inputs,controller,planner,bridge,thermal,slam,nav,web \
  --sim "--policy v3_highspec --cam3p 640x360:4" \
  "$@" &
RUN_PID=$!

echo "[ARES] Isaac Sim [READY] 대기 중..."
for _ in $(seq 1 90); do
  if ! kill -0 "$RUN_PID" 2>/dev/null; then
    echo "[ERROR] 시뮬레이터가 준비 전에 종료되었습니다. 로그: $LOG_DIR/sim.log" >&2
    exit 1
  fi
  if [[ -f "$LOG_DIR/sim.log" ]] && grep -q "\[READY\]" "$LOG_DIR/sim.log" 2>/dev/null; then
    break
  fi
  sleep 1
done

echo "[ARES] 3카메라 통합 창(GO2 Tri-View) 실행 중..."
(
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  set -u
  exec python3 "$REPO_DIR/rl_locomotion/view_3cams.py"
) > "$LOG_DIR/view_3cams.log" 2>&1 &
VIEW_PID=$!

echo "[ARES] 준비 완료!"
echo "  - 3카메라 창 : GO2 Tri-View (1인칭 RGB + 합성 열화상 + 3인칭)"
echo "  - 관제 웹    : http://localhost:${WEB_PORT:-5175}/"
echo "  - 로그 폴더  : $LOG_DIR"
echo "  - 종료       : Ctrl+C"

wait "$RUN_PID"
