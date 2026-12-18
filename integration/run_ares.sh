#!/usr/bin/env bash
# ARES 최종 원클릭 실행 스크립트 (단일 PC 및 시뮬레이션 PC / 관제 PC 분리 모두 지원)
#
# 사용법:
#   integration/run_ares.sh                # 단일 PC 전체 실행 (기본)
#   integration/run_ares.sh --pc pc_a      # 시뮬레이션 PC (GPU): Isaac Sim + RL v3_highspec + 열화상 + 3카메라 창 + heartbeat
#   integration/run_ares.sh --pc pc_b      # 관제 PC (CPU): SLAM + Nav2 + mission_fsm + rosbridge + 관제 웹 + heartbeat
#
# 종료: Ctrl+C (모든 노드 및 뷰어 자동 정리)
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"   # 이 파일은 integration/ 안: 한 단계 위가 레포 루트
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-101}"
export DISPLAY="${DISPLAY:-:1}"

# --pc 인자 확인 (기본: all)
PC_MODE="all"
EXTRA_ARGS=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --pc)
      PC_MODE="${2:?--pc 값이 필요합니다 (all|pc_a|pc_b)}"
      shift 2
      ;;
    --pc=*)
      PC_MODE="${1#--pc=}"
      shift
      ;;
    *)
      EXTRA_ARGS+=("$1")
      shift
      ;;
  esac
done

case "$PC_MODE" in
  all|pc_a|pc_b) ;;
  *)
    echo "[ERROR] 알 수 없는 --pc 값: $PC_MODE (all | pc_a | pc_b 중 선택)" >&2
    exit 1
    ;;
esac

# PC B(관제 전용)는 GPU / YOLO 가상환경이 필요 없음
if [[ "$PC_MODE" != "pc_b" ]]; then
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
fi

LOG_DIR="${LOG_DIR:-$HOME/ares_logs/ares_${PC_MODE}_$(date +%Y%m%d_%H%M%S)}"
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

echo "[ARES] 모드: $PC_MODE | 로그 폴더: $LOG_DIR | ROS_DOMAIN_ID=$ROS_DOMAIN_ID"

if [[ "$PC_MODE" == "pc_b" ]]; then
  # 관제 PC (CPU): SLAM + Nav2 + mission_fsm + robot_task_server + rosbridge + 관제 웹 + heartbeat
  python3 "$REPO_DIR/integration/run.py" \
    --pc pc_b \
    --log "$LOG_DIR" \
    --headless \
    --area full \
    --max-vx 1.35 \
    --only slam,nav,web \
    "${EXTRA_ARGS[@]}" &
  RUN_PID=$!

  echo "[ARES] 관제 PC (pc_b) 기동 중... (시뮬레이션 PC의 /clock 수신 시 자동 활성화)"
  echo "  - 관제 웹   : http://localhost:${WEB_PORT:-5175}/"
  echo "  - 로그 폴더 : $LOG_DIR"
  echo "  - 종료      : Ctrl+C"
  wait "$RUN_PID"
  exit 0
fi

# 단일 PC(all) 또는 시뮬레이션 PC(pc_a)
ONLY_NODES="sim,filter,mapper,people,inputs,controller,planner,bridge,thermal,slam,nav,web"
if [[ "$PC_MODE" == "pc_a" ]]; then
  ONLY_NODES="sim,filter,mapper,people,inputs,controller,planner,bridge,thermal"
fi

python3 "$REPO_DIR/integration/run.py" \
  --pc "$PC_MODE" \
  --log "$LOG_DIR" \
  --headless \
  --area full \
  --max-vx 1.35 \
  --dwa-config "$REPO_DIR/rl_locomotion/dwa_highspec.json" \
  --thermal-source "$REPO_DIR/rl_locomotion/thermal_bridge" \
  --only "$ONLY_NODES" \
  --sim "--policy v3_highspec --cam3p 640x360:4" \
  "${EXTRA_ARGS[@]}" &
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

if [[ -n "${DISPLAY:-}" ]]; then
  echo "[ARES] 3카메라 통합 창(GO2 Tri-View) 실행 중..."
  (
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    set -u
    exec python3 "$REPO_DIR/rl_locomotion/view_3cams.py"
  ) > "$LOG_DIR/view_3cams.log" 2>&1 &
  VIEW_PID=$!
fi

echo "[ARES] 준비 완료! (모드: $PC_MODE)"
echo "  - 3카메라 창 : GO2 Tri-View (1인칭 RGB + 합성 열화상 + 3인칭)"
[[ "$PC_MODE" == "all" ]] && echo "  - 관제 웹    : http://localhost:${WEB_PORT:-5175}/"
echo "  - 로그 폴더  : $LOG_DIR"
echo "  - 종료       : Ctrl+C"

wait "$RUN_PID"
