#!/usr/bin/env bash
# ares_v1 학습 → 끝나면 평가 자동 실행. tmux 세션 "ares_train" 안에서 돈다.
#
#   run_train.sh                         # 4096 env, 1500 iteration, seed 42 (tmux 세션을 만들고 바로 돌아온다)
#   run_train.sh --max-it 1000           # iteration 수 바꾸기
#   run_train.sh --num-envs 2048
#   run_train.sh --resume ~/ares_train/ares_v1_<시각>/model_400.pt   # 체크포인트에서 이어서 (새 폴더)
#   run_train.sh --eval-only ~/ares_train/ares_v1_<시각>             # 평가만
# 보기: tmux attach -t ares_train   (나오기: Ctrl-b d)
# 멈추기 (마지막 체크포인트 저장): tmux send-keys -t ares_train C-c
#
# 메모리 부족 (train_ares.py 종료 코드 99) 이면 num_envs 2048 로 한 번 다시 시작한다 (그 아래로는 안 내림).
# 결과: ~/ares_train/ares_v1_<시각>/ (train.log, train_log.csv, TensorBoard, model_*.pt, exported/, eval/)
set -uo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="${ISAACLAB_PYTHON:-$HOME/il/bin/python}"
ROOT="${ARES_TRAIN_ROOT:-$HOME/ares_train}"
NIGHT="$ROOT/NIGHT_LOG.md"
SESSION=ares_train
NUM_ENVS=4096; MAX_IT=1500; RESUME=""; EVAL_ONLY=""; INNER=0
while [ $# -gt 0 ]; do
  case "$1" in
    --num-envs) NUM_ENVS="$2"; shift 2;;
    --max-it) MAX_IT="$2"; shift 2;;
    --resume) RESUME="$2"; shift 2;;
    --eval-only) EVAL_ONLY="$2"; shift 2;;
    --inner) INNER=1; shift;;
    *) echo "모르는 옵션 $1"; exit 2;;
  esac
done
mkdir -p "$ROOT"
note() { echo "- $(date '+%m-%d %H:%M') [run_train] $*" | tee -a "$NIGHT"; }

if [ "$INNER" = 0 ]; then
  command -v tmux >/dev/null || { echo "tmux 없음 (sudo apt install tmux)"; exit 1; }
  if tmux has-session -t "$SESSION" 2>/dev/null; then echo "tmux 세션 $SESSION 이 이미 있음"; exit 3; fi
  ARGS=(--num-envs "$NUM_ENVS" --max-it "$MAX_IT")
  [ -n "$RESUME" ] && ARGS+=(--resume "$RESUME")
  [ -n "$EVAL_ONLY" ] && ARGS+=(--eval-only "$EVAL_ONLY")
  tmux new-session -d -s "$SESSION" "bash '$HERE/run_train.sh' --inner ${ARGS[*]}; echo '[run_train] 끝. 이 창은 Enter 로 닫힘'; read"
  echo "tmux 세션 $SESSION 시작 (보기: tmux attach -t $SESSION)"
  exit 0
fi

export OMNI_KIT_ACCEPT_EULA=YES
unset PYTHONPATH
if pgrep -f "^$HOME/isaacsim/kit/python/bin/python3|^$HOME/il/bin/python" >/dev/null; then
  note "다른 Isaac 실행 중이라 시작 안 함"; exit 3
fi

run_eval() {
  local d="$1"
  note "평가 시작 $d"
  for t in flat rough lowfric; do
    "$PY" "$HERE/eval_policy.py" --run-dir "$d" --terrain "$t" > "$d/eval_$t.log" 2>&1
    note "평가 $t 종료 코드 $? ($(grep -c '^\[Eval\] .* S[1-5]:' "$d/eval_$t.log") 줄)"
  done
  "$PY" "$HERE/eval_policy.py" --run-dir "$d" --summarize > "$d/eval_summary.log" 2>&1
  note "평가 끝: $d/eval/summary.md"
}

if [ -n "$EVAL_ONLY" ]; then run_eval "$EVAL_ONLY"; exit 0; fi

train() {
  local n="$1" d="$ROOT/ares_v1_$(date +%Y%m%d_%H%M%S)"
  mkdir -p "$d"
  local extra=()
  [ -n "$RESUME" ] && extra+=(--checkpoint "$RESUME")
  note "학습 시작 num_envs=$n max_iterations=$MAX_IT ${RESUME:+resume=$RESUME} → $d"
  "$PY" "$HERE/train_ares.py" --out-dir "$d" --task ARES-Velocity-Rough-Go2-v1 --num_envs "$n" --seed 42 \
      --max_iterations "$MAX_IT" "${extra[@]}" physics=isaacsim_physx 2>&1 | tee "$d/train.log"
  local rc=${PIPESTATUS[0]}
  note "학습 종료 코드 $rc ($d)"
  LAST_DIR="$d"
  return "$rc"
}

train "$NUM_ENVS"; rc=$?
if [ "$rc" = 99 ] && [ "$NUM_ENVS" -gt 2048 ]; then
  mv "$LAST_DIR" "${LAST_DIR}_oom"
  note "메모리 부족 → ${LAST_DIR}_oom 으로 이름 바꾸고 num_envs 2048 로 다시 시작"
  train 2048; rc=$?
fi
if [ "$rc" = 0 ]; then
  run_eval "$LAST_DIR"
else
  note "학습이 정상 종료되지 않아 (코드 $rc) 평가는 건너뜀"
fi
