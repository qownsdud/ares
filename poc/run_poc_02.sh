#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
POC_DIR="$REPO_DIR/poc"
RESULTS_DIR="$POC_DIR/results"
mkdir -p "$RESULTS_DIR"

export TERM=xterm-256color

echo "=== [PoC-02 1/3] Fine-tuning Policy_Flat (48-D, vx up to 2.7 m/s) ==="
rm -f "$POC_DIR/policies/policy_flat_sprint.pt" "$POC_DIR/policies/policy_rough_fast.pt"
/home/qownsdud/isaacsim/python.sh "$POC_DIR/poc_02_train_dual_policies.py" \
  --mode flat --iters 180 --headless > "$RESULTS_DIR/poc_02_train_flat.log" 2>&1
[[ -f "$POC_DIR/policies/policy_flat_sprint.pt" ]] || { echo "Flat policy missing!"; tail -n 30 "$RESULTS_DIR/poc_02_train_flat.log"; exit 1; }

echo "=== [PoC-02 2/3] Fine-tuning Policy_Rough (235-D, vx up to 1.85 m/s) ==="
/home/qownsdud/isaacsim/python.sh "$POC_DIR/poc_02_train_dual_policies.py" \
  --mode rough --iters 180 --headless > "$RESULTS_DIR/poc_02_train_rough.log" 2>&1
[[ -f "$POC_DIR/policies/policy_rough_fast.pt" ]] || { echo "Rough policy missing!"; tail -n 30 "$RESULTS_DIR/poc_02_train_rough.log"; exit 1; }

echo "=== [PoC-02 3/3] Verifying 4 Gait Modes & 10x Dynamic Policy Switching ==="
/home/qownsdud/isaacsim/python.sh "$POC_DIR/poc_02_verify_4modes.py" --headless
