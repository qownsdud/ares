#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
python="${GO2_PERSON_PYTHON:-$HOME/.venvs/go2-person/bin/python}"
isaac="${ISAAC_SIM_ROOT:-$HOME/isaacsim}/python.sh"
if [[ ! -f runs/bed_thermal/wispy_seg/weights/best.pt ]]; then
    "$isaac" scripts/render_go2_thermal.py --frames 100
    OMP_NUM_THREADS=5 "$python" scripts/train_go2_thermal.py
fi
"$isaac" scripts/render_go2_thermal.py --postures
OMP_NUM_THREADS=4 "$python" scripts/evaluate_pose.py
if [[ -n "${DISPLAY:-}" ]]; then
    xdg-open runs/person_thermal/postures/pose.png
fi
