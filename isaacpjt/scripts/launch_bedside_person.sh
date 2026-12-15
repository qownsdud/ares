#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
python="${GO2_PERSON_PYTHON:-$HOME/.venvs/go2-person/bin/python}"
if [[ ! -f runs/bed_thermal/wispy_seg/weights/best.pt ]]; then
    "${ISAAC_SIM_ROOT:-$HOME/isaacsim}/python.sh" scripts/render_go2_thermal.py --frames 100
    OMP_NUM_THREADS=5 "$python" scripts/train_go2_thermal.py
fi
OMP_NUM_THREADS=4 "$python" scripts/run_bedside_person.py "$@"
"$python" scripts/report_person_rtf.py
