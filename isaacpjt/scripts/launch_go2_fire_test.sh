#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
python="${GO2_PERSON_PYTHON:-$HOME/.venvs/go2-person/bin/python}"
if [[ ! -f ../runs/flow_seg/weights/best.pt ]]; then
    "${ISAAC_SIM_ROOT:-$HOME/isaacsim}/python.sh" render_flame.py --frames 76
    (cd .. && OMP_NUM_THREADS=5 "$python" scripts/train_flame.py)
fi
"${ISAAC_SIM_ROOT:-$HOME/isaacsim}/python.sh" render_flame.py "$@"
"$python" segment_flame.py "$@"
echo "Preview: $(realpath ../runs/flow_camera/preview.gif)"
