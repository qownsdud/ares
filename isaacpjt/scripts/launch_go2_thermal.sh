#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
python="${GO2_PERSON_PYTHON:-$HOME/.venvs/go2-person/bin/python}"
if [[ ! -f runs/bed_thermal/wispy_seg/weights/best.pt ]]; then
    "${ISAAC_SIM_ROOT:-$HOME/isaacsim}/python.sh" scripts/render_go2_thermal.py --frames 100
    OMP_NUM_THREADS=5 "$python" scripts/train_go2_thermal.py
fi
"$python" scripts/go2_thermal.py "$@"
if [[ " $* " == *" --record "* ]]; then
    if command -v ffmpeg >/dev/null; then
        encoder=ffmpeg
    else
        encoder=$(uv run --no-project --with imageio-ffmpeg python -c 'import imageio_ffmpeg;print(imageio_ffmpeg.get_ffmpeg_exe())')
    fi
    dir=runs/bed_thermal
    "$encoder" -loglevel error -y -framerate 20 -i "$dir/pair%03d.png" -frames:v "$(cat "$dir/count.txt")" -vf 'pad=iw:ceil(ih/2)*2' -c:v libx264 -crf 16 -pix_fmt yuv420p -movflags +faststart "$dir/thermal.mp4"
fi
