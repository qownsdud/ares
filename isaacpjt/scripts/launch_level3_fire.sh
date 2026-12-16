#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
"${ISAAC_SIM_ROOT:-$HOME/isaacsim}/python.sh" scripts/run_level3_fire.py "$@"
if [[ -e runs/level3/complete ]]; then
    python3 scripts/report_level3_fire.py
    if command -v ffmpeg >/dev/null; then
        encoder=ffmpeg
    else
        encoder=$(uv run --no-project --with imageio-ffmpeg python -c 'import imageio_ffmpeg;print(imageio_ffmpeg.get_ffmpeg_exe())')
    fi
    "$encoder" -loglevel error -y -framerate 20 -i runs/level3/fire%03d.png -frames:v 100 -c:v libx264 -crf 16 -pix_fmt yuv420p -movflags +faststart runs/level3/level3.mp4
fi
