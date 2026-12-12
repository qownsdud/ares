#!/usr/bin/env bash
# Play a trained rsl_rl checkpoint headless-with-RTX and record an mp4 (detached).
# usage: play_video.sh TASK CHECKPOINT_PT OUT_LOG [num_envs=16] [video_length=400] [extra hydra overrides...]
set -euo pipefail
TASK=$1; CKPT=$2; LOG=$3; N=${4:-16}; L=${5:-400}; shift 5 || shift $#
cd "$(dirname "$(dirname "$(dirname "$(dirname "$CKPT")")")")/.."   # the run's output_dir, so videos land in the run dir
env -u PYTHONPATH -u VIRTUAL_ENV OMNI_KIT_ACCEPT_EULA=YES setsid nohup "$ISAACLAB_PYTHON" -m isaaclab play --rl_library rsl_rl \
  --task "$TASK" --num_envs "$N" --checkpoint "$CKPT" --video --video_length "$L" --visualizer kit "$@" > "$LOG" 2>&1 < /dev/null &
echo "play pid $!"
