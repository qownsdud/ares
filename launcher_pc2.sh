#!/usr/bin/env bash
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"

# Use the original command builder and all its defaults, including YOLO weights.
commands=$(python3 - <<'PY'
import sys
from pathlib import Path
root = Path.cwd()
sys.path.insert(0, str(root / 'int4'))
import run
args = run.argument_parser().parse_args([])
commands = run.build_commands(args, root)
Path(args.log).expanduser().mkdir(parents=True, exist_ok=True)
for name, command in commands.items():
    if name != 'sim':
        print(f'{name}: {command}')
PY
)

# Run only the selected local processes; Ctrl+C cleans them up.
set -m
pids=()
cleanup() {
    trap - EXIT INT TERM
    for pid in "${pids[@]}"; do
        kill -TERM -- "-$pid" 2>/dev/null || true
    done
    wait || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

while IFS= read -r line; do
    [[ -n "$line" ]] || continue
    echo "[START] ${line%%: *}"
    bash -c "${line#*: }" &
    pids+=("$!")
done <<< "$commands"
wait -n
