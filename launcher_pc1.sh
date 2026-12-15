#!/usr/bin/env bash
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"

# Use the original command builder and all its defaults.
command=$(python3 - <<'PY'
import sys
from pathlib import Path
root = Path.cwd()
sys.path.insert(0, str(root / 'int4'))
import run
args = run.argument_parser().parse_args([])
# Only avoid resolving YOLO weights on the simulator-only host.
# This is the original command-preview flag, not a simulation setting.
args.print_commands = True
commands = run.build_commands(args, root)
Path(args.log).expanduser().mkdir(parents=True, exist_ok=True)
print(commands['sim'])
PY
)
exec bash -c "$command"
