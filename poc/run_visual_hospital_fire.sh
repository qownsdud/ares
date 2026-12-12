#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
POC_DIR="$REPO_DIR/poc"

export ARES_BRIDGE_SCRIPT="$POC_DIR/poc_visual_hospital_fire.py"
export ARES_ROS_DOMAIN_ID="${ARES_ROS_DOMAIN_ID:-155}"

exec "$REPO_DIR/isaacpjt/scripts/run_bridge.sh" "$@"
