#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
POC_DIR="$REPO_DIR/poc"
RESULTS_DIR="$POC_DIR/results"
mkdir -p "$RESULTS_DIR"
rm -f "$RESULTS_DIR/poc_01_sim_side.json" "$RESULTS_DIR/poc_01_report.json"

DOMAIN_ID=151

# 1. Start Isaac Sim 5.1 Dual-Go2 Bridge (Python 3.11 + internal Jazzy rclpy)
ARES_BRIDGE_SCRIPT="$POC_DIR/poc_01_sim_dual_go2.py" \
ARES_ROS_DOMAIN_ID="$DOMAIN_ID" \
"$REPO_DIR/isaacpjt/scripts/run_bridge.sh" --headless > "$RESULTS_DIR/poc_01_sim.log" 2>&1 &
SIM_PID=$!

cleanup() {
  if kill -0 "$SIM_PID" 2>/dev/null; then
    kill "$SIM_PID" 2>/dev/null || true
    wait "$SIM_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT

# 2. Start External ROS 2 Jazzy Verifier (System Python 3.12)
set +u
source /opt/ros/jazzy/setup.bash
set -u
export ROS_DOMAIN_ID="$DOMAIN_ID"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

/usr/bin/python3 "$POC_DIR/poc_01_ros2_verifier.py"
VERIFIER_RC=$?

wait "$SIM_PID" 2>/dev/null || true
exit "$VERIFIER_RC"
