#!/usr/bin/env bash
# Isaac Sim 5.1 + 내부 ROS 2 Jazzy 로 Go2 N 대 브리지 (run_go2_multi_bridge.py) 실행.
#
#   isaacpjt/scripts/run_multi_bridge.sh --no-fire --headless                  # 2 대, ROS_DOMAIN_ID 102
#   isaacpjt/scripts/run_multi_bridge.sh --robots 2 --spawns "-3.0,10.0,0.0;-6.0,10.0,3.1416"
#   ARES_ROS_DOMAIN_ID=77 isaacpjt/scripts/run_multi_bridge.sh ...             # 다른 도메인
#
# 환경 변수 정리 (ROS 흔적 지우기, ROS_DISTRO · RMW · LD_LIBRARY_PATH) 는 run_bridge.sh 를 그대로 쓴다.
# 이 스크립트는 실행할 파이썬 파일과 기본 ROS_DOMAIN_ID (102) 만 바꾼다.
# 102 인 이유: 같은 네트워크의 다른 로봇 PC 가 101 에서 /robot1 토픽을 쓰고 있어 섞이면 안 된다.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ARES_BRIDGE_SCRIPT="$SCRIPT_DIR/run_go2_multi_bridge.py"
export ARES_ROS_DOMAIN_ID="${ARES_ROS_DOMAIN_ID:-102}"
exec "$SCRIPT_DIR/run_bridge.sh" "$@"
