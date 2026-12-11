#!/usr/bin/env bash
# Isaac Sim 5.1 + 내부 ROS 2 Jazzy (isaacsim.ros2.bridge 확장 안의 라이브러리) 로 Go2 ROS 브리지 실행.
#
#   isaacpjt/scripts/run_bridge.sh                       # run_go2_ros_bridge.py (기본 --mode ros)
#   isaacpjt/scripts/run_bridge.sh --no-fire --spawn -4.8,4.0,0.0
#   ARES_BRIDGE_SCRIPT=/path/other.py isaacpjt/scripts/run_bridge.sh ...   # 다른 스크립트
#
# 왜 이렇게 하나
#   Isaac Sim 5.1 은 Python 3.11, 시스템 ROS Jazzy(/opt/ros/jazzy) 는 3.12 라서 시스템 rclpy 를 쓸 수 없다.
#   Linux 에서는 확장이 환경 변수를 직접 설정하지 않으므로 (ros2_common.py: "For linux, manually setting up
#   environment variables are not necessary as they are expected to be setup already in the terminal")
#   실행 전에 아래 세 변수를 설정해야 한다 (Isaac Sim 5.1 문서 installation/install_ros.html,
#   "Enabling the ROS 2 Bridge" 의 internal libraries / Jazzy 블록, 확장이 출력하는 안내와 같다):
#       ROS_DISTRO=jazzy
#       RMW_IMPLEMENTATION=rmw_fastrtps_cpp
#       LD_LIBRARY_PATH 에 <isaacsim>/exts/isaacsim.ros2.bridge/jazzy/lib 추가 (한 번만)
#   AMENT_PREFIX_PATH 가 있으면 확장이 시스템 rclpy(3.12) 를 먼저 시도하므로, /opt/ros 를 source 한
#   흔적을 모두 지운 깨끗한 환경에서 실행한다. 그러면 확장 안의 jazzy/rclpy (3.11) 가 쓰인다.
#   같은 PC 의 ROS 노드와는 FastDDS 기본 설정(공유 메모리)으로 통신한다 (문서 권장).
set -euo pipefail

ISAACSIM_DIR="${ISAACSIM_DIR:-$HOME/isaacsim}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BRIDGE_SCRIPT="${ARES_BRIDGE_SCRIPT:-$SCRIPT_DIR/run_go2_ros_bridge.py}"
ROS_LIB="$ISAACSIM_DIR/exts/isaacsim.ros2.bridge/jazzy/lib"

[[ -x "$ISAACSIM_DIR/python.sh" ]] || { echo "[run_bridge] Isaac Sim 이 없습니다: $ISAACSIM_DIR (ISAACSIM_DIR 로 지정)" >&2; exit 1; }
[[ -d "$ROS_LIB" ]] || { echo "[run_bridge] 내부 ROS 2 Jazzy 라이브러리가 없습니다: $ROS_LIB" >&2; exit 1; }
[[ -f "$BRIDGE_SCRIPT" ]] || { echo "[run_bridge] 스크립트가 없습니다: $BRIDGE_SCRIPT" >&2; exit 1; }

# --- /opt/ros/jazzy 를 source 한 흔적 지우기 -------------------------------------------------
for v in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH ROS_PACKAGE_PATH \
         ROS_PYTHON_VERSION ROS_VERSION ROS_DISTRO ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE \
         RMW_IMPLEMENTATION FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE; do
  unset "$v"
done
strip_ros() {   # 콜론 목록에서 /opt/ros, colcon install 경로 제거
  local out="" p
  IFS=':' read -ra parts <<< "${1:-}"
  for p in "${parts[@]}"; do
    [[ -z "$p" || "$p" == /opt/ros/* || "$p" == */install/* ]] && continue
    out="${out:+$out:}$p"
  done
  printf '%s' "$out"
}
export PATH="$(strip_ros "${PATH:-}")"
LD_BASE="$(strip_ros "${LD_LIBRARY_PATH:-}")"

# --- Isaac Sim 내부 ROS 2 Jazzy (문서와 같은 세 줄) -------------------------------------------
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export LD_LIBRARY_PATH="${LD_BASE:+$LD_BASE:}$ROS_LIB"
export ROS_DOMAIN_ID="${ARES_ROS_DOMAIN_ID:-101}"     # 웹 데모와 같은 도메인

echo "[run_bridge] Isaac Sim : $ISAACSIM_DIR"
echo "[run_bridge] ROS_DISTRO=$ROS_DISTRO RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "[run_bridge] + LD_LIBRARY_PATH $ROS_LIB"
echo "[run_bridge] $BRIDGE_SCRIPT $*"
exec "$ISAACSIM_DIR/python.sh" "$BRIDGE_SCRIPT" "$@"
