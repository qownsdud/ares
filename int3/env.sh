# 모든 실행 스크립트가 읽는 설정. 바꾸고 싶은 값은 실행 전에 export 하면 그 값을 쓴다 (이 파일은 고치지 않아도 된다).
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ISAACSIM_DIR="${ISAACSIM_DIR:-$HOME/isaacsim}"                 # Isaac Sim 5.1 폴더
export ARES_POLICY="${ARES_POLICY:-$HOME/nvidia_policy/exported/policy.pt}"   # 걷기 정책 (RUN_INT3.md 준비물)
export YOLO_VENV="${YOLO_VENV:-$HOME/yolo_venv}"                      # YOLO 가상환경
export YOLO_WEIGHTS="${YOLO_WEIGHTS:-$YOLO_VENV/weights/yolo11n.pt}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"                            # 같은 네트워크의 다른 팀원과 겹치지 않는 번호로
LOG="${ARES_LOG_DIR:-$HOME/ares_logs/int3}"; mkdir -p "$LOG"
ros_env() {       # ROS 2 + 이 저장소를 빌드한 것
  set +u; source /opt/ros/jazzy/setup.bash
  [ -f "$REPO/install/setup.bash" ] || { echo "먼저 빌드하세요: cd $REPO && colcon build" >&2; exit 1; }
  source "$REPO/install/setup.bash"
}
