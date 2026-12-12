#!/usr/bin/env bash
# 터미널 4 [초안]: 사람 탐지 (YOLO, CPU) + 요구조자 후보. 브리지를 CAMERA=1 VICTIMS=1 로 켰을 때만. Ctrl+C 로 둘 다 끝난다
source "$(dirname "$0")/env.sh"; ros_env
[ -f "$YOLO_WEIGHTS" ] || { echo "YOLO 가중치가 없습니다: $YOLO_WEIGHTS  (RUN_INT3.md 의 준비물 참고)" >&2; exit 1; }
"$YOLO_VENV/bin/python" "$REPO/isaacpjt/scripts/person_detector_multi.py" --robots robot1,robot2 --weights "$YOLO_WEIGHTS" & Y=$!
trap 'kill -INT $Y 2>/dev/null' EXIT
python3 "$REPO/isaacpjt/scripts/victim_candidate_node.py" --robots robot1 --truth "$REPO/isaacpjt/config/victims_truth.yaml" --log "$LOG/detections.csv"
