#!/usr/bin/env bash
# 터미널 1: Isaac Sim 브리지 (로봇 2대). ROS 를 source 하지 않은 터미널에서 실행해도 된다.
#   int3/1_bridge.sh              화면 표시 (로봇마다 추적 창 1개)
#   HEADLESS=1 int3/1_bridge.sh   화면 없이 (가장 빠르다)
#   CAMERA=1 · VICTIMS=1          앞 카메라 · 생존자 3명 (탐지 시험 때만). 뒤에 브리지 옵션을 더 붙일 수 있다
set -e; source "$(dirname "$0")/env.sh"
[ -f "$ARES_POLICY" ] || { echo "정책 파일이 없습니다: $ARES_POLICY  (RUN_INT3.md 의 준비물 2 참고)" >&2; exit 1; }
VIEW=(--follow-cams --only-follow-cams --cam-res 640x360 --cam-res-first 640x360); [ "${HEADLESS:-0}" = 1 ] && VIEW=(--headless)
EXTRA=(); [ "${CAMERA:-0}" = 1 ] && EXTRA+=(--person-cam --person-cam-rate 5 --person-cam-res 320x240 --person-cam-robots robot1)
[ "${VICTIMS:-0}" = 1 ] && EXTRA+=(--victims "$REPO/isaacpjt/config/victims.yaml" --victims-truth "$LOG/victims_truth.yaml")
T=$(date +%m%d_%H%M%S)
ARES_ROS_DOMAIN_ID=$ROS_DOMAIN_ID exec "$REPO/isaacpjt/scripts/run_multi_bridge.sh" \
  --robots 2 --names robot1,robot2 --spawns "${SPAWNS:-7.0,7.0,0.0;18.7,3.6,3.1416}" --clear-debris low \
  --policy "$ARES_POLICY" --match-train-friction --control-loop post --actuator dcmotor \
  --match-train ext_forces,damping,depenetration,solver,asset \
  --cmd-smooth skip-arc --cmd-min-vx 0.43 --cmd-max-wz 1.0 --fall-reset inplace \
  --lidar-layers 0.10,0.30,0.50 "${VIEW[@]}" "${EXTRA[@]}" \
  --perf-csv "$LOG/perf_$T.csv" --trace "$LOG/trace_$T" --gait-log "$LOG/gait_$T" "$@"
