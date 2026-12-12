#!/usr/bin/env bash
# 터미널 2 (관제 없이 Nav2 만): 로봇 2대 Nav2 + 지도 + rosbridge. 뒤에 launch 인자를 더 붙일 수 있다 (예: start_map:=false)
source "$(dirname "$0")/env.sh"; ros_env
exec ros2 launch "$REPO/src/ares_planning/launch/nav2_go2.launch.py" robots:=robot1,robot2 map:="$REPO/int3/maps/hospital_fire_disaster.yaml" \
  scan_topic:=scan_obstacles rosbridge:=true "$@"
