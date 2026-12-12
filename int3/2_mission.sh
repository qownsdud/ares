#!/usr/bin/env bash
# 터미널 2 (관제까지): Nav2 2대 + 지도 + rosbridge + 관제 (mission_fsm, robot_task_server). 2_nav2.sh 와 같이 띄우지 말 것
source "$(dirname "$0")/env.sh"; ros_env
exec ros2 launch "$REPO/int3/mission_nav2_override.launch.py" "$@"
