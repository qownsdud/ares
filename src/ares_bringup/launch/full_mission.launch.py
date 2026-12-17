"""한 PC 에 전부 (python3 integration/run.py 와 같은 명령, heartbeat 없음).
    ros2 launch ares_bringup full_mission.launch.py [area:=full] [people:='x,y,yaw;...'] [headless:=true] ...
명령은 integration/stack_cmds.py."""
from ares_bringup.stack import description


def generate_launch_description():
    return description("all")
