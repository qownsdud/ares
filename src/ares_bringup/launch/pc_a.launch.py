"""노트북 두 대 중 PC A (GPU): sim, filter, mapper, people, inputs, controller, planner, bridge + heartbeat. Isaac 창 
    ros2 launch ares_bringup pc_a.launch.py [area:=full] [people:='x,y,yaw;...'] [time_limit:=3600] [headless:=true] ...
인자 · 기본값은 run.py 와 같다. 명령은 integration/stack_cmds.py (docs/MULTI_PC.md)."""
from ares_bringup.stack import description


def generate_launch_description():
    return description("pc_a")
