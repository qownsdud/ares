"""Pure helpers for robot1-only overlays; robot2's original config is preserved."""
from copy import deepcopy
import math


def merge_parameters(base, override):
    result = deepcopy(base)
    for key, value in override.items():
        # A plugin-type change must discard keys belonging to the old plugin.
        if (isinstance(value, dict) and isinstance(result.get(key), dict)
                and not ("plugin" in value and value["plugin"] != result[key].get("plugin"))):
            result[key] = merge_parameters(result[key], value)
        else:
            result[key] = deepcopy(value)
    return result


def robot_configuration(base, override, namespace, max_vx):
    if namespace == "robot2":
        return deepcopy(base)
    if namespace != "robot1":
        raise ValueError(f"unknown robot namespace: {namespace}")
    if not math.isfinite(max_vx) or not 0 < max_vx <= 1.5:
        raise ValueError("max_vx must be finite and in (0, 1.5] m/s")
    result = merge_parameters(base, override)
    controller = result["controller_server"]["ros__parameters"]["FollowPath"]
    controller["max_vel_x"] = controller["max_speed_xy"] = float(max_vx)
    return result
