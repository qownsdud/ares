"""Flicker-free wrapper around /home/rokey/ares/isaacpjt/scripts/go2_thermal_ros.py.

Eliminates intermittent thermal fire/person dropouts caused by QoS depth=1 drops and
the tight 0.16s nearest_frame cutoff during CPU yolo11n-pose inference, without modifying
the external /home/rokey/ares repository.
"""
import importlib.util
import sys
from collections import deque
from pathlib import Path

ORIG_DIR = Path(__file__).resolve().parents[2] / "isaacpjt" / "scripts"
if str(ORIG_DIR) not in sys.path:
    sys.path.insert(0, str(ORIG_DIR))

_spec = importlib.util.spec_from_file_location("_orig_go2_thermal_ros", ORIG_DIR / "go2_thermal_ros.py")
_mod = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_mod)


def _tolerant_nearest_frame(frames, timestamp):
    if not frames:
        return None
    t, data = min(frames, key=lambda item: abs(item[0] - timestamp))
    if abs(t - timestamp) <= 0.55:
        return data
    # Fallback to latest sample if within 1.5s so transient CPU inference stalls never blink fire to 0
    t_last, d_last = frames[-1]
    if abs(t_last - timestamp) <= 1.50:
        return d_last
    return None


_mod.nearest_frame = _tolerant_nearest_frame

_OrigQoS = _mod.QoSProfile


def _buffered_qos(*args, **kwargs):
    if kwargs.get("depth", 1) == 1:
        kwargs["depth"] = 12
    elif args and args[0] == 1:
        args = (12, *args[1:])
    return _OrigQoS(*args, **kwargs)


_mod.QoSProfile = _buffered_qos

_OrigInit = _mod.Go2ThermalNode.__init__


def _patched_init(self, *args, **kwargs):
    _OrigInit(self, *args, **kwargs)
    self.depth = deque(self.depth, maxlen=24)
    self.actors = deque(self.actors, maxlen=24)
    self.clouds = deque(self.clouds, maxlen=24)


_mod.Go2ThermalNode.__init__ = _patched_init

if __name__ == "__main__":
    _mod.main()
