import importlib.util, sys
from pathlib import Path
_d = Path(__file__).resolve().parents[2] / "isaac_sim" / "scripts"
if str(_d) not in sys.path: sys.path.insert(0, str(_d))
_s = importlib.util.spec_from_file_location("_orig_thermal_flow", _d / "thermal_flow.py")
_m = importlib.util.module_from_spec(_s); _s.loader.exec_module(_m)
FlowSamples = _m.FlowSamples
