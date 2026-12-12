"""tools/plot_trace.py: 벽 위 점 세기, 순간이동 끊기, 그림 저장."""
import importlib.util
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from ares_planning.grid_map import FREE, OCCUPIED, UNKNOWN, GridMap  # noqa: E402

_spec = importlib.util.spec_from_file_location(
    "plot_trace", os.path.join(os.path.dirname(__file__), "..", "tools", "plot_trace.py"))
pt = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(pt)


def small_map():
    """2 m × 1 m, 0.1 m/칸, origin (0,0). x 1.0~1.1 벽, 맨 위 오른쪽 칸 미지."""
    cells = np.full((10, 20), FREE, dtype=np.int8)
    cells[:, 10] = OCCUPIED
    cells[0, 19] = UNKNOWN
    return GridMap(cells, 0.1, (0.0, 0.0, 0.0))


def trace(xs, ys):
    n = len(xs)
    return {"t": np.arange(n) * 0.02, "x": np.asarray(xs, float), "y": np.asarray(ys, float),
            "yaw": np.zeros(n), "vx_cmd": np.zeros(n), "wz_cmd": np.zeros(n)}


def test_counts_points_in_wall_unknown_outside():
    s = pt.summarize(small_map(), trace([0.5, 1.05, 1.95, 3.0, 0.2], [0.5, 0.5, 0.95, 0.5, 0.2]))
    assert (s["in_wall"], s["in_unknown"], s["outside"]) == (1, 1, 1)


def test_clean_trace_has_no_bad_points():
    xs = np.linspace(0.1, 0.9, 30)
    s = pt.summarize(small_map(), trace(xs, np.full(30, 0.5)))
    assert s["in_wall"] == s["in_unknown"] == s["outside"] == 0
    assert abs(s["distance_m"] - 0.8) < 1e-9 and s["resets"] == 0


def test_reset_jump_splits_segments():
    segs = pt.segments(np.array([0.0, 0.1, 0.2, 5.0, 5.1]), np.zeros(5))
    assert len(segs) == 2 and len(segs[0][0]) == 3


def test_trace_csv_and_plan_yaml(tmp_path):
    csv_path = tmp_path / "trace.csv"
    csv_path.write_text("t,x,y,yaw,vx_cmd,wz_cmd\n0.0,0.2,0.2,0,0.3,0\n0.02,0.25,0.2,0,0.3,0\n")
    tr = pt.read_trace(str(csv_path))
    assert list(tr["x"]) == [0.2, 0.25]
    plan_path = tmp_path / "plan.yaml"
    plan_path.write_text("header:\n  frame_id: map\nposes:\n- pose:\n    position: {x: 0.2, y: 0.2, z: 0.0}\n"
                         "- pose:\n    position: {x: 0.9, y: 0.4, z: 0.0}\n---\n")
    plan = pt.read_plan(str(plan_path))
    assert plan.shape == (2, 2) and plan[1, 0] == 0.9
    out = tmp_path / "out.png"
    g = small_map()
    pt.plot(g, tr, pt.summarize(g, tr), str(out), plan)
    assert out.stat().st_size > 1000
